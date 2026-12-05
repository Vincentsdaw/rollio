//! `rollio-episode-mcap` runtime — MCAP+FlatBuffers episode assembler.
//!
//! Subscribes to:
//! - `CONTROL_EVENTS_SERVICE` for episode lifecycle
//! - per-camera `…/recording-config` (history=1) + `…/recording-packets`
//! - per-observation state topic
//! - per-action command topic
//! - `EPISODE_READY_SERVICE` (publisher)
//!
//! Maintains per-`(channel, episode)` packet buffers, validates
//! sequence numbers as packets arrive, and stages the episode as an
//! MCAP file after every camera has emitted `EndOfStream`.

use crate::encode;
use crate::mcap_writer::{us_to_ns, McapEpisodeWriter, SchemaType};
use clap::Args;
use iceoryx2::node::NodeWaitFailure;
use iceoryx2::prelude::*;
use rollio_bus::{
    BACKPRESSURE_MAX_NODES, BACKPRESSURE_MAX_PUBLISHERS, BACKPRESSURE_MAX_SUBSCRIBERS,
    BACKPRESSURE_SERVICE, CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS,
    CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE, EPISODE_DROPPED_SERVICE,
    EPISODE_EXTRA_PARAMS_MAX_CLIENTS, EPISODE_EXTRA_PARAMS_MAX_NODES,
    EPISODE_EXTRA_PARAMS_MAX_SERVERS, EPISODE_EXTRA_PARAMS_PREPARE_SERVICE,
    EPISODE_LIFECYCLE_MAX_NODES, EPISODE_LIFECYCLE_MAX_PUBLISHERS,
    EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_READY_SERVICE, RECORDING_METADATA_MAX_NODES,
    RECORDING_METADATA_MAX_PUBLISHERS, RECORDING_METADATA_MAX_SUBSCRIBERS,
    RECORDING_METADATA_SERVICE, SAMPLE_BUFFER, SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS,
    SAMPLE_MAX_SUBSCRIBERS, STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS,
    STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    AssemblerActionRuntimeConfigV2, AssemblerObservationRuntimeConfigV2, AssemblerRuntimeConfigV2,
    AssemblerSensorRuntimeConfigV2, EpisodeFormat, RobotCommandKind, RobotStateKind,
    SensorStateKind,
};
use rollio_types::messages::{
    episode_extra_params_to_mcap_metadata, validate_episode_extra_params, BackpressureEvent,
    ControlEvent, EncodedPacketHeader, EncodedPacketKind, EpisodeDropped, EpisodeExtraParams,
    EpisodeExtraParamsRequest, EpisodeExtraParamsResponse, EpisodeReady, FixedString256,
    FixedString64, JointMitCommand15, JointVector15, ParallelMitCommand2, ParallelVector2, Pose7,
    RecordingMetadata, SensorFrameHeader, XrControllerInput,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, HashMap};
use std::error::Error;
use std::path::{Path, PathBuf};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

#[derive(Debug, Args)]
pub struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    pub config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    pub config_inline: Option<String>,
}

// ---------------------------------------------------------------------------
// Per-channel packet subscribers
// ---------------------------------------------------------------------------

type PacketSubscriber =
    iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], EncodedPacketHeader>;
type ExtraParamsPrepareServer = iceoryx2::port::server::Server<
    ipc::Service,
    EpisodeExtraParamsRequest,
    (),
    EpisodeExtraParamsResponse,
    (),
>;

struct CameraSubscriber {
    channel_id: String,
    packet_subscriber: PacketSubscriber,
}

// ---------------------------------------------------------------------------
// Sensor sample subscribers (dynamic [u8] payload + SensorFrameHeader)
// ---------------------------------------------------------------------------

type SensorPacketSubscriber =
    iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], SensorFrameHeader>;

struct SensorSubscriber {
    config: AssemblerSensorRuntimeConfigV2,
    subscriber: SensorPacketSubscriber,
}

#[derive(Debug, Clone)]
struct SensorSample {
    header: SensorFrameHeader,
    bytes: Vec<u8>,
}

// ---------------------------------------------------------------------------
// Robot state / action subscribers
// ---------------------------------------------------------------------------

struct ObservationSubscriber {
    config: AssemblerObservationRuntimeConfigV2,
    subscriber: ObservationSubscriberKind,
}

enum ObservationSubscriberKind {
    JointVector15(iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>),
    ParallelVector2(iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelVector2, ()>),
    Pose7(iceoryx2::port::subscriber::Subscriber<ipc::Service, Pose7, ()>),
    ControllerInput(iceoryx2::port::subscriber::Subscriber<ipc::Service, XrControllerInput, ()>),
}

struct ActionSubscriber {
    config: AssemblerActionRuntimeConfigV2,
    subscriber: ActionSubscriberKind,
}

enum ActionSubscriberKind {
    JointVector15(iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>),
    JointMitCommand15(iceoryx2::port::subscriber::Subscriber<ipc::Service, JointMitCommand15, ()>),
    ParallelVector2(iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelVector2, ()>),
    ParallelMitCommand2(
        iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelMitCommand2, ()>,
    ),
    Pose7(iceoryx2::port::subscriber::Subscriber<ipc::Service, Pose7, ()>),
}

// ---------------------------------------------------------------------------
// Pending episode aggregation
// ---------------------------------------------------------------------------

/// A single observation or action sample with timestamp and values.
#[derive(Debug, Clone)]
pub struct Sample {
    pub timestamp_us: u64,
    pub values: Vec<f64>,
}

/// Per-camera recording stream buffer for MCAP output.
#[derive(Debug, Clone, Default)]
struct CameraStreamBuffer {
    /// Accumulated video packets for this episode.
    packets: Vec<CameraPacket>,
    /// Whether we've received the first keyframe (wait-for-IDR gate).
    seen_keyframe: bool,
    /// Whether EndOfStream has been received.
    eos_received: bool,
    /// Sequence validation.
    expected_seq: u64,
    /// Last accepted packet source timestamp. Camera packet vectors must stay
    /// monotonic for the staging k-way merge to preserve global ordering.
    last_timestamp_us: Option<u64>,
    /// Failure reason if sequence error detected.
    failed: Option<String>,
}

#[derive(Debug, Clone)]
struct CameraPacket {
    timestamp_us: u64,
    data: Vec<u8>,
}

impl CameraStreamBuffer {
    fn observe_packet(&mut self, header: &EncodedPacketHeader, payload: &[u8]) {
        if self.failed.is_some() {
            return;
        }
        if !self.seen_keyframe {
            if !header.is_keyframe() {
                return;
            }
            self.seen_keyframe = true;
        }
        if header.sequence_number != self.expected_seq && self.expected_seq != 0 {
            self.failed = Some(format!(
                "sequence gap: expected {}, got {}",
                self.expected_seq, header.sequence_number
            ));
            return;
        }
        if let Some(last_timestamp_us) = self.last_timestamp_us {
            if header.source_timestamp_us < last_timestamp_us {
                self.failed = Some(format!(
                    "source timestamp regression: previous {last_timestamp_us}, got {}",
                    header.source_timestamp_us
                ));
                return;
            }
        }
        self.expected_seq = header.sequence_number.wrapping_add(1);
        self.last_timestamp_us = Some(header.source_timestamp_us);
        self.packets.push(CameraPacket {
            timestamp_us: header.source_timestamp_us,
            data: payload.to_vec(),
        });
    }

    fn observe_eos(&mut self, _header: &EncodedPacketHeader) {
        self.eos_received = true;
    }
}

#[derive(Debug, Clone)]
struct PendingEpisode {
    episode_index: u32,
    start_time_us: u64,
    stop_time_us: Option<u64>,
    keep_requested: bool,
    ready_wait_started_us: Option<u64>,
    observation_samples: BTreeMap<String, Vec<Sample>>,
    action_samples: BTreeMap<String, Vec<Sample>>,
    sensor_samples: BTreeMap<String, Vec<SensorSample>>,
    extra_params: EpisodeExtraParams,
    /// Latched recording-metadata snapshot (camera_info + tf_static) frozen at
    /// `RecordingStart`. JSON: `{ "<record_name>": { "<key>": "<value>" } }`.
    recording_metadata: Option<String>,
    camera_streams: BTreeMap<String, CameraStreamBuffer>,
    failed_cameras: Vec<String>,
}

impl PendingEpisode {
    fn new(
        episode_index: u32,
        start_time_us: u64,
        channel_ids: &[String],
        extra_params: EpisodeExtraParams,
        recording_metadata: Option<String>,
    ) -> Self {
        let mut camera_streams = BTreeMap::new();
        for channel_id in channel_ids {
            camera_streams.insert(channel_id.clone(), CameraStreamBuffer::default());
        }
        Self {
            episode_index,
            start_time_us,
            stop_time_us: None,
            keep_requested: false,
            ready_wait_started_us: None,
            observation_samples: BTreeMap::new(),
            action_samples: BTreeMap::new(),
            sensor_samples: BTreeMap::new(),
            extra_params,
            recording_metadata,
            camera_streams,
            failed_cameras: Vec::new(),
        }
    }

    fn all_cameras_eos(&self, expected: usize) -> bool {
        self.camera_streams
            .values()
            .filter(|s| s.eos_received)
            .count()
            == expected
    }
}

// ---------------------------------------------------------------------------
// Episode Manager
// ---------------------------------------------------------------------------

struct EpisodeManager {
    config: AssemblerRuntimeConfigV2,
    active_episode_index: Option<u32>,
    episodes: BTreeMap<u32, PendingEpisode>,
    prepared_extra_params: BTreeMap<u32, EpisodeExtraParams>,
    /// Latest recording-metadata snapshot received on `RECORDING_METADATA_SERVICE`
    /// (latched); frozen into each episode at `RecordingStart`.
    latest_recording_metadata: Option<String>,
    camera_channel_ids: Vec<String>,
}

impl EpisodeManager {
    fn new(config: AssemblerRuntimeConfigV2) -> Self {
        let camera_channel_ids = config
            .cameras
            .iter()
            .map(|c| c.channel_id.clone())
            .collect();
        Self {
            config,
            active_episode_index: None,
            episodes: BTreeMap::new(),
            prepared_extra_params: BTreeMap::new(),
            latest_recording_metadata: None,
            camera_channel_ids,
        }
    }

    fn prepare_extra_params(
        &mut self,
        request: &EpisodeExtraParamsRequest,
    ) -> EpisodeExtraParamsResponse {
        let response = match self.prepare_extra_params_inner(request) {
            Ok(()) => serde_json::json!({ "accepted": true }).to_string(),
            Err(error) => serde_json::json!({
                "accepted": false,
                "message": error.to_string(),
            })
            .to_string(),
        };
        EpisodeExtraParamsResponse::try_new(&response).unwrap_or_default()
    }

    fn prepare_extra_params_inner(
        &mut self,
        request: &EpisodeExtraParamsRequest,
    ) -> Result<(), Box<dyn Error>> {
        let value: serde_json::Value = serde_json::from_str(request.as_str())?;
        let episode_index = value
            .get("episode_index")
            .and_then(|value| value.as_u64())
            .ok_or("episode extra params prepare missing episode_index")?
            as u32;
        let params_value = value
            .get("params")
            .ok_or("episode extra params prepare missing params")?;
        let params: EpisodeExtraParams = serde_json::from_value(params_value.clone())?;
        validate_episode_extra_params(&params)?;
        self.prepared_extra_params.insert(episode_index, params);
        Ok(())
    }

    fn on_control_event(&mut self, event: ControlEvent) -> bool {
        match event {
            ControlEvent::RecordingStart {
                episode_index,
                controller_ts_us,
            } => {
                let extra_params = self
                    .prepared_extra_params
                    .remove(&episode_index)
                    .unwrap_or_default();
                let recording_metadata = self.latest_recording_metadata.clone();
                self.episodes.insert(
                    episode_index,
                    PendingEpisode::new(
                        episode_index,
                        controller_ts_us,
                        &self.camera_channel_ids,
                        extra_params,
                        recording_metadata,
                    ),
                );
                self.active_episode_index = Some(episode_index);
                false
            }
            ControlEvent::RecordingStop {
                episode_index,
                controller_ts_us,
            } => {
                if let Some(episode) = self.episodes.get_mut(&episode_index) {
                    episode.stop_time_us = Some(controller_ts_us);
                    episode.ready_wait_started_us = Some(unix_timestamp_us());
                }
                if self.active_episode_index == Some(episode_index) {
                    self.active_episode_index = None;
                }
                false
            }
            ControlEvent::EpisodeKeep { episode_index } => {
                if let Some(episode) = self.episodes.get_mut(&episode_index) {
                    episode.keep_requested = true;
                    episode
                        .ready_wait_started_us
                        .get_or_insert_with(unix_timestamp_us);
                }
                false
            }
            ControlEvent::EpisodeDiscard { episode_index } => {
                self.episodes.remove(&episode_index);
                if self.active_episode_index == Some(episode_index) {
                    self.active_episode_index = None;
                }
                false
            }
            ControlEvent::Shutdown => true,
            ControlEvent::ModeSwitch { .. } | ControlEvent::FaultShutdown => false,
        }
    }

    fn on_observation(
        &mut self,
        channel_id: &str,
        state_kind: RobotStateKind,
        timestamp_us: u64,
        values: Vec<f64>,
    ) {
        let Some(episode_index) = self.active_episode_index else {
            return;
        };
        let Some(episode) = self.episodes.get_mut(&episode_index) else {
            return;
        };
        let key = format!("{}/{}", channel_id, state_kind.topic_suffix());
        episode
            .observation_samples
            .entry(key)
            .or_default()
            .push(Sample {
                timestamp_us,
                values,
            });
    }

    fn on_action(
        &mut self,
        channel_id: &str,
        record_name: &str,
        timestamp_us: u64,
        values: Vec<f64>,
    ) {
        let Some(episode_index) = self.active_episode_index else {
            return;
        };
        let Some(episode) = self.episodes.get_mut(&episode_index) else {
            return;
        };
        let key = format!("{channel_id}/{record_name}");
        episode.action_samples.entry(key).or_default().push(Sample {
            timestamp_us,
            values,
        });
    }

    fn on_sensor_sample(&mut self, channel_id: &str, header: SensorFrameHeader, payload: &[u8]) {
        let Some(episode_index) = self.active_episode_index else {
            return;
        };
        let Some(episode) = self.episodes.get_mut(&episode_index) else {
            return;
        };
        let Some(kind) = sensor_kind_from_u32(header.sensor_kind) else {
            log::warn!(
                "rollio-episode-mcap: unknown sensor_kind={} on channel {channel_id}; dropping sample",
                header.sensor_kind,
            );
            return;
        };
        let key = format!("{}/{}", channel_id, kind.topic_suffix());
        episode
            .sensor_samples
            .entry(key)
            .or_default()
            .push(SensorSample {
                header,
                bytes: payload.to_vec(),
            });
    }

    fn on_packet(&mut self, channel_id: &str, header: &EncodedPacketHeader, payload: &[u8]) {
        let episode_index = header.episode_index;
        let Some(episode) = self.episodes.get_mut(&episode_index) else {
            return;
        };
        let Some(buffer) = episode.camera_streams.get_mut(channel_id) else {
            return;
        };
        match header.kind {
            EncodedPacketKind::Packet => buffer.observe_packet(header, payload),
            EncodedPacketKind::EndOfStream => buffer.observe_eos(header),
        }
        if buffer.failed.is_some() && !episode.failed_cameras.iter().any(|id| id == channel_id) {
            episode.failed_cameras.push(channel_id.to_string());
        }
    }

    fn dispatch_ready_episodes(
        &mut self,
        worker: &mpsc::Sender<WorkerCommand>,
    ) -> Result<DispatchOutcome, Box<dyn Error>> {
        let now_us = unix_timestamp_us();
        let timeout_us = self.config.missing_eos_timeout_ms.saturating_mul(1_000);
        let expected_cameras = self.config.cameras.len();

        let mut ready = Vec::new();
        let mut failed = Vec::new();
        let mut timed_out = Vec::new();

        for (episode_index, episode) in &self.episodes {
            if !episode.failed_cameras.is_empty() {
                failed.push(*episode_index);
                continue;
            }
            if !episode.keep_requested || episode.stop_time_us.is_none() {
                continue;
            }
            if episode.all_cameras_eos(expected_cameras) {
                ready.push(*episode_index);
                continue;
            }
            if let Some(wait_started_us) = episode.ready_wait_started_us {
                if now_us.saturating_sub(wait_started_us) > timeout_us {
                    timed_out.push(*episode_index);
                }
            }
        }

        let mut outcome = DispatchOutcome::default();

        for episode_index in failed {
            if self.episodes.remove(&episode_index).is_some() {
                log::warn!(
                    "rollio-episode-mcap: discarding episode {episode_index} due to packet stream failure"
                );
                remove_mcap_episode_artifacts(&self.config.staging_dir, episode_index);
                outcome.dropped.push(DropNotice {
                    episode_index,
                    reason: "packet_stream_failure",
                    backpressure: false,
                });
                outcome.changed = true;
            }
        }

        for episode_index in timed_out {
            if self.episodes.remove(&episode_index).is_some() {
                log::warn!(
                    "rollio-episode-mcap: discarding episode {episode_index} after EOS timeout"
                );
                remove_mcap_episode_artifacts(&self.config.staging_dir, episode_index);
                outcome.dropped.push(DropNotice {
                    episode_index,
                    reason: "missing_end_of_stream",
                    backpressure: false,
                });
                outcome.changed = true;
            }
        }

        for episode_index in ready {
            let Some(episode) = self.episodes.remove(&episode_index) else {
                continue;
            };
            // The assembler no longer bounds staging-directory occupancy; storage
            // owns the staged file once `EpisodeReady` is published. Always hand the
            // ready episode to the stage worker.
            worker
                .send(WorkerCommand::Stage(Box::new(episode)))
                .map_err(|e| -> Box<dyn Error> {
                    format!("staging worker disconnected: {e}").into()
                })?;
            outcome.changed = true;
        }

        Ok(outcome)
    }
}

#[derive(Default)]
struct DispatchOutcome {
    changed: bool,
    dropped: Vec<DropNotice>,
}

#[derive(Debug, Clone, Copy)]
struct DropNotice {
    episode_index: u32,
    reason: &'static str,
    backpressure: bool,
}

fn remove_mcap_episode_artifacts(staging_root: &str, episode_index: u32) {
    let dir = Path::new(staging_root).join(format!("episode_{episode_index:06}"));
    if dir.exists() {
        let _ = std::fs::remove_dir_all(dir);
    }
}

// ---------------------------------------------------------------------------
// Staging worker
// ---------------------------------------------------------------------------

enum WorkerCommand {
    Stage(Box<PendingEpisode>),
    Shutdown,
}

struct StagedResult {
    episode_index: u32,
    staging_dir: PathBuf,
}

enum WorkerEvent {
    Staged(StagedResult),
    Error { episode_index: u32, message: String },
    ShutdownComplete,
}

type StageWorkerHandles = (
    mpsc::Sender<WorkerCommand>,
    mpsc::Receiver<WorkerEvent>,
    thread::JoinHandle<()>,
);

fn spawn_stage_worker(
    config: AssemblerRuntimeConfigV2,
    bfbs_dir: PathBuf,
) -> Result<StageWorkerHandles, Box<dyn Error>> {
    let (cmd_tx, cmd_rx) = mpsc::channel::<WorkerCommand>();
    let (evt_tx, evt_rx) = mpsc::channel::<WorkerEvent>();
    let handle = thread::Builder::new()
        .name("rollio-mcap-staging-worker".into())
        .spawn(move || stage_worker_main(config, bfbs_dir, cmd_rx, evt_tx))?;
    Ok((cmd_tx, evt_rx, handle))
}

fn stage_worker_main(
    config: AssemblerRuntimeConfigV2,
    bfbs_dir: PathBuf,
    cmd_rx: mpsc::Receiver<WorkerCommand>,
    evt_tx: mpsc::Sender<WorkerEvent>,
) {
    while let Ok(cmd) = cmd_rx.recv() {
        match cmd {
            WorkerCommand::Stage(episode) => match stage_episode_mcap(&config, &bfbs_dir, &episode)
            {
                Ok(result) => {
                    let _ = evt_tx.send(WorkerEvent::Staged(result));
                }
                Err(error) => {
                    let _ = evt_tx.send(WorkerEvent::Error {
                        episode_index: episode.episode_index,
                        message: error.to_string(),
                    });
                }
            },
            WorkerCommand::Shutdown => break,
        }
    }
    let _ = evt_tx.send(WorkerEvent::ShutdownComplete);
}

/// Write a pending episode to an MCAP file in the staging directory.
/// Max tolerated timestamp drift outside the controller's recording window.
const CLOCK_WINDOW_TOL_US: u64 = 2_000_000; // 2 s
/// Max tolerated span across controller timestamps and collected samples. A
/// clock-domain split (e.g. an un-anchored cora device emitting `2000+uptime`)
/// blows this out to ~26 years — the unmistakable tell.
const CLOCK_MAX_SPAN_US: u64 = 86_400_000_000; // 24 h

/// Tripwire that catches the "two clock domains in one episode" bug at staging
/// time instead of at training time. Pure over the already-collected samples.
///
/// Returns `Err(reason)` if the overall timestamp span is absurd (the
/// multi-decade tell), or if any populated channel extends outside the
/// controller's recording window by more than `window_tol_us`.
fn validate_episode_clock_alignment(
    episode: &PendingEpisode,
    window_tol_us: u64,
    max_span_us: u64,
) -> Result<(), String> {
    // (label, minimum timestamp, maximum timestamp) for every populated
    // channel. A channel may legitimately start late or stop early.
    let mut channels: Vec<(String, u64, u64)> = Vec::new();

    for (id, stream) in &episode.camera_streams {
        if let Some((min, max)) =
            timestamp_range(stream.packets.iter().map(|packet| packet.timestamp_us))
        {
            channels.push((format!("/camera/{id}/video"), min, max));
        }
    }
    for (key, samples) in &episode.observation_samples {
        if let Some((min, max)) = timestamp_range(samples.iter().map(|sample| sample.timestamp_us))
        {
            channels.push((format!("/observation/{key}"), min, max));
        }
    }
    for (key, samples) in &episode.action_samples {
        if let Some((min, max)) = timestamp_range(samples.iter().map(|sample| sample.timestamp_us))
        {
            channels.push((format!("/action/{key}"), min, max));
        }
    }
    for (key, samples) in &episode.sensor_samples {
        if let Some((min, max)) =
            timestamp_range(samples.iter().map(|sample| sample.header.timestamp_us))
        {
            channels.push((format!("/observation/{key}"), min, max));
        }
    }

    if let Some(stop_time_us) = episode.stop_time_us {
        if stop_time_us < episode.start_time_us {
            return Err(format!(
                "recording stop ({stop_time_us} us) precedes recording start ({} us)",
                episode.start_time_us
            ));
        }
    }

    // Include controller boundaries in this span. This also catches a lone
    // channel using a wildly wrong clock when no peer channel is populated.
    let mut span_min = episode.start_time_us;
    let mut span_max = episode.stop_time_us.unwrap_or(episode.start_time_us);
    for (_, min, max) in &channels {
        span_min = span_min.min(*min);
        span_max = span_max.max(*max);
    }
    if span_max - span_min > max_span_us {
        return Err(format!(
            "episode timestamp span {span_min}..{span_max} us ({} us) exceeds {max_span_us} us — clock-domain split (un-synced device clock?)",
            span_max - span_min
        ));
    }

    let lower_bound = episode.start_time_us.saturating_sub(window_tol_us);
    let upper_bound = episode
        .stop_time_us
        .map(|stop_time_us| stop_time_us.saturating_add(window_tol_us));
    for (label, min, max) in &channels {
        if *min < lower_bound {
            return Err(format!(
                "channel {label} starts at {min} us, {} us before recording start ({} us), exceeds {window_tol_us} us tolerance",
                episode.start_time_us - *min,
                episode.start_time_us
            ));
        }
        if let (Some(stop_time_us), Some(upper_bound)) = (episode.stop_time_us, upper_bound) {
            if *max > upper_bound {
                return Err(format!(
                    "channel {label} ends at {max} us, {} us after recording stop ({stop_time_us} us), exceeds {window_tol_us} us tolerance",
                    *max - stop_time_us
                ));
            }
        }
    }
    Ok(())
}

fn timestamp_range(timestamps: impl IntoIterator<Item = u64>) -> Option<(u64, u64)> {
    timestamps
        .into_iter()
        .fold(None, |range, timestamp| match range {
            Some((min, max)) => Some((min.min(timestamp), max.max(timestamp))),
            None => Some((timestamp, timestamp)),
        })
}

/// A registered MCAP channel plus borrowed source samples, used to drive the
/// k-way time merge in [`stage_episode_mcap`]. Each variant knows how to read a
/// sample's timestamp and to encode a single sample lazily at merge time, so
/// the heap holds only cursors and we never materialize all encoded messages.
enum MergeChannel<'a> {
    Camera {
        idx: usize,
        channel_id: &'a str,
        format: &'static str,
        packets: &'a [CameraPacket],
    },
    /// Observation and action channels both encode as JointStates.
    JointStates { idx: usize, samples: &'a [Sample] },
    Imu {
        idx: usize,
        key: &'a str,
        samples: &'a [SensorSample],
    },
    Tactile {
        idx: usize,
        key: &'a str,
        samples: &'a [SensorSample],
    },
}

impl MergeChannel<'_> {
    fn channel_idx(&self) -> usize {
        match *self {
            MergeChannel::Camera { idx, .. }
            | MergeChannel::JointStates { idx, .. }
            | MergeChannel::Imu { idx, .. }
            | MergeChannel::Tactile { idx, .. } => idx,
        }
    }

    /// Timestamp (microseconds) of the sample at `index`, or `None` if the
    /// channel has no such sample. Matches the per-channel timestamp source of
    /// the original channel-grouped writer exactly.
    fn timestamp_at(&self, index: usize) -> Option<u64> {
        match self {
            MergeChannel::Camera { packets, .. } => packets.get(index).map(|p| p.timestamp_us),
            MergeChannel::JointStates { samples, .. } => samples.get(index).map(|s| s.timestamp_us),
            MergeChannel::Imu { samples, .. } | MergeChannel::Tactile { samples, .. } => {
                samples.get(index).map(|s| s.header.timestamp_us)
            }
        }
    }

    /// Encode the sample at `index`. Returns `None` for a malformed sensor
    /// sample (which is dropped without writing — the same warn! as the
    /// original writer is emitted here). Panics-free for valid indices that the
    /// merge guarantees (cursors are only pushed for existing samples).
    fn encode_at(&self, index: usize) -> Option<Vec<u8>> {
        match self {
            MergeChannel::Camera {
                channel_id,
                format,
                packets,
                ..
            } => {
                let packet = &packets[index];
                Some(encode::encode_compressed_video(
                    packet.timestamp_us,
                    channel_id,
                    format,
                    &packet.data,
                ))
            }
            MergeChannel::JointStates { samples, .. } => {
                let sample = &samples[index];
                Some(encode::encode_joint_states(
                    sample.timestamp_us,
                    &sample.values,
                    None,
                ))
            }
            MergeChannel::Imu { key, samples, .. } => {
                let sample = &samples[index];
                let Some(v) = decode_imu_payload(&sample.bytes) else {
                    log::warn!(
                        "rollio-episode-mcap: dropping malformed IMU sample on {key} (len={})",
                        sample.bytes.len()
                    );
                    return None;
                };
                Some(encode::encode_imu(
                    sample.header.timestamp_us,
                    key,
                    [v[3], v[4], v[5]],
                    [v[0], v[1], v[2]],
                ))
            }
            MergeChannel::Tactile { key, samples, .. } => {
                let sample = &samples[index];
                let Some(points) = decode_tactile_payload(&sample.bytes) else {
                    log::warn!(
                        "rollio-episode-mcap: dropping malformed tactile sample on {key} (len={})",
                        sample.bytes.len()
                    );
                    return None;
                };
                Some(encode::encode_tactile_data(
                    sample.header.timestamp_us,
                    key,
                    &points,
                ))
            }
        }
    }
}

fn stage_episode_mcap(
    config: &AssemblerRuntimeConfigV2,
    bfbs_dir: &Path,
    episode: &PendingEpisode,
) -> Result<StagedResult, Box<dyn Error>> {
    // Reject clock-misaligned episodes before writing anything, so a partial
    // (and useless) mcap is never staged. The worker turns this Err into a loud
    // WorkerEvent::Error + DropNotice so the operator sees the rejection.
    validate_episode_clock_alignment(episode, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US).map_err(
        |reason| -> Box<dyn Error> {
            format!(
                "episode {} rejected: clock alignment failed: {reason}",
                episode.episode_index
            )
            .into()
        },
    )?;

    let episode_dir =
        Path::new(&config.staging_dir).join(format!("episode_{:06}", episode.episode_index));
    std::fs::create_dir_all(&episode_dir)?;

    let mcap_path = episode_dir.join("episode.mcap");
    let mut writer = McapEpisodeWriter::new(&mcap_path, bfbs_dir)?;

    // Phase 1 (register): add every channel up front and record how to encode
    // its samples lazily at merge time. The whole-channel skips (camera stream
    // absent, sensor channel empty / unknown kind) happen here, before the
    // channel is added — so they never reach the merge. Channel registration
    // order only affects channel_id assignment, which is fine; messages are
    // written globally by time in phase 2.
    let mut merge_channels: Vec<MergeChannel> = Vec::new();

    // Camera channels.
    for camera_config in &config.cameras {
        let channel_idx = writer.add_channel(
            &format!("/camera/{}/video", camera_config.channel_id),
            SchemaType::CompressedVideo,
            bfbs_dir,
        )?;

        if let Some(stream) = episode.camera_streams.get(&camera_config.channel_id) {
            // Determine video format from codec enum
            let format = match camera_config.codec {
                rollio_types::config::EncoderCodec::H264 => "h264",
                rollio_types::config::EncoderCodec::H265 => "h265",
                rollio_types::config::EncoderCodec::Av1 => "av1",
                rollio_types::config::EncoderCodec::Mjpg => "mjpeg",
                rollio_types::config::EncoderCodec::Rvl => "rvl",
            };
            merge_channels.push(MergeChannel::Camera {
                idx: channel_idx,
                channel_id: &camera_config.channel_id,
                format,
                packets: &stream.packets,
            });
        }
    }

    // Observation channels.
    for (key, samples) in &episode.observation_samples {
        let channel_idx = writer.add_channel(
            &format!("/observation/{key}"),
            SchemaType::JointStates,
            bfbs_dir,
        )?;
        merge_channels.push(MergeChannel::JointStates {
            idx: channel_idx,
            samples,
        });
    }

    // Action channels.
    for (key, samples) in &episode.action_samples {
        let channel_idx =
            writer.add_channel(&format!("/action/{key}"), SchemaType::JointStates, bfbs_dir)?;
        merge_channels.push(MergeChannel::JointStates {
            idx: channel_idx,
            samples,
        });
    }

    // Sensor channels. Schema/encoder picked by the per-sample
    // SensorFrameHeader.sensor_kind — the assembler config does not need to
    // carry shape/dtype because the header is self-describing.
    for (key, samples) in &episode.sensor_samples {
        let Some(first) = samples.first() else {
            continue;
        };
        let Some(sensor_kind) = sensor_kind_from_u32(first.header.sensor_kind) else {
            continue;
        };
        let schema = match sensor_kind {
            SensorStateKind::ImuAccelGyro => SchemaType::Imu,
            SensorStateKind::TactilePointCloud2 => SchemaType::TactileData,
        };
        let channel_idx = writer.add_channel(&format!("/observation/{key}"), schema, bfbs_dir)?;
        match sensor_kind {
            SensorStateKind::ImuAccelGyro => merge_channels.push(MergeChannel::Imu {
                idx: channel_idx,
                key,
                samples,
            }),
            SensorStateKind::TactilePointCloud2 => merge_channels.push(MergeChannel::Tactile {
                idx: channel_idx,
                key,
                samples,
            }),
        }
    }

    // Phase 2 (merge): k-way merge across all channels by timestamp. Each
    // channel's source vector is already ascending, so a min-heap of cursors
    // yields globally non-decreasing log_time. We encode each message lazily at
    // pop time (bounded extra memory: the heap holds only cursors). Heap key is
    // Reverse((ts_us, chan_index, sample_index)); encoded payloads are not part
    // of the key, and the timestamp used for the key is the SAME value passed to
    // write_message so ordering == written timestamp.
    let mut heap: BinaryHeap<Reverse<(u64, usize, usize)>> = BinaryHeap::new();
    for (chan_index, chan) in merge_channels.iter().enumerate() {
        if let Some(ts) = chan.timestamp_at(0) {
            heap.push(Reverse((ts, chan_index, 0)));
        }
    }

    while let Some(Reverse((ts, chan_index, sample_index))) = heap.pop() {
        let chan = &merge_channels[chan_index];
        // Encode lazily. Malformed sensor samples are skipped WITHOUT writing,
        // but we still advance this channel's cursor so the merge never stalls.
        if let Some(fb_data) = chan.encode_at(sample_index) {
            writer.write_message(chan.channel_idx(), us_to_ns(ts), &fb_data)?;
        }
        if let Some(next_ts) = chan.timestamp_at(sample_index + 1) {
            heap.push(Reverse((next_ts, chan_index, sample_index + 1)));
        }
    }

    // Write episode metadata
    let mut meta = BTreeMap::new();
    meta.insert(
        "episode_index".to_string(),
        episode.episode_index.to_string(),
    );
    meta.insert(
        "start_time_us".to_string(),
        episode.start_time_us.to_string(),
    );
    if let Some(stop) = episode.stop_time_us {
        meta.insert("stop_time_us".to_string(), stop.to_string());
    }
    if !config.embedded_config_toml.is_empty() {
        meta.insert(
            "config_toml".to_string(),
            config.embedded_config_toml.clone(),
        );
    }
    meta.extend(episode_extra_params_to_mcap_metadata(&episode.extra_params));
    writer.write_metadata("episode", meta)?;

    // Inject the recording-metadata snapshot (camera_info + tf_static) frozen at
    // RecordingStart. The producer owns the record schema; we are a dumb relay,
    // writing one MCAP metadata record per top-level entry. The reserved
    // "episode" record above must never be clobbered.
    if let Some(json) = episode.recording_metadata.as_deref() {
        write_recording_metadata_records(&mut writer, episode.episode_index, json);
    }

    writer.finish()?;

    log::info!(
        "rollio-episode-mcap: staged episode {} -> {}",
        episode.episode_index,
        mcap_path.display()
    );

    Ok(StagedResult {
        episode_index: episode.episode_index,
        staging_dir: episode_dir,
    })
}

/// Relay the recording-metadata snapshot into MCAP metadata records. The JSON is
/// `{ "<record_name>": { "<key>": "<value>" } }`. Malformed payloads and write
/// failures are logged and skipped (never fail an otherwise-good episode). The
/// reserved `"episode"` record name is refused so a producer can never clobber
/// the assembler's own record.
fn write_recording_metadata_records(
    writer: &mut McapEpisodeWriter,
    episode_index: u32,
    json: &str,
) {
    let records: BTreeMap<String, BTreeMap<String, String>> = match serde_json::from_str(json) {
        Ok(records) => records,
        Err(e) => {
            log::warn!(
                "rollio-episode-mcap: episode {episode_index} recording metadata is not valid JSON, skipping: {e}"
            );
            return;
        }
    };
    for (name, entries) in records {
        if name == "episode" {
            log::warn!(
                "rollio-episode-mcap: episode {episode_index} recording metadata uses reserved record name \"episode\"; skipping"
            );
            continue;
        }
        if let Err(e) = writer.write_metadata(&name, entries) {
            log::warn!(
                "rollio-episode-mcap: episode {episode_index} failed to write metadata record \"{name}\": {e}"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Top-level run
// ---------------------------------------------------------------------------

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let config = load_runtime_config(&args)?;
    run_with_config(config)
}

fn load_runtime_config(args: &RunArgs) -> Result<AssemblerRuntimeConfigV2, Box<dyn Error>> {
    match (&args.config, &args.config_inline) {
        (Some(path), None) => Ok(AssemblerRuntimeConfigV2::from_file(path)?),
        (None, Some(inline)) => Ok(inline.parse::<AssemblerRuntimeConfigV2>()?),
        (None, None) => Err("rollio-episode-mcap requires --config or --config-inline".into()),
        (Some(_), Some(_)) => Err("config flags are mutually exclusive".into()),
    }
}

pub fn run_with_config(config: AssemblerRuntimeConfigV2) -> Result<(), Box<dyn Error>> {
    if config.format != EpisodeFormat::Mcap {
        return Err(format!(
            "rollio-episode-mcap supports format=mcap only, got {:?}",
            config.format
        )
        .into());
    }

    let bfbs_dir = resolve_bfbs_dir(&config)?;

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let extra_params_prepare_server = create_extra_params_prepare_server(&node)?;
    let control_subscriber = create_control_subscriber(&node)?;
    let camera_subscribers = create_camera_subscribers(&node, &config)?;
    let episode_ready_publisher = create_episode_ready_publisher(&node)?;
    let backpressure_publisher = create_backpressure_publisher(&node)?;
    let episode_dropped_publisher = create_episode_dropped_publisher(&node)?;
    let observation_subscribers = create_observation_subscribers(&node, &config)?;
    let action_subscribers = create_action_subscribers(&node, &config)?;
    let sensor_subscribers = create_sensor_subscribers(&node, &config)?;
    let recording_metadata_subscriber = create_recording_metadata_subscriber(&node)?;

    let process_id = config.process_id.clone();
    let (worker_tx, worker_rx, worker_handle) = spawn_stage_worker(config.clone(), bfbs_dir)?;
    let mut manager = EpisodeManager::new(config);
    let mut drop_monitor = IntakeDropMonitor::new();

    log::info!("rollio-episode-mcap: runtime started");

    let mut shutdown_requested = false;
    'main_loop: loop {
        let mut made_progress = false;
        made_progress |=
            drain_extra_params_prepare_requests(&extra_params_prepare_server, &mut manager)?;
        if drain_control_events(&control_subscriber, &mut manager)? {
            shutdown_requested = true;
        }
        made_progress |=
            drain_camera_packets(&camera_subscribers, &mut manager, &mut drop_monitor)?;
        made_progress |= drain_observations(&observation_subscribers, &mut manager)?;
        made_progress |= drain_actions(&action_subscribers, &mut manager)?;
        made_progress |=
            drain_sensor_samples(&sensor_subscribers, &mut manager, &mut drop_monitor)?;
        made_progress |= drain_recording_metadata(&recording_metadata_subscriber, &mut manager)?;

        let outcome = manager.dispatch_ready_episodes(&worker_tx)?;
        made_progress |= outcome.changed;
        for notice in outcome.dropped {
            publish_drop(
                &backpressure_publisher,
                &episode_dropped_publisher,
                &process_id,
                notice,
            )?;
        }

        while let Ok(event) = worker_rx.try_recv() {
            match event {
                WorkerEvent::Staged(result) => {
                    episode_ready_publisher.send_copy(EpisodeReady {
                        episode_index: result.episode_index,
                        staging_dir: FixedString256::new(&result.staging_dir.to_string_lossy()),
                    })?;
                    made_progress = true;
                }
                WorkerEvent::Error {
                    episode_index,
                    message,
                } => {
                    log::error!(
                        "rollio-episode-mcap: staging worker error for episode {episode_index}: {message}"
                    );
                    // Staging failed: no EpisodeReady will be published. Clean up
                    // any partial artifacts and notify the controller so it can
                    // unblock recordings. The assembler no longer tracks staging
                    // slots, so there is nothing else to release.
                    remove_mcap_episode_artifacts(&manager.config.staging_dir, episode_index);
                    publish_drop(
                        &backpressure_publisher,
                        &episode_dropped_publisher,
                        &process_id,
                        DropNotice {
                            episode_index,
                            reason: "staging_error",
                            backpressure: false,
                        },
                    )?;
                    made_progress = true;
                }
                WorkerEvent::ShutdownComplete => break 'main_loop,
            }
        }

        if shutdown_requested && manager.episodes.is_empty() {
            let _ = worker_tx.send(WorkerCommand::Shutdown);
            shutdown_requested = false;
        }

        if made_progress {
            continue;
        }
        match node.wait(Duration::from_millis(2)) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
        }
    }

    drop_monitor.log_summary();
    drop(worker_tx);
    let _ = worker_handle.join();
    Ok(())
}

/// Resolve the directory containing .bfbs schema files.
fn resolve_bfbs_dir(config: &AssemblerRuntimeConfigV2) -> Result<PathBuf, Box<dyn Error>> {
    // 1. Explicit override via env var (set by `eval "$(./build.py env)"` for dev)
    if let Ok(dir) = std::env::var("ROLLIO_BFBS_DIR") {
        let p = PathBuf::from(dir);
        if p.is_dir() {
            return Ok(p);
        }
    }
    // 2. Installed location (primary default for deployed systems)
    let installed = PathBuf::from("/usr/share/rollio/bfbs");
    if installed.is_dir() {
        return Ok(installed);
    }
    // 3. Relative to staging dir (non-standard layouts)
    let candidate = Path::new(&config.staging_dir)
        .parent()
        .unwrap_or(Path::new("."))
        .join("bfbs");
    if candidate.is_dir() {
        return Ok(candidate);
    }
    Err("Cannot find .bfbs schema directory. Set ROLLIO_BFBS_DIR or install the rollio deb (provides /usr/share/rollio/bfbs)".into())
}

// ---------------------------------------------------------------------------
// Subscriber factories
// ---------------------------------------------------------------------------

fn create_control_subscriber(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>, Box<dyn Error>>
{
    let service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn create_recording_metadata_subscriber(
    node: &Node<ipc::Service>,
) -> Result<
    iceoryx2::port::subscriber::Subscriber<ipc::Service, RecordingMetadata, ()>,
    Box<dyn Error>,
> {
    let service_name: ServiceName = RECORDING_METADATA_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<RecordingMetadata>()
        .history_size(1)
        .subscriber_max_buffer_size(1)
        .max_publishers(RECORDING_METADATA_MAX_PUBLISHERS)
        .max_subscribers(RECORDING_METADATA_MAX_SUBSCRIBERS)
        .max_nodes(RECORDING_METADATA_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn drain_recording_metadata(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, RecordingMetadata, ()>,
    manager: &mut EpisodeManager,
) -> Result<bool, Box<dyn Error>> {
    let mut made_progress = false;
    while let Some(sample) = subscriber.receive()? {
        manager.latest_recording_metadata = Some(sample.payload().as_str().to_string());
        made_progress = true;
    }
    Ok(made_progress)
}

fn create_extra_params_prepare_server(
    node: &Node<ipc::Service>,
) -> Result<ExtraParamsPrepareServer, Box<dyn Error>> {
    let service_name: ServiceName = EPISODE_EXTRA_PARAMS_PREPARE_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .request_response::<EpisodeExtraParamsRequest, EpisodeExtraParamsResponse>()
        .max_clients(EPISODE_EXTRA_PARAMS_MAX_CLIENTS)
        .max_servers(EPISODE_EXTRA_PARAMS_MAX_SERVERS)
        .max_nodes(EPISODE_EXTRA_PARAMS_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()?;
    Ok(service.server_builder().create()?)
}

fn create_episode_ready_publisher(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeReady, ()>, Box<dyn Error>> {
    let service_name: ServiceName = EPISODE_READY_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeReady>()
        .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn create_backpressure_publisher(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::publisher::Publisher<ipc::Service, BackpressureEvent, ()>, Box<dyn Error>>
{
    let service_name: ServiceName = BACKPRESSURE_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<BackpressureEvent>()
        .max_publishers(BACKPRESSURE_MAX_PUBLISHERS)
        .max_subscribers(BACKPRESSURE_MAX_SUBSCRIBERS)
        .max_nodes(BACKPRESSURE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn create_episode_dropped_publisher(
    node: &Node<ipc::Service>,
) -> Result<iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeDropped, ()>, Box<dyn Error>>
{
    let service_name: ServiceName = EPISODE_DROPPED_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeDropped>()
        .max_publishers(EPISODE_LIFECYCLE_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_LIFECYCLE_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_LIFECYCLE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn publish_drop(
    backpressure_publisher: &iceoryx2::port::publisher::Publisher<
        ipc::Service,
        BackpressureEvent,
        (),
    >,
    episode_dropped_publisher: &iceoryx2::port::publisher::Publisher<
        ipc::Service,
        EpisodeDropped,
        (),
    >,
    process_id: &str,
    notice: DropNotice,
) -> Result<(), Box<dyn Error>> {
    if notice.backpressure {
        backpressure_publisher.send_copy(BackpressureEvent {
            process_id: FixedString64::new(process_id),
            queue_name: FixedString64::new(notice.reason),
        })?;
    }
    episode_dropped_publisher.send_copy(EpisodeDropped {
        episode_index: notice.episode_index,
        reason: FixedString64::new(notice.reason),
    })?;
    Ok(())
}

fn create_camera_subscribers(
    node: &Node<ipc::Service>,
    config: &AssemblerRuntimeConfigV2,
) -> Result<Vec<CameraSubscriber>, Box<dyn Error>> {
    let mut subs = Vec::with_capacity(config.cameras.len());
    for camera in &config.cameras {
        let packet_service_name: ServiceName = camera.recording_packet_topic.as_str().try_into()?;
        let packet_service = node
            .service_builder(&packet_service_name)
            .publish_subscribe::<[u8]>()
            .user_header::<EncodedPacketHeader>()
            .enable_safe_overflow(false)
            .subscriber_max_buffer_size(rollio_bus::RECORDING_PACKET_BUFFER)
            .max_publishers(16)
            .max_subscribers(16)
            .max_nodes(16)
            .open_or_create()?;
        let packet_subscriber = packet_service.subscriber_builder().create()?;

        subs.push(CameraSubscriber {
            channel_id: camera.channel_id.clone(),
            packet_subscriber,
        });
    }
    Ok(subs)
}

fn create_sensor_subscribers(
    node: &Node<ipc::Service>,
    config: &AssemblerRuntimeConfigV2,
) -> Result<Vec<SensorSubscriber>, Box<dyn Error>> {
    let mut subs = Vec::with_capacity(config.sensors.len());
    for sensor in &config.sensors {
        let service_name: ServiceName = sensor.sensor_topic.as_str().try_into()?;
        let service = node
            .service_builder(&service_name)
            .publish_subscribe::<[u8]>()
            .user_header::<SensorFrameHeader>()
            .subscriber_max_buffer_size(SAMPLE_BUFFER)
            .history_size(SAMPLE_BUFFER)
            .max_publishers(SAMPLE_MAX_PUBLISHERS)
            .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
            .max_nodes(SAMPLE_MAX_NODES)
            .open_or_create()?;
        let subscriber = service.subscriber_builder().create()?;
        subs.push(SensorSubscriber {
            config: sensor.clone(),
            subscriber,
        });
    }
    Ok(subs)
}

fn create_observation_subscribers(
    node: &Node<ipc::Service>,
    config: &AssemblerRuntimeConfigV2,
) -> Result<Vec<ObservationSubscriber>, Box<dyn Error>> {
    config
        .observations
        .iter()
        .map(|observation| {
            let service_name: ServiceName = observation.state_topic.as_str().try_into()?;
            let subscriber = match observation.state_kind {
                RobotStateKind::Pose | RobotStateKind::EndEffectorPose => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<Pose7>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ObservationSubscriberKind::Pose7(service.subscriber_builder().create()?)
                }
                RobotStateKind::ControllerInput => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<XrControllerInput>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ObservationSubscriberKind::ControllerInput(
                        service.subscriber_builder().create()?,
                    )
                }
                RobotStateKind::ParallelPosition
                | RobotStateKind::ParallelVelocity
                | RobotStateKind::ParallelEffort => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<ParallelVector2>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ObservationSubscriberKind::ParallelVector2(
                        service.subscriber_builder().create()?,
                    )
                }
                _ => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<JointVector15>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ObservationSubscriberKind::JointVector15(service.subscriber_builder().create()?)
                }
            };
            Ok(ObservationSubscriber {
                config: observation.clone(),
                subscriber,
            })
        })
        .collect()
}

fn create_action_subscribers(
    node: &Node<ipc::Service>,
    config: &AssemblerRuntimeConfigV2,
) -> Result<Vec<ActionSubscriber>, Box<dyn Error>> {
    config
        .actions
        .iter()
        .map(|action| {
            let service_name: ServiceName = action.command_topic.as_str().try_into()?;
            let subscriber = match action.command_kind {
                RobotCommandKind::JointPosition => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<JointVector15>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ActionSubscriberKind::JointVector15(service.subscriber_builder().create()?)
                }
                RobotCommandKind::JointMit => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<JointMitCommand15>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ActionSubscriberKind::JointMitCommand15(service.subscriber_builder().create()?)
                }
                RobotCommandKind::ParallelPosition => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<ParallelVector2>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ActionSubscriberKind::ParallelVector2(service.subscriber_builder().create()?)
                }
                RobotCommandKind::ParallelMit => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<ParallelMitCommand2>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ActionSubscriberKind::ParallelMitCommand2(
                        service.subscriber_builder().create()?,
                    )
                }
                RobotCommandKind::EndPose => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<Pose7>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    ActionSubscriberKind::Pose7(service.subscriber_builder().create()?)
                }
            };
            Ok(ActionSubscriber {
                config: action.clone(),
                subscriber,
            })
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Intake drop detection (measurement only)
// ---------------------------------------------------------------------------

/// Per-channel state for the intake drop monitor.
#[derive(Debug, Default)]
struct ChannelDropState {
    /// Last monotonic sequence/sample index observed on this channel, or
    /// `None` before the first sample establishes a baseline.
    last_index: Option<u64>,
    /// Cumulative number of samples inferred dropped (overwritten in the
    /// subscriber buffer) before the assembler could read them.
    dropped_total: u64,
}

/// Counts samples that were silently overwritten in an iceoryx2 subscriber
/// buffer before the single-threaded assembler intake could drain them.
///
/// This is a WARN-LEVEL, measurement-only instrument: it never fails a
/// stream. Detection relies on a per-channel publisher-side MONOTONIC index
/// (`SensorFrameHeader.sample_index` for sensors, `EncodedPacketHeader
/// .sequence_number` for cameras). A jump of more than 1 between consecutive
/// reads means the in-between samples were overwritten in the ring buffer.
///
/// Note: observation/action payloads (`JointVector15` / `ParallelVector2` /
/// `Pose7`) carry only `timestamp_us` and no sequence field, so exact intake
/// drop counting is impossible for them — a timestamp-only gap cannot
/// distinguish a real drop from a legitimately slow publisher. Those channels
/// are deliberately NOT instrumented here.
#[derive(Debug, Default)]
struct IntakeDropMonitor {
    channels: HashMap<String, ChannelDropState>,
}

impl IntakeDropMonitor {
    fn new() -> Self {
        Self::default()
    }

    /// Record an observed monotonic index for `channel_id` and return the
    /// number of samples dropped (gap size) since the previous observation.
    ///
    /// The first observation on a channel establishes a baseline and returns
    /// 0 regardless of the starting index. A non-increasing index (duplicate
    /// or out-of-order delivery) is treated as a 0-gap baseline update.
    fn observe(&mut self, channel_id: &str, index: u64) -> u64 {
        let state = match self.channels.get_mut(channel_id) {
            Some(state) => state,
            None => self.channels.entry(channel_id.to_string()).or_default(),
        };
        let gap = match state.last_index {
            Some(last) if index > last + 1 => index - last - 1,
            _ => 0,
        };
        state.last_index = Some(index);
        state.dropped_total += gap;
        gap
    }

    /// Observe a sample and emit a single `warn!` per gap event (not per
    /// dropped sample) when a drop is detected.
    fn observe_and_warn(&mut self, channel_id: &str, index: u64) {
        let prev = self
            .channels
            .get(channel_id)
            .and_then(|s| s.last_index)
            .map(|v| v + 1);
        let gap = self.observe(channel_id, index);
        if gap > 0 {
            log::warn!(
                "rollio-episode-mcap: intake drop on channel \"{channel_id}\": expected index {}, got {index} (dropped {gap}; channel total {})",
                prev.unwrap_or(index),
                self.dropped_total(channel_id),
            );
        }
    }

    #[cfg_attr(not(test), allow(dead_code))]
    fn dropped_total(&self, channel_id: &str) -> u64 {
        self.channels
            .get(channel_id)
            .map(|s| s.dropped_total)
            .unwrap_or(0)
    }

    /// Total samples dropped across all channels.
    fn grand_total(&self) -> u64 {
        self.channels.values().map(|s| s.dropped_total).sum()
    }

    /// Emit a summary of per-channel drop totals. No-op when nothing dropped,
    /// so a healthy run stays silent.
    fn log_summary(&self) {
        let total = self.grand_total();
        if total == 0 {
            return;
        }
        let mut per_channel: Vec<_> = self
            .channels
            .iter()
            .filter(|(_, s)| s.dropped_total > 0)
            .map(|(id, s)| format!("{id}={}", s.dropped_total))
            .collect();
        per_channel.sort();
        log::warn!(
            "rollio-episode-mcap: intake dropped {total} samples total ({})",
            per_channel.join(", "),
        );
    }
}

// ---------------------------------------------------------------------------
// Drain helpers
// ---------------------------------------------------------------------------

fn drain_control_events(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>,
    manager: &mut EpisodeManager,
) -> Result<bool, Box<dyn Error>> {
    loop {
        let Some(sample) = subscriber.receive()? else {
            return Ok(false);
        };
        if manager.on_control_event(*sample.payload()) {
            return Ok(true);
        }
    }
}

fn drain_extra_params_prepare_requests(
    server: &iceoryx2::port::server::Server<
        ipc::Service,
        EpisodeExtraParamsRequest,
        (),
        EpisodeExtraParamsResponse,
        (),
    >,
    manager: &mut EpisodeManager,
) -> Result<bool, Box<dyn Error>> {
    let mut made_progress = false;
    while let Some(active_request) = server.receive()? {
        let request = *active_request.payload();
        let response = manager.prepare_extra_params(&request);
        active_request
            .loan_uninit()?
            .write_payload(response)
            .send()?;
        made_progress = true;
    }
    Ok(made_progress)
}

fn drain_camera_packets(
    subscribers: &[CameraSubscriber],
    manager: &mut EpisodeManager,
    drop_monitor: &mut IntakeDropMonitor,
) -> Result<bool, Box<dyn Error>> {
    let mut changed = false;
    for cam in subscribers {
        loop {
            let Some(sample) = cam.packet_subscriber.receive()? else {
                break;
            };
            let header = sample.user_header();
            // Independent warn-only intake drop counter. The camera's own
            // fail-on-gap path (CameraStreamBuffer::observe_packet) is left
            // untouched; this only measures, and uses the same monotonic
            // sequence_number.
            drop_monitor.observe_and_warn(&cam.channel_id, header.sequence_number);
            manager.on_packet(&cam.channel_id, header, sample.payload());
            changed = true;
        }
    }
    Ok(changed)
}

fn drain_sensor_samples(
    subscribers: &[SensorSubscriber],
    manager: &mut EpisodeManager,
    drop_monitor: &mut IntakeDropMonitor,
) -> Result<bool, Box<dyn Error>> {
    let mut changed = false;
    for sensor in subscribers {
        loop {
            let Some(sample) = sensor.subscriber.receive()? else {
                break;
            };
            let header = *sample.user_header();
            // Primary intake drop signal: the publisher-side monotonic
            // sample_index. Tactile streams (~83 Hz, densest) are where the
            // ~6% loss was measured.
            drop_monitor.observe_and_warn(&sensor.config.channel_id, header.sample_index);
            manager.on_sensor_sample(&sensor.config.channel_id, header, sample.payload());
            changed = true;
        }
    }
    Ok(changed)
}

/// Map the `SensorFrameHeader.sensor_kind` discriminant back to the
/// typed `SensorStateKind`. Future enum variants land here as `None`,
/// causing the runtime to drop the sample with a warning rather than
/// panic — see `rollio-types/src/config.rs` discriminants.
fn sensor_kind_from_u32(d: u32) -> Option<SensorStateKind> {
    match d {
        0 => Some(SensorStateKind::ImuAccelGyro),
        1 => Some(SensorStateKind::TactilePointCloud2),
        _ => None,
    }
}

/// Decode the IMU sample payload (publisher emits 6 little-endian f32:
/// `[ax, ay, az, gx, gy, gz]`). Returns `None` if the byte length does
/// not match the expected 24 bytes — caller drops the sample.
fn decode_imu_payload(bytes: &[u8]) -> Option<[f64; 6]> {
    if bytes.len() != 24 {
        return None;
    }
    let mut out = [0.0_f64; 6];
    for (i, chunk) in bytes.chunks_exact(4).enumerate() {
        let arr = [chunk[0], chunk[1], chunk[2], chunk[3]];
        out[i] = f32::from_le_bytes(arr) as f64;
    }
    Some(out)
}

/// Decode the tactile point cloud payload (N×6 little-endian f32 rows
/// of `[x, y, z, fx, fy, fz]`). Returns `None` for any byte length that
/// is not a multiple of 24.
fn decode_tactile_payload(bytes: &[u8]) -> Option<Vec<[f32; 6]>> {
    if !bytes.len().is_multiple_of(24) {
        return None;
    }
    let n = bytes.len() / 24;
    let mut out = Vec::with_capacity(n);
    for row in bytes.chunks_exact(24) {
        let mut p = [0.0_f32; 6];
        for (i, c) in row.chunks_exact(4).enumerate() {
            p[i] = f32::from_le_bytes([c[0], c[1], c[2], c[3]]);
        }
        out.push(p);
    }
    Some(out)
}

fn drain_observations(
    subscribers: &[ObservationSubscriber],
    manager: &mut EpisodeManager,
) -> Result<bool, Box<dyn Error>> {
    let mut changed = false;
    for observation in subscribers {
        match &observation.subscriber {
            ObservationSubscriberKind::JointVector15(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_observation(
                    &observation.config.channel_id,
                    observation.config.state_kind,
                    payload.timestamp_us,
                    payload.values[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ObservationSubscriberKind::ParallelVector2(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_observation(
                    &observation.config.channel_id,
                    observation.config.state_kind,
                    payload.timestamp_us,
                    payload.values[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ObservationSubscriberKind::Pose7(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_observation(
                    &observation.config.channel_id,
                    observation.config.state_kind,
                    payload.timestamp_us,
                    payload.values.to_vec(),
                );
                changed = true;
            },
            ObservationSubscriberKind::ControllerInput(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_observation(
                    &observation.config.channel_id,
                    observation.config.state_kind,
                    payload.timestamp_us,
                    payload.observation_values().to_vec(),
                );
                changed = true;
            },
        }
    }
    Ok(changed)
}

fn drain_actions(
    subscribers: &[ActionSubscriber],
    manager: &mut EpisodeManager,
) -> Result<bool, Box<dyn Error>> {
    let mut changed = false;
    for action in subscribers {
        match &action.subscriber {
            ActionSubscriberKind::JointVector15(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_action(
                    &action.config.channel_id,
                    action.config.record_name(),
                    payload.timestamp_us,
                    payload.values[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ActionSubscriberKind::JointMitCommand15(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_action(
                    &action.config.channel_id,
                    action.config.record_name(),
                    payload.timestamp_us,
                    payload.position[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ActionSubscriberKind::ParallelVector2(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_action(
                    &action.config.channel_id,
                    action.config.record_name(),
                    payload.timestamp_us,
                    payload.values[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ActionSubscriberKind::ParallelMitCommand2(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_action(
                    &action.config.channel_id,
                    action.config.record_name(),
                    payload.timestamp_us,
                    payload.position[..payload.len as usize].to_vec(),
                );
                changed = true;
            },
            ActionSubscriberKind::Pose7(subscriber) => loop {
                let Some(sample) = subscriber.receive()? else {
                    break;
                };
                let payload = *sample.payload();
                manager.on_action(
                    &action.config.channel_id,
                    action.config.record_name(),
                    payload.timestamp_us,
                    payload.values.to_vec(),
                );
                changed = true;
            },
        }
    }
    Ok(changed)
}

fn unix_timestamp_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn camera_packet_header(sequence_number: u64, timestamp_us: u64) -> EncodedPacketHeader {
        let mut header = EncodedPacketHeader {
            sequence_number,
            source_timestamp_us: timestamp_us,
            ..EncodedPacketHeader::default()
        };
        header.set_keyframe(true);
        header
    }

    #[test]
    fn camera_stream_rejects_source_timestamp_regression() {
        let mut stream = CameraStreamBuffer::default();
        stream.observe_packet(&camera_packet_header(0, 1_000_000), b"first");
        stream.observe_packet(&camera_packet_header(1, 1_033_333), b"second");
        stream.observe_packet(&camera_packet_header(2, 1_000_000), b"flushed-tail");

        assert_eq!(stream.packets.len(), 2);
        assert!(stream
            .failed
            .as_deref()
            .is_some_and(|reason| reason.contains("timestamp regression")));
    }

    #[test]
    fn intake_drop_monitor_counts_gap() {
        let mut monitor = IntakeDropMonitor::new();
        // First sample on a channel never counts as a drop, regardless of
        // its starting index.
        for idx in [0u64, 1, 2] {
            assert_eq!(monitor.observe("tactile-l", idx), 0);
        }
        // Jump 2 -> 5 means indices 3 and 4 were overwritten before we read
        // them: a gap of 2.
        assert_eq!(monitor.observe("tactile-l", 5), 2);
        assert_eq!(monitor.observe("tactile-l", 6), 0);
        assert_eq!(monitor.dropped_total("tactile-l"), 2);
    }

    #[test]
    fn intake_drop_monitor_clean_run_no_drops() {
        let mut monitor = IntakeDropMonitor::new();
        for idx in [0u64, 1, 2, 3] {
            assert_eq!(monitor.observe("cam0", idx), 0);
        }
        assert_eq!(monitor.dropped_total("cam0"), 0);
    }

    #[test]
    fn intake_drop_monitor_channels_are_independent() {
        let mut monitor = IntakeDropMonitor::new();
        assert_eq!(monitor.observe("a", 0), 0);
        assert_eq!(monitor.observe("b", 0), 0);
        // Gap on a must not leak into b's accounting.
        assert_eq!(monitor.observe("a", 4), 3);
        assert_eq!(monitor.observe("b", 1), 0);
        assert_eq!(monitor.dropped_total("a"), 3);
        assert_eq!(monitor.dropped_total("b"), 0);
        assert_eq!(monitor.grand_total(), 3);
    }

    #[test]
    fn intake_drop_monitor_first_sample_high_index_no_drop() {
        let mut monitor = IntakeDropMonitor::new();
        // Publisher may already be at a high index when the assembler attaches;
        // the first observation must establish a baseline, not report a drop.
        assert_eq!(monitor.observe("late", 9_001), 0);
        assert_eq!(monitor.observe("late", 9_002), 0);
        assert_eq!(monitor.dropped_total("late"), 0);
    }

    #[test]
    fn stage_episode_mcap_flattens_episode_extra_params() {
        let root = tempfile::tempdir().expect("tempdir");
        let config = AssemblerRuntimeConfigV2 {
            lerobot: None,
            process_id: "mcap-test".into(),
            format: EpisodeFormat::Mcap,
            fps: 30,
            chunk_size: 1000,
            missing_eos_timeout_ms: 5000,
            staging_dir: root.path().to_string_lossy().into_owned(),
            staging_slots: 4,
            cameras: Vec::new(),
            observations: Vec::new(),
            actions: Vec::new(),
            sensors: Vec::new(),
            embedded_config_toml: "project_name = \"test\"\n".into(),
        };
        let mut extra_params = EpisodeExtraParams::new();
        extra_params.insert("person_id".into(), serde_json::json!(1));
        extra_params.insert("scene".into(), serde_json::json!("bin"));
        let mut episode = PendingEpisode::new(7, 1_000_000, &[], extra_params, None);
        episode.stop_time_us = Some(1_500_000);

        let staged = stage_episode_mcap(&config, root.path(), &episode).expect("stage mcap");
        let mapped = std::fs::read(staged.staging_dir.join("episode.mcap")).expect("mcap");
        let metadata = mcap::read::LinearReader::new(&mapped)
            .expect("linear reader")
            .filter_map(|record| match record.expect("record") {
                mcap::records::Record::Metadata(metadata) if metadata.name == "episode" => {
                    Some(metadata)
                }
                _ => None,
            })
            .next()
            .expect("episode metadata");

        assert_eq!(metadata.metadata["person_id"], "1");
        assert_eq!(metadata.metadata["scene"], "bin");
        assert!(!metadata.metadata.contains_key("rollio_extra"));
    }

    fn episode_with_camera_range(
        start_time_us: u64,
        stop_time_us: Option<u64>,
        camera_min_us: u64,
        camera_max_us: u64,
    ) -> PendingEpisode {
        let mut episode =
            PendingEpisode::new(1, start_time_us, &[], EpisodeExtraParams::new(), None);
        episode.stop_time_us = stop_time_us;
        let mut cam = CameraStreamBuffer::default();
        cam.packets.push(CameraPacket {
            timestamp_us: camera_min_us,
            data: Vec::new(),
        });
        cam.packets.push(CameraPacket {
            timestamp_us: camera_max_us,
            data: Vec::new(),
        });
        episode.camera_streams.insert("coracam_head".into(), cam);
        episode
    }

    fn two_samples(min_us: u64, max_us: u64) -> Vec<Sample> {
        vec![
            Sample {
                timestamp_us: min_us,
                values: vec![0.0],
            },
            Sample {
                timestamp_us: max_us,
                values: vec![0.0],
            },
        ]
    }

    #[test]
    fn stage_episode_mcap_writes_global_log_time_order() {
        // Build an episode where a camera channel and an observation channel
        // interleave in time: cam(100), obs(200), cam(300). The old
        // channel-grouped writer emits cam(100),cam(300),obs(200) — a backward
        // jump 300->200. A correct global merge emits 100,200,300.
        let root = tempfile::tempdir().expect("tempdir");
        let config = AssemblerRuntimeConfigV2 {
            lerobot: None,
            process_id: "mcap-test".into(),
            format: EpisodeFormat::Mcap,
            fps: 30,
            chunk_size: 1000,
            missing_eos_timeout_ms: 5000,
            staging_dir: root.path().to_string_lossy().into_owned(),
            staging_slots: 4,
            cameras: vec![rollio_types::config::AssemblerCameraRuntimeConfigV2 {
                channel_id: "coracam_head".into(),
                width: 640,
                height: 480,
                fps: 30,
                pixel_format: rollio_types::messages::PixelFormat::Nv12,
                codec: rollio_types::config::EncoderCodec::H264,
                recording_packet_topic: "rec/coracam_head".into(),
            }],
            observations: Vec::new(),
            actions: Vec::new(),
            sensors: Vec::new(),
            embedded_config_toml: "project_name = \"test\"\n".into(),
        };

        // Use a common clock domain so clock-alignment validation passes.
        let base = 1_780_000_000_000_000u64;
        let mut episode = PendingEpisode::new(1, base, &[], EpisodeExtraParams::new(), None);
        let mut cam = CameraStreamBuffer::default();
        cam.packets.push(CameraPacket {
            timestamp_us: base + 100,
            data: Vec::new(),
        });
        cam.packets.push(CameraPacket {
            timestamp_us: base + 300,
            data: Vec::new(),
        });
        episode.camera_streams.insert("coracam_head".into(), cam);
        episode.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            vec![Sample {
                timestamp_us: base + 200,
                values: vec![0.0],
            }],
        );

        // Cameras/observations write real messages, so a populated bfbs schema
        // directory is required (unlike the metadata-only tests).
        let bfbs_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../bfbs");
        let staged = stage_episode_mcap(&config, &bfbs_dir, &episode).expect("stage mcap");
        let mapped = std::fs::read(staged.staging_dir.join("episode.mcap")).expect("mcap");

        // MessageStream walks records in file order (decompressing chunks),
        // so the yielded log_time sequence is exactly the written order.
        let mut log_times = Vec::new();
        for message in mcap::MessageStream::new(&mapped).expect("message stream") {
            log_times.push(message.expect("message").log_time);
        }

        assert_eq!(log_times.len(), 3, "expected 3 messages, got {log_times:?}");
        for pair in log_times.windows(2) {
            assert!(
                pair[0] <= pair[1],
                "messages not in non-decreasing log_time order: {log_times:?}"
            );
        }
    }

    #[test]
    fn stage_episode_mcap_uses_custom_derived_action_name() {
        let root = tempfile::tempdir().expect("tempdir");
        let config = AssemblerRuntimeConfigV2 {
            lerobot: None,
            process_id: "mcap-test".into(),
            format: EpisodeFormat::Mcap,
            fps: 30,
            chunk_size: 1000,
            missing_eos_timeout_ms: 5000,
            staging_dir: root.path().to_string_lossy().into_owned(),
            staging_slots: 4,
            cameras: Vec::new(),
            observations: Vec::new(),
            actions: vec![AssemblerActionRuntimeConfigV2 {
                channel_id: "nero/arm".into(),
                command_kind: RobotCommandKind::JointPosition,
                command_topic: "nero/arm/actions/joint_position_ik".into(),
                record_name: Some("joint_position_ik".into()),
                training: true,
                retain_previous_sample: false,
                max_age_ms: None,
                value_len: 7,
            }],
            sensors: Vec::new(),
            embedded_config_toml: "project_name = \"test\"\n".into(),
        };
        let timestamp_us = 1_780_000_000_000_000;
        let mut manager = EpisodeManager::new(config.clone());
        manager.on_control_event(ControlEvent::RecordingStart {
            episode_index: 7,
            controller_ts_us: timestamp_us,
        });
        manager.on_action(
            "nero/arm",
            config.actions[0].record_name(),
            timestamp_us,
            vec![0.0; 7],
        );
        let episode = manager.episodes.get(&7).expect("active episode");
        let bfbs_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../bfbs");
        let staged = stage_episode_mcap(&config, &bfbs_dir, episode).expect("stage mcap");
        let mapped = std::fs::read(staged.staging_dir.join("episode.mcap")).expect("mcap");
        let topics = mcap::read::LinearReader::new(&mapped)
            .expect("linear reader")
            .filter_map(|record| match record.expect("record") {
                mcap::records::Record::Channel(channel) => Some(channel.topic),
                _ => None,
            })
            .collect::<Vec<_>>();

        assert!(topics
            .iter()
            .any(|topic| topic == "/action/nero/arm/joint_position_ik"));
        assert!(!topics
            .iter()
            .any(|topic| topic == "/action/nero/arm/joint_position"));
    }

    #[test]
    fn clock_alignment_accepts_aligned_episode() {
        let start = 1_780_000_000_000_000;
        let stop = start + 10_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop);
        ep.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            two_samples(start + 100_000, stop - 100_000),
        );
        assert!(
            validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US).is_ok()
        );
    }

    #[test]
    fn clock_alignment_accepts_episode_4_late_action_start() {
        // Actual rejected gap: the end-pose action started 2.074201 s after
        // the first camera packet but remained inside the recording window.
        let start = 1_786_448_077_839_487;
        let stop = start + 10_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop - 10_000);
        ep.action_samples.insert(
            "nero/arm/end_pose".into(),
            two_samples(start + 2_074_201, stop - 20_000),
        );

        assert!(
            validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US).is_ok()
        );
    }

    #[test]
    fn clock_alignment_accepts_action_starting_7_2_seconds_late() {
        let start = 1_780_000_000_000_000;
        let stop = start + 15_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop);
        ep.action_samples.insert(
            "nero/arm/end_pose".into(),
            two_samples(start + 7_200_000, stop - 10_000),
        );

        assert!(
            validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US).is_ok()
        );
    }

    #[test]
    fn clock_alignment_rejects_two_clock_domains() {
        // Gripper stuck at 2000-epoch while controller/camera use 2026 wall
        // clock. Span (~26 yr) must trip the gross clock-domain gate.
        let start = 1_780_000_000_000_000;
        let stop = start + 10_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop);
        ep.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            two_samples(946_687_178_738_134, 946_687_179_738_134),
        );

        let err = validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US)
            .expect_err("must reject 26-year split");
        assert!(err.contains("span"), "got: {err}");
    }

    #[test]
    fn clock_alignment_rejects_stream_shifted_past_stop() {
        // A full stream shifted +5 s cannot masquerade as a legal late start:
        // its tail also lands +5 s beyond the recording stop.
        let start = 1_780_000_000_000_000;
        let stop = start + 10_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop);
        ep.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            two_samples(start + 5_000_000, stop + 5_000_000),
        );

        let err = validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US)
            .expect_err("must reject stream extending past stop tolerance");
        assert!(err.contains("after recording stop"), "got: {err}");
    }

    #[test]
    fn clock_alignment_rejects_sample_before_start_tolerance() {
        let start = 1_780_000_000_000_000;
        let stop = start + 10_000_000;
        let mut ep = episode_with_camera_range(start, Some(stop), start, stop);
        ep.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            two_samples(start - CLOCK_WINDOW_TOL_US - 1, stop),
        );

        let err = validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US)
            .expect_err("must reject sample before start tolerance");
        assert!(err.contains("before recording start"), "got: {err}");
    }

    #[test]
    fn clock_alignment_without_stop_rejects_two_clock_domains() {
        let start = 1_780_000_000_000_000;
        let mut ep = episode_with_camera_range(start, None, start, start + 1_000_000);
        ep.observation_samples.insert(
            "left_gripper/gripper/joint_position".into(),
            two_samples(946_687_178_738_134, 946_687_179_738_134),
        );

        let err = validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US)
            .expect_err("must reject gross split without a stop timestamp");
        assert!(err.contains("span"), "got: {err}");
    }

    #[test]
    fn clock_alignment_without_stop_allows_late_channel_start() {
        let start = 1_780_000_000_000_000;
        let mut ep = episode_with_camera_range(start, None, start, start + 1_000_000);
        ep.action_samples.insert(
            "nero/arm/end_pose".into(),
            two_samples(start + 7_200_000, start + 8_000_000),
        );

        assert!(
            validate_episode_clock_alignment(&ep, CLOCK_WINDOW_TOL_US, CLOCK_MAX_SPAN_US).is_ok()
        );
    }

    #[test]
    fn stage_episode_mcap_injects_recording_metadata() {
        let root = tempfile::tempdir().expect("tempdir");
        let config = AssemblerRuntimeConfigV2 {
            lerobot: None,
            process_id: "mcap-test".into(),
            format: EpisodeFormat::Mcap,
            fps: 30,
            chunk_size: 1000,
            missing_eos_timeout_ms: 5000,
            staging_dir: root.path().to_string_lossy().into_owned(),
            staging_slots: 4,
            cameras: Vec::new(),
            observations: Vec::new(),
            actions: Vec::new(),
            sensors: Vec::new(),
            embedded_config_toml: "project_name = \"test\"\n".into(),
        };
        // Producer-shaped snapshot: record_name -> { key -> string value }.
        // Includes a reserved "episode" record that must be refused.
        let snapshot = serde_json::json!({
            "camera_info": { "cam_head": "{\"k\":[600.0],\"width\":640}" },
            "tf_static": { "cam": "{\"parent_frame_id\":\"base\"}" },
            "episode": { "evil": "should-be-skipped" },
        })
        .to_string();
        let mut episode =
            PendingEpisode::new(9, 1_000_000, &[], EpisodeExtraParams::new(), Some(snapshot));
        episode.stop_time_us = Some(1_500_000);

        let staged = stage_episode_mcap(&config, root.path(), &episode).expect("stage mcap");
        let mapped = std::fs::read(staged.staging_dir.join("episode.mcap")).expect("mcap");
        let records: Vec<_> = mcap::read::LinearReader::new(&mapped)
            .expect("linear reader")
            .filter_map(|record| match record.expect("record") {
                mcap::records::Record::Metadata(metadata) => Some(metadata),
                _ => None,
            })
            .collect();

        let camera_info = records
            .iter()
            .find(|m| m.name == "camera_info")
            .expect("camera_info record present");
        assert!(camera_info.metadata["cam_head"].contains("\"k\""));
        assert!(records.iter().any(|m| m.name == "tf_static"));

        // The reserved "episode" record must be the assembler's own, not the
        // producer's evil one.
        let episode_rec = records
            .iter()
            .find(|m| m.name == "episode")
            .expect("episode record present");
        assert!(!episode_rec.metadata.contains_key("evil"));
        assert_eq!(episode_rec.metadata["episode_index"], "9");
    }
}
