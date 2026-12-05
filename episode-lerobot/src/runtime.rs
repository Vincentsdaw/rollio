//! `rollio-episode-lerobot` runtime — packets-only assembler.
//!
//! Subscribes to:
//! - `CONTROL_EVENTS_SERVICE` for episode lifecycle
//! - per-camera `…/recording-packets`
//! - per-observation state topic
//! - per-action command or derived-action topic
//! - `EPISODE_READY_SERVICE` (publisher)
//!
//! Maintains per-`(channel, episode)` packet buffers, validates
//! sequence numbers as packets arrive, and stages the episode after
//! every camera has emitted `EndOfStream`. A bounded
//! `missing_eos_timeout_ms` removes stuck episodes when the encoder
//! crashes mid-recording.

use crate::dataset::{
    action_key, observation_key, remove_episode_artifacts, stage_episode, ActionSample,
    EpisodeAssemblyInput, ObservationSample, StagedEpisode,
};
use crate::packets::RecordingStreamBuffer;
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
    EPISODE_LIFECYCLE_MAX_SUBSCRIBERS, EPISODE_READY_SERVICE, STATE_BUFFER, STATE_MAX_NODES,
    STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    AssemblerActionRuntimeConfigV2, AssemblerObservationRuntimeConfigV2, AssemblerRuntimeConfigV2,
    EpisodeFormat, RobotCommandKind, RobotStateKind,
};
use rollio_types::messages::{
    validate_episode_extra_params, BackpressureEvent, ControlEvent, EncodedPacketHeader,
    EncodedPacketKind, EpisodeDropped, EpisodeExtraParams, EpisodeExtraParamsRequest,
    EpisodeExtraParamsResponse, EpisodeReady, FixedString256, FixedString64, JointMitCommand15,
    JointVector15, ParallelMitCommand2, ParallelVector2, Pose7, XrControllerInput,
};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::error::Error;
use std::path::PathBuf;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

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
// Robot state / action subscribers (unchanged from the file-mode
// implementation; state/action plumbing did not change)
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

#[derive(Debug, Clone)]
struct PendingEpisode {
    episode_index: u32,
    start_time_us: u64,
    stop_time_us: Option<u64>,
    keep_requested: bool,
    ready_wait_started_us: Option<u64>,
    observation_samples: BTreeMap<String, Vec<ObservationSample>>,
    action_samples: BTreeMap<String, Vec<ActionSample>>,
    extra_params: EpisodeExtraParams,
    /// Per-channel packet streams. Populated as packets arrive and
    /// finalized when each camera observes `EndOfStream`.
    camera_streams: BTreeMap<String, RecordingStreamBuffer>,
    /// Channels that have reported a sequence error or other failure
    /// while accumulating packets. The episode is removed on the next
    /// `dispatch_ready_episodes` tick.
    failed_cameras: Vec<String>,
}

impl PendingEpisode {
    fn new(
        episode_index: u32,
        start_time_us: u64,
        channel_ids: &[String],
        extra_params: EpisodeExtraParams,
    ) -> Self {
        let mut camera_streams = BTreeMap::new();
        for channel_id in channel_ids {
            camera_streams.insert(channel_id.clone(), RecordingStreamBuffer::default());
        }
        Self {
            episode_index,
            start_time_us,
            stop_time_us: None,
            keep_requested: false,
            ready_wait_started_us: None,
            observation_samples: BTreeMap::new(),
            action_samples: BTreeMap::new(),
            extra_params,
            camera_streams,
            failed_cameras: Vec::new(),
        }
    }

    fn as_assembly_input(&self) -> EpisodeAssemblyInput {
        EpisodeAssemblyInput {
            episode_index: self.episode_index,
            start_time_us: self.start_time_us,
            stop_time_us: self.stop_time_us.unwrap_or(self.start_time_us),
            observation_samples: self.observation_samples.clone(),
            action_samples: self.action_samples.clone(),
            extra_params: self.extra_params.clone(),
            camera_streams: self.camera_streams.clone(),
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

// Control events and state samples arrive on independent IPC queues. Retain a
// bounded window so row zero can select a real sample at or before start.
#[derive(Default)]
struct SampleHistory(BTreeMap<String, VecDeque<ObservationSample>>);

impl SampleHistory {
    fn remember(&mut self, key: &str, sample: &ObservationSample) {
        let samples = self.0.entry(key.to_owned()).or_default();
        if samples.len() == 64 {
            samples.pop_front();
        }
        samples.push_back(sample.clone());
    }

    fn at_start(&self, start: u64) -> BTreeMap<String, Vec<ObservationSample>> {
        self.0
            .iter()
            .map(|(key, window)| {
                let first = window
                    .iter()
                    .rposition(|s| s.timestamp_us <= start)
                    .unwrap_or(0);
                (key.clone(), window.iter().skip(first).cloned().collect())
            })
            .collect()
    }
}

struct EpisodeManager {
    config: AssemblerRuntimeConfigV2,
    active_episode_index: Option<u32>,
    episodes: BTreeMap<u32, PendingEpisode>,
    prepared_extra_params: BTreeMap<u32, EpisodeExtraParams>,
    camera_channel_ids: Vec<String>,
    // Opt-in causal start history, independent of driver and stream names.
    start_history: Option<(SampleHistory, SampleHistory)>,
    fault_shutdown: bool,
}

impl EpisodeManager {
    fn new(config: AssemblerRuntimeConfigV2) -> Self {
        let camera_channel_ids = config
            .cameras
            .iter()
            .map(|c| c.channel_id.clone())
            .collect();
        let start_history = config
            .actions
            .iter()
            .any(|a| a.retain_previous_sample)
            .then(Default::default);
        Self {
            config,
            start_history,
            fault_shutdown: false,
            active_episode_index: None,
            episodes: BTreeMap::new(),
            prepared_extra_params: BTreeMap::new(),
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
                eprintln!("rollio-episode-lerobot: RecordingStart episode={episode_index} start_us={controller_ts_us}");
                let extra_params = self
                    .prepared_extra_params
                    .remove(&episode_index)
                    .unwrap_or_default();
                let mut episode = PendingEpisode::new(
                    episode_index,
                    controller_ts_us,
                    &self.camera_channel_ids,
                    extra_params,
                );
                if let Some((observations, actions)) = &self.start_history {
                    episode.observation_samples = observations.at_start(controller_ts_us);
                    episode.action_samples = actions.at_start(controller_ts_us);
                }
                self.episodes.insert(episode_index, episode);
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
                    eprintln!("rollio-episode-lerobot: RecordingStop episode={episode_index} stop_us={controller_ts_us}; waiting for Keep and camera EndOfStream");
                } else {
                    eprintln!("rollio-episode-lerobot: WARNING RecordingStop for unknown episode={episode_index}");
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
                    eprintln!("rollio-episode-lerobot: EpisodeKeep episode={episode_index}; save requested");
                } else {
                    eprintln!("rollio-episode-lerobot: WARNING EpisodeKeep for unknown episode={episode_index}; nothing to stage");
                }
                false
            }
            ControlEvent::EpisodeDiscard { episode_index } => {
                eprintln!("rollio-episode-lerobot: EpisodeDiscard episode={episode_index}");
                if self.episodes.remove(&episode_index).is_some() {
                    remove_episode_artifacts(&self.config.staging_dir, episode_index);
                }
                if self.active_episode_index == Some(episode_index) {
                    self.active_episode_index = None;
                }
                false
            }
            ControlEvent::FaultShutdown => {
                self.fault_shutdown = true;
                false
            }
            ControlEvent::Shutdown => true,
            ControlEvent::ModeSwitch { .. } => false,
        }
    }

    fn recover_unconfirmed(&mut self) -> Result<(), Box<dyn Error>> {
        let indices: Vec<_> = self
            .episodes
            .iter()
            .filter(|(_, e)| !e.keep_requested)
            .map(|(id, _)| *id)
            .collect();
        for index in indices {
            let episode = &self.episodes[&index];
            let directory = PathBuf::from(&self.config.staging_dir)
                .join("recovery")
                .join(format!(
                    "{}-{}-{}",
                    unix_timestamp_us(),
                    std::process::id(),
                    index
                ));
            std::fs::create_dir_all(&directory)?;
            let input = EpisodeAssemblyInput {
                episode_index: index,
                start_time_us: episode.start_time_us,
                stop_time_us: episode.stop_time_us.unwrap_or_else(unix_timestamp_us),
                observation_samples: episode.observation_samples.clone(),
                action_samples: episode.action_samples.clone(),
                extra_params: episode.extra_params.clone(),
                camera_streams: episode.camera_streams.clone(),
            };
            crate::raw::write_episode_raw_dump(&directory, &self.config, &input)?;
            let mut cameras = BTreeMap::new();
            for (channel, stream) in &input.camera_streams {
                let folder = directory
                    .join("packets")
                    .join(crate::dataset::sanitize_component(channel));
                std::fs::create_dir_all(&folder)?;
                let mut records = Vec::new();
                for (i, packet) in stream.packets.iter().enumerate() {
                    let file = format!("{i:08}.bin");
                    std::fs::write(folder.join(&file), &packet.payload)?;
                    records.push(serde_json::json!({"file": file, "pts_us": packet.header.pts_us,
                        "dts_us": packet.header.dts_us, "source_timestamp_us": packet.header.source_timestamp_us,
                        "sequence_number": packet.header.sequence_number, "flags": packet.header.flags,
                        "duration_us": packet.header.duration_us, "source_frame_index": packet.header.source_frame_index}));
                }
                cameras.insert(
                    channel,
                    serde_json::json!({"eos": stream.eos_received,
                    "failed": stream.failed, "packets": records,
                    "codec": stream.config.as_ref().map(|c| c.codec.as_str()),
                    "width": stream.config.as_ref().map(|c| c.width),
                    "height": stream.config.as_ref().map(|c| c.height),
                    "extradata": stream.config.as_ref().map(|c| &c.extradata)}),
                );
            }
            std::fs::write(
                directory.join("recovery.json"),
                serde_json::to_vec_pretty(&serde_json::json!({
                    "reason": if self.fault_shutdown { "child_failure" } else { "shutdown_before_keep" },
                    "valid_episode": false, "episode_index": index,
                    "start_time_us": input.start_time_us, "stop_time_us": input.stop_time_us,
                    "embedded_config_toml": self.config.embedded_config_toml, "cameras": cameras,
                    "extra_params": input.extra_params,
                }))?,
            )?;
            eprintln!("rollio-episode-lerobot: unconfirmed capture preserved at {} (not a valid dataset episode)", directory.display());
            self.episodes.remove(&index);
        }
        self.active_episode_index = None;
        Ok(())
    }

    fn on_observation(
        &mut self,
        channel_id: &str,
        state_kind: RobotStateKind,
        timestamp_us: u64,
        values: Vec<f64>,
    ) {
        let key = observation_key(channel_id, state_kind);
        let sample = ObservationSample {
            timestamp_us,
            values,
        };
        if let Some((observations, _)) = &mut self.start_history {
            observations.remember(&key, &sample);
        }
        if let Some(episode) = self
            .active_episode_index
            .and_then(|i| self.episodes.get_mut(&i))
        {
            episode
                .observation_samples
                .entry(key)
                .or_default()
                .push(sample);
        }
    }

    fn on_action(
        &mut self,
        channel_id: &str,
        record_name: &str,
        timestamp_us: u64,
        values: Vec<f64>,
    ) {
        let key = action_key(channel_id, record_name);
        let sample = ObservationSample {
            timestamp_us,
            values,
        };
        if let Some((_, actions)) = &mut self.start_history {
            actions.remember(&key, &sample);
        }
        if let Some(episode) = self
            .active_episode_index
            .and_then(|i| self.episodes.get_mut(&i))
        {
            episode.action_samples.entry(key).or_default().push(sample);
        }
    }

    fn on_packet(&mut self, channel_id: &str, header: &EncodedPacketHeader, payload: &[u8]) {
        let episode_index = header.episode_index;
        let Some(episode) = self.episodes.get_mut(&episode_index) else {
            // Late packet for an unknown episode (or one we already
            // dispatched): drop. Late join across an episode boundary
            // is an encoder bug, not an assembler one.
            return;
        };
        let Some(buffer) = episode.camera_streams.get_mut(channel_id) else {
            return;
        };
        match header.kind {
            EncodedPacketKind::Packet => buffer.observe_packet(header, payload),
            EncodedPacketKind::EndOfStream => {
                if !buffer.eos_received {
                    eprintln!("rollio-episode-lerobot: EndOfStream episode={episode_index} camera={channel_id} packets={}", buffer.packets.len());
                }
                buffer.observe_eos(header);
            }
        }
        if buffer.failed.is_some() && !episode.failed_cameras.iter().any(|id| id == channel_id) {
            episode.failed_cameras.push(channel_id.to_string());
        }
    }

    fn ready_failed_and_timed_out(&self, now_us: u64) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
        let mut ready = Vec::new();
        let mut failed = Vec::new();
        let mut timed_out = Vec::new();
        let timeout_us = self.config.missing_eos_timeout_ms.saturating_mul(1_000);
        let expected_cameras = self.config.cameras.len();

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
        (ready, failed, timed_out)
    }

    fn dispatch_ready_episodes(
        &mut self,
        worker: &mpsc::Sender<WorkerCommand>,
    ) -> Result<DispatchOutcome, Box<dyn Error>> {
        let now_us = unix_timestamp_us();
        let (ready_indices, failed_indices, timed_out_indices) =
            self.ready_failed_and_timed_out(now_us);
        let mut outcome = DispatchOutcome::default();

        for episode_index in failed_indices {
            if let Some(episode) = self.episodes.remove(&episode_index) {
                eprintln!(
                    "rollio-episode-lerobot: discarding episode {episode_index} due to packet stream failure ({:?})",
                    episode.failed_cameras
                );
                remove_episode_artifacts(&self.config.staging_dir, episode_index);
                outcome.dropped.push(DropNotice {
                    episode_index,
                    reason: "packet_stream_failure",
                    backpressure: false,
                });
                outcome.changed = true;
            }
        }

        for episode_index in timed_out_indices {
            if self.episodes.remove(&episode_index).is_some() {
                eprintln!(
                    "rollio-episode-lerobot: discarding episode {episode_index} after waiting {} ms for missing EndOfStream",
                    self.config.missing_eos_timeout_ms
                );
                remove_episode_artifacts(&self.config.staging_dir, episode_index);
                outcome.dropped.push(DropNotice {
                    episode_index,
                    reason: "missing_end_of_stream",
                    backpressure: false,
                });
                outcome.changed = true;
            }
        }

        for episode_index in ready_indices {
            let Some(episode) = self.episodes.remove(&episode_index) else {
                continue;
            };
            eprintln!("rollio-episode-lerobot: staging episode={episode_index} cameras={} observation_samples={} action_samples={}",
                episode.camera_streams.len(), episode.observation_samples.values().map(Vec::len).sum::<usize>(),
                episode.action_samples.values().map(Vec::len).sum::<usize>());
            // The assembler no longer bounds staging-directory occupancy; storage
            // owns the staged file once `EpisodeReady` is published. Always hand the
            // ready episode to the stage worker.
            worker
                .send(WorkerCommand::Stage(episode.as_assembly_input()))
                .map_err(|error| -> Box<dyn Error> {
                    format!("staging worker disconnected: {error}").into()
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
    /// Short, machine-grep-able reason. Surfaces in `EpisodeDropped.reason`
    /// and (for `backpressure: true`) in the `BackpressureEvent.queue_name`.
    reason: &'static str,
    /// True when the drop is caused by the assembler running out of
    /// staging slots and should also block new `RecordingStart` commands
    /// at the controller via `BackpressureEvent`.
    backpressure: bool,
}

// ---------------------------------------------------------------------------
// Staging worker
// ---------------------------------------------------------------------------

enum WorkerCommand {
    Stage(EpisodeAssemblyInput),
    Shutdown,
}

enum WorkerEvent {
    Staged(StagedEpisode),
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
) -> Result<StageWorkerHandles, Box<dyn Error>> {
    let (cmd_tx, cmd_rx) = mpsc::channel::<WorkerCommand>();
    let (evt_tx, evt_rx) = mpsc::channel::<WorkerEvent>();
    let handle = thread::Builder::new()
        .name("rollio-lerobot-staging-worker".into())
        .spawn(move || stage_worker_main(config, cmd_rx, evt_tx))?;
    Ok((cmd_tx, evt_rx, handle))
}

fn stage_worker_main(
    config: AssemblerRuntimeConfigV2,
    cmd_rx: mpsc::Receiver<WorkerCommand>,
    evt_tx: mpsc::Sender<WorkerEvent>,
) {
    while let Ok(cmd) = cmd_rx.recv() {
        match cmd {
            WorkerCommand::Stage(input) => match stage_episode(&config, &input) {
                Ok(staged) => {
                    let _ = evt_tx.send(WorkerEvent::Staged(staged));
                }
                Err(error) => {
                    let _ = evt_tx.send(WorkerEvent::Error {
                        episode_index: input.episode_index,
                        message: error.to_string(),
                    });
                }
            },
            WorkerCommand::Shutdown => break,
        }
    }
    let _ = evt_tx.send(WorkerEvent::ShutdownComplete);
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
        (None, None) => Err("rollio-episode-lerobot requires --config or --config-inline".into()),
        (Some(_), Some(_)) => {
            Err("rollio-episode-lerobot config flags are mutually exclusive".into())
        }
    }
}

pub fn run_with_config(config: AssemblerRuntimeConfigV2) -> Result<(), Box<dyn Error>> {
    if config.format != EpisodeFormat::LeRobotV2_1 {
        return Err(format!(
            "rollio-episode-lerobot supports format=lerobot-v2.1 only, got {:?}",
            config.format
        )
        .into());
    }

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

    let process_id = config.process_id.clone();
    let (worker_tx, worker_rx, worker_handle) = spawn_stage_worker(config.clone())?;
    let mut manager = EpisodeManager::new(config);
    eprintln!(
        "rollio-episode-lerobot: ready pid={} cameras={} observations={} actions={} staging_dir={}",
        std::process::id(),
        camera_subscribers.len(),
        observation_subscribers.len(),
        action_subscribers.len(),
        manager.config.staging_dir
    );
    let mut last_progress = Instant::now();

    let mut shutdown_requested = false;
    'main_loop: loop {
        let mut made_progress = false;
        made_progress |=
            drain_extra_params_prepare_requests(&extra_params_prepare_server, &mut manager)?;
        if drain_control_events(&control_subscriber, &mut manager)? {
            shutdown_requested = true;
        }
        made_progress |= drain_camera_packets(&camera_subscribers, &mut manager)?;
        made_progress |= drain_observations(&observation_subscribers, &mut manager)?;
        made_progress |= drain_actions(&action_subscribers, &mut manager)?;

        if shutdown_requested {
            manager.recover_unconfirmed()?;
        }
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
                WorkerEvent::Staged(staged) => {
                    eprintln!(
                        "rollio-episode-lerobot: staged episode={} path={}; notifying storage",
                        staged.episode_index,
                        staged.staging_dir.display()
                    );
                    episode_ready_publisher.send_copy(EpisodeReady {
                        episode_index: staged.episode_index,
                        staging_dir: FixedString256::new(&staged.staging_dir.to_string_lossy()),
                    })?;
                    made_progress = true;
                }
                WorkerEvent::Error {
                    episode_index,
                    message,
                } => {
                    eprintln!(
                        "rollio-episode-lerobot: staging worker error for episode {episode_index}: {message}"
                    );
                    remove_episode_artifacts(&manager.config.staging_dir, episode_index);
                    publish_drop(
                        &backpressure_publisher,
                        &episode_dropped_publisher,
                        &process_id,
                        DropNotice {
                            episode_index,
                            reason: "stage_error",
                            backpressure: false,
                        },
                    )?;
                    made_progress = true;
                }
                WorkerEvent::ShutdownComplete => break 'main_loop,
            }
        }

        if last_progress.elapsed() >= Duration::from_secs(5) {
            for (index, episode) in &manager.episodes {
                eprintln!("rollio-episode-lerobot: progress episode={index} stop={} keep={} camera_eos={}/{} packets={} observations={} actions={}",
                    episode.stop_time_us.is_some(), episode.keep_requested,
                    episode.camera_streams.values().filter(|x| x.eos_received).count(), manager.camera_channel_ids.len(),
                    episode.camera_streams.values().map(|x| x.packets.len()).sum::<usize>(),
                    episode.observation_samples.values().map(Vec::len).sum::<usize>(),
                    episode.action_samples.values().map(Vec::len).sum::<usize>());
            }
            last_progress = Instant::now();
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

    drop(worker_tx);
    let _ = worker_handle.join();
    Ok(())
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
) -> Result<bool, Box<dyn Error>> {
    let mut changed = false;
    for cam in subscribers {
        loop {
            let Some(sample) = cam.packet_subscriber.receive()? else {
                break;
            };
            manager.on_packet(&cam.channel_id, sample.user_header(), sample.payload());
            changed = true;
        }
    }
    Ok(changed)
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

// Suppress unused-import warning for `HashMap` (kept here for the
// sequence-buffer growth metrics that will land with the smoke tests).
#[allow(dead_code)]
fn _unused_hashmap() -> HashMap<u32, ()> {
    HashMap::new()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::EpisodeFormat;

    fn manager_with_slots(staging_slots: u32) -> EpisodeManager {
        let config = AssemblerRuntimeConfigV2 {
            lerobot: None,
            process_id: "episode-lerobot-test".into(),
            format: EpisodeFormat::LeRobotV2_1,
            fps: 30,
            chunk_size: 1000,
            missing_eos_timeout_ms: 5000,
            staging_dir: std::env::temp_dir()
                .join("rollio-slot-test")
                .to_string_lossy()
                .into_owned(),
            staging_slots,
            cameras: Vec::new(),
            observations: Vec::new(),
            actions: Vec::new(),
            sensors: Vec::new(),
            embedded_config_toml: "stub".into(),
        };
        EpisodeManager::new(config)
    }

    fn push_ready_episode(manager: &mut EpisodeManager, episode_index: u32) {
        let mut episode = PendingEpisode::new(
            episode_index,
            1_000_000 + episode_index as u64,
            &[],
            EpisodeExtraParams::new(),
        );
        episode.stop_time_us = Some(episode.start_time_us + 1_000_000);
        episode.keep_requested = true;
        manager.episodes.insert(episode_index, episode);
    }

    #[test]
    fn three_rgb_streams_share_one_episode_and_all_must_finish() {
        let stream = crate::muxer::ffmpeg_video::tests::build_annex_b_h264_stream()
            .unwrap()
            .expect("libx264 required for RGB collection regression");
        let text = include_str!("../../config/xrobot-piper-dual.toml");
        let project: rollio_types::config::ProjectConfig = text.parse().unwrap();
        let mut config = project.assembler_runtime_config_v2(text.into());
        config.lerobot = None;
        // This rejection/recovery case explicitly opts into a bounded action age.
        for action in config.actions.iter_mut().filter(|action| action.training) {
            action.max_age_ms = Some(100);
        }
        // Small synthetic frames test the same assembler/muxer without hardware.
        for camera in &mut config.cameras {
            camera.width = 64;
            camera.height = 48;
        }
        let dir = std::env::temp_dir().join(format!(
            "rollio-three-rgb-{}-{}",
            std::process::id(),
            unix_timestamp_us()
        ));
        config.staging_dir = dir.to_string_lossy().into_owned();
        let mut manager = EpisodeManager::new(config.clone());
        manager.on_control_event(ControlEvent::RecordingStart {
            episode_index: 0,
            controller_ts_us: 1_000_000,
        });
        for obs in &config.observations {
            manager.on_observation(
                &obs.channel_id,
                obs.state_kind,
                1_000_000,
                vec![0.0; obs.value_len as usize],
            );
        }
        for action in &config.actions {
            manager.on_action(
                &action.channel_id,
                action.record_name(),
                1_000_000,
                vec![0.0; action.value_len as usize],
            );
        }
        for camera in &config.cameras {
            for packet in &stream.packets {
                manager.on_packet(&camera.channel_id, &packet.header, &packet.payload);
            }
        }
        manager.on_control_event(ControlEvent::RecordingStop {
            episode_index: 0,
            controller_ts_us: 1_133_333,
        });
        manager.on_control_event(ControlEvent::EpisodeKeep { episode_index: 0 });
        let (tx, rx) = mpsc::channel();
        let mut eos = stream.packets.last().unwrap().header;
        eos.kind = EncodedPacketKind::EndOfStream;
        eos.sequence_number += 1;
        eos.payload_len = 0;
        for camera in &config.cameras[..2] {
            manager.on_packet(&camera.channel_id, &eos, &[]);
        }
        manager.dispatch_ready_episodes(&tx).unwrap();
        assert!(rx.try_recv().is_err(), "must wait for third camera EOS");
        manager.on_packet(&config.cameras[2].channel_id, &eos, &[]);
        manager.dispatch_ready_episodes(&tx).unwrap();
        let WorkerCommand::Stage(episode) = rx.recv().unwrap() else {
            panic!("stage expected")
        };
        let staged = stage_episode(&config, &episode).unwrap();
        for camera in &config.cameras {
            let path = staged
                .staging_dir
                .join(crate::lerobot::staged_video_relative_path(
                    0,
                    config.chunk_size,
                    &camera.channel_id,
                    "mp4",
                ));
            assert!(std::fs::metadata(path).unwrap().len() > 0);
        }
        let rows = crate::lerobot::build_episode_rows(&config, &episode);
        assert_eq!(rows.row_count(), 4);
        assert!(rows.action_rows.iter().all(|row| row.len() == 16));
        // Optional retained synthetic fixture for the official Python loader smoke test.
        if let Ok(export) = std::env::var("ROLLIO_TEST_EXPORT_DIR") {
            fn copy_tree(source: &std::path::Path, target: &std::path::Path) {
                std::fs::create_dir_all(target).unwrap();
                for entry in std::fs::read_dir(source).unwrap() {
                    let entry = entry.unwrap();
                    let destination = target.join(entry.file_name());
                    if entry.file_type().unwrap().is_dir() {
                        copy_tree(&entry.path(), &destination);
                    } else {
                        std::fs::copy(entry.path(), destination).unwrap();
                    }
                }
            }
            copy_tree(&staged.staging_dir, std::path::Path::new(&export));
        }
        let mut invalid = episode.clone();
        invalid.episode_index = 1;
        invalid.stop_time_us = invalid.start_time_us + 300_000;
        let error = stage_episode(&config, &invalid).unwrap_err().to_string();
        assert!(error.contains("invalid training action"));
        let recovery = std::fs::read_dir(dir.join("recovery"))
            .unwrap()
            .next()
            .unwrap()
            .unwrap()
            .path();
        assert!(recovery.join("validation_error.json").exists());
        assert!(recovery.join("raw").exists());
        assert!(recovery.join("videos").exists());
        assert!(!dir.join("episode_000001").exists());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn fault_shutdown_preserves_unconfirmed_samples_without_keeping_episode() {
        let dir = std::env::temp_dir().join(format!(
            "rollio-recovery-{}-{}",
            std::process::id(),
            unix_timestamp_us()
        ));
        let mut manager = manager_with_slots(1);
        manager.config.staging_dir = dir.to_string_lossy().into_owned();
        manager.config.observations.push(
            rollio_types::config::AssemblerObservationRuntimeConfigV2 {
                channel_id: "test/arm".into(),
                state_kind: RobotStateKind::JointPosition,
                state_topic: "test/arm/states/joint_position".into(),
                value_len: 6,
            },
        );
        manager.on_control_event(ControlEvent::RecordingStart {
            episode_index: 0,
            controller_ts_us: 1000,
        });
        manager.on_observation(
            "test/arm",
            RobotStateKind::JointPosition,
            1500,
            vec![1.0; 6],
        );
        manager.on_control_event(ControlEvent::RecordingStop {
            episode_index: 0,
            controller_ts_us: 2000,
        });
        manager.on_control_event(ControlEvent::FaultShutdown);
        assert!(manager.on_control_event(ControlEvent::Shutdown));
        manager.recover_unconfirmed().unwrap();
        assert!(manager.episodes.is_empty());
        let recovered = std::fs::read_dir(dir.join("recovery"))
            .unwrap()
            .next()
            .unwrap()
            .unwrap()
            .path();
        let metadata: serde_json::Value =
            serde_json::from_slice(&std::fs::read(recovered.join("recovery.json")).unwrap())
                .unwrap();
        assert_eq!(metadata["reason"], "child_failure");
        assert_eq!(metadata["valid_episode"], false);
        assert!(!recovered.join("meta/info.json").exists());
        assert!(recovered
            .join("raw/chunk-000/episode_000000/test__arm__joint_position.parquet")
            .is_file());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn dual_piper_stages_following_park_and_retained_home_as_one_episode() {
        let text = include_str!("../../config/xrobot-piper-dual.toml");
        let project: rollio_types::config::ProjectConfig = text.parse().unwrap();
        let mut config = project.assembler_runtime_config_v2(text.into());
        config.cameras.clear();
        let mut manager = EpisodeManager::new(config.clone());
        let start = 1_000_000;
        for tick in 0..=40 {
            if tick == 1 {
                manager.on_control_event(ControlEvent::RecordingStart {
                    episode_index: 0,
                    controller_ts_us: start,
                });
            }
            for (i, obs) in config.observations.iter().enumerate() {
                let t = start - 5300 + tick * 5000 + i as u64 * 100;
                manager.on_observation(
                    &obs.channel_id,
                    obs.state_kind,
                    t,
                    vec![i as f64 + tick as f64; obs.value_len as usize],
                );
            }
            for (i, action) in config.actions.iter().enumerate() {
                let t = start - 2000 + tick * 20_000 + i as u64 * 100;
                let values = match action.record_name() {
                    "joint_position_target" => {
                        // Follow, then interpolate toward Home and retain zero.
                        let target = i as f64 * (25_u64.saturating_sub(tick).min(15) as f64 / 15.0);
                        vec![target; 6]
                    }
                    "parallel_width_and_enable" => vec![0.04, if tick < 10 { 1.0 } else { 0.0 }],
                    // Physical gripper requests stop at Park. Raw arm sends
                    // stop at the end of the trajectory and fixed hold.
                    "parallel_position_sent" if tick >= 10 => continue,
                    "joint_position_sent" if tick > 25 => continue,
                    _ => vec![i as f64; action.value_len as usize],
                };
                manager.on_action(&action.channel_id, action.record_name(), t, values);
            }
        }
        manager.on_control_event(ControlEvent::RecordingStop {
            episode_index: 0,
            controller_ts_us: start + 800_000,
        });
        manager.on_control_event(ControlEvent::EpisodeKeep { episode_index: 0 });
        let (sender, receiver) = mpsc::channel();
        manager.dispatch_ready_episodes(&sender).unwrap();
        let WorkerCommand::Stage(episode) = receiver.recv().unwrap() else {
            panic!("stage expected")
        };
        let rows = crate::lerobot::build_episode_rows(&config, &episode);
        assert_eq!(rows.row_count(), 24);
        let width = f64::from(0.04_f32);
        // The first row uses the real causal samples from before RecordingStart.
        assert_eq!(
            rows.action_rows[0],
            [vec![2.0; 6], vec![width, 1.0], vec![7.0; 6], vec![width, 1.0]].concat()
        );
        assert!(rows.action_rows[10][0] > 0.0 && rows.action_rows[10][0] < 2.0);
        assert_eq!(rows.action_rows[10][7], 0.0);
        assert_eq!(rows.action_rows[10][15], 0.0);
        assert_eq!(
            rows.action_rows[23],
            [vec![0.0; 6], vec![width, 0.0], vec![0.0; 6], vec![width, 0.0]].concat()
        );
        assert_eq!(
            rows.observation_columns["piper_left/arm/joint_position"][0],
            vec![1.0; 6]
        );
        assert_eq!(
            rows.observation_columns["piper_right/arm/joint_position"][0],
            vec![4.0; 6]
        );
        let dir = std::env::temp_dir().join(format!(
            "piper-dual-export-{}-{}",
            std::process::id(),
            unix_timestamp_us()
        ));
        let mut export = config;
        export.lerobot = None;
        export.staging_dir = dir.to_string_lossy().into_owned();
        let staged = stage_episode(&export, &episode).unwrap();
        assert!(staged
            .staging_dir
            .join("raw/chunk-000/episode_000000/piper_left__arm__end_pose.parquet")
            .is_file());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn dispatch_stages_all_ready_episodes_without_slot_cap() {
        // The assembler no longer bounds staging-directory occupancy: every ready
        // episode is handed to the stage worker regardless of how many are already
        // staged-but-not-yet-stored. Storage owns the staged-file lifecycle.
        let mut manager = manager_with_slots(1);
        push_ready_episode(&mut manager, 0);
        push_ready_episode(&mut manager, 1);
        push_ready_episode(&mut manager, 2);

        let (worker_tx, worker_rx) = mpsc::channel::<WorkerCommand>();
        let outcome = manager
            .dispatch_ready_episodes(&worker_tx)
            .expect("dispatch should succeed");

        let staged: Vec<_> = worker_rx.try_iter().collect();
        assert_eq!(staged.len(), 3, "all ready episodes should be staged");
        assert!(staged
            .iter()
            .all(|cmd| matches!(cmd, WorkerCommand::Stage(_))));
        assert!(
            outcome.dropped.is_empty(),
            "no episode should be dropped for slot reasons"
        );
        assert!(manager.episodes.is_empty());
    }
}
