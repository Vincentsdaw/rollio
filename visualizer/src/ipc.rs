//! iceoryx2 subscriber bookkeeping for the visualizer.
//!
//! Three modes of operation depending on the project's
//! `[encoder.preview] output_mode`:
//!
//! * **Jpeg**  — subscribe per camera to `…/preview-jpeg`. Forwards
//!   the JPEG bytes verbatim as binary message kind `0x01`.
//! * **Encoded** — subscribe per camera to `…/preview-packets`.
//!   Keyframe-gated self-contained packets are forwarded as binary
//!   message kind `0x03`; there is no separate config topic.
//!
//! In both modes, a per-camera publisher on `…/preview-control` is
//! opened so the WS handler can forward `set_preview_size` requests
//! upstream to the preview encoder.

use iceoryx2::prelude::*;
use rollio_bus::{
    preview_control_service_name, preview_jpeg_service_name, preview_packet_service_name,
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, PREVIEW_PACKET_BUFFER, SAMPLE_BUFFER, SAMPLE_MAX_NODES,
    SAMPLE_MAX_PUBLISHERS, SAMPLE_MAX_SUBSCRIBERS, STATE_BUFFER, STATE_MAX_NODES,
    STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    PreviewOutputMode, RobotStateKind, SensorStateKind, VisualizerCameraSourceConfig,
    VisualizerRobotSourceConfig, VisualizerSensorSourceConfig,
};
use rollio_types::messages::{
    CameraFrameHeader, ControlEvent, EncodedPacketHeader, JointVector15, ParallelVector2, Pose7,
    PreviewControl, SensorFrameHeader, XrControllerInput,
};
use std::cell::Cell;
use std::time::{Duration, Instant};

/// UI broadcast cadence — visualizer drops samples above this rate per
/// (channel, sensor_kind) so the WS/React pipeline isn't flooded.
const SENSOR_IMU_MIN_PERIOD: Duration = Duration::from_millis(33); // ~30 Hz
const SENSOR_TACTILE_MIN_PERIOD: Duration = Duration::from_millis(33); // ~30 Hz

pub enum IpcMessage {
    JpegFrame {
        name: String,
        header: CameraFrameHeader,
        payload: Vec<u8>,
    },
    EncodedPacket {
        name: String,
        header: EncodedPacketHeader,
        payload: Vec<u8>,
    },
    RobotStateMsg {
        name: String,
        state_kind: RobotStateKind,
        timestamp_us: u64,
        values: Vec<f64>,
        value_min: Vec<f64>,
        value_max: Vec<f64>,
    },
    SensorImuMsg {
        name: String,
        timestamp_us: u64,
        sample_index: u64,
        values: [f32; 6],
    },
    SensorTactileMsg {
        name: String,
        timestamp_us: u64,
        sample_index: u64,
        rows: u32,
        cols: u32,
        /// Raw point payload, row-major, `rows * cols * 6` entries.
        /// Each point is `[x, y, z, fx, fy, fz]`; the UI collapses
        /// `(fx, fy, fz)` into a heatmap magnitude at render time so
        /// the wire format stays close to the PointCloud2 source.
        points: Vec<f32>,
    },
}

pub struct IpcPoller {
    node: Node<ipc::Service>,
    cameras: Vec<CameraSubscribers>,
    robot_subs: Vec<RobotSubscriber>,
    sensor_subs: Vec<SensorSubscriber>,
    control_subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>,
    /// Per-camera `PreviewControl` publishers used by the WS handler
    /// to forward `set_preview_size` requests to the preview encoder.
    pub preview_control: Vec<PreviewControlPublisher>,
}

pub struct PreviewControlPublisher {
    pub channel_id: String,
    pub resizable: bool,
    pub publisher: iceoryx2::port::publisher::Publisher<ipc::Service, PreviewControl, ()>,
}

struct CameraSubscribers {
    name: String,
    kind: CameraKind,
}

enum CameraKind {
    Jpeg(iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], CameraFrameHeader>),
    Encoded {
        packets: iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], EncodedPacketHeader>,
    },
}

struct RobotSubscriber {
    name: String,
    state_kind: RobotStateKind,
    value_min: Vec<f64>,
    value_max: Vec<f64>,
    subscriber: RobotStateSubscriber,
}

enum RobotStateSubscriber {
    JointVector15(iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>),
    ParallelVector2(iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelVector2, ()>),
    Pose7(iceoryx2::port::subscriber::Subscriber<ipc::Service, Pose7, ()>),
    ControllerInput(iceoryx2::port::subscriber::Subscriber<ipc::Service, XrControllerInput, ()>),
}

struct SensorSubscriber {
    name: String,
    sensor_kind: SensorStateKind,
    /// Minimum wall-clock gap between two broadcasts for this subscriber.
    /// Throttling lives on the IPC side (not the WS side) because the
    /// raw publish rate can be hundreds of Hz; the UI never needs that
    /// much.
    min_period: Duration,
    /// Pre-advertised tactile grid (`Some((rows, cols))` for tactile
    /// channels in Phase 1, `None` for IMU). Mirrored verbatim into
    /// each broadcast and `observe_sensor` call so `stream_info`
    /// stays consistent with what the UI actually receives.
    tactile_grid: Option<(u32, u32)>,
    /// Pre-advertised tactile point count from the project config.
    /// Used to validate inbound `SensorFrameHeader.shape` so the
    /// visualizer drops mis-shaped payloads instead of broadcasting
    /// them to the UI.
    tactile_point_count: Option<u32>,
    last_sent: Cell<Option<Instant>>,
    subscriber: iceoryx2::port::subscriber::Subscriber<ipc::Service, [u8], SensorFrameHeader>,
}

fn ctx<E: std::fmt::Display>(
    topic: &str,
    op: &str,
) -> impl FnOnce(E) -> Box<dyn std::error::Error> {
    let label = format!("iceoryx2 {op} '{topic}' failed");
    move |e| format!("{label}: {e}").into()
}

impl IpcPoller {
    pub fn new(
        camera_sources: &[VisualizerCameraSourceConfig],
        robot_sources: &[VisualizerRobotSourceConfig],
        sensor_sources: &[VisualizerSensorSourceConfig],
        output_mode: PreviewOutputMode,
    ) -> Result<Self, Box<dyn std::error::Error>> {
        let node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()?;

        let mut cameras = Vec::with_capacity(camera_sources.len());
        let mut preview_control = Vec::with_capacity(camera_sources.len());
        for source in camera_sources {
            let kind = match output_mode {
                PreviewOutputMode::Jpeg => {
                    let topic = preview_jpeg_service_name(&source.bus_root, &source.channel_type);
                    let service_name: ServiceName = topic.as_str().try_into()?;
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<[u8]>()
                        .user_header::<CameraFrameHeader>()
                        .subscriber_max_buffer_size(PREVIEW_PACKET_BUFFER)
                        .max_publishers(16)
                        .max_subscribers(16)
                        .max_nodes(16)
                        .open_or_create()
                        .map_err(ctx(&topic, "open_or_create"))?;
                    CameraKind::Jpeg(
                        service
                            .subscriber_builder()
                            .create()
                            .map_err(ctx(&topic, "subscriber create"))?,
                    )
                }
                PreviewOutputMode::Encoded => {
                    let pkt_topic =
                        preview_packet_service_name(&source.bus_root, &source.channel_type);
                    let pkt_service: ServiceName = pkt_topic.as_str().try_into()?;
                    let pkt = node
                        .service_builder(&pkt_service)
                        .publish_subscribe::<[u8]>()
                        .user_header::<EncodedPacketHeader>()
                        .subscriber_max_buffer_size(PREVIEW_PACKET_BUFFER)
                        .max_publishers(16)
                        .max_subscribers(16)
                        .max_nodes(16)
                        .open_or_create()
                        .map_err(ctx(&pkt_topic, "open_or_create"))?;
                    CameraKind::Encoded {
                        packets: pkt
                            .subscriber_builder()
                            .create()
                            .map_err(ctx(&pkt_topic, "subscriber create"))?,
                    }
                }
            };
            cameras.push(CameraSubscribers {
                name: source.channel_id.clone(),
                kind,
            });

            let control_topic =
                preview_control_service_name(&source.bus_root, &source.channel_type);
            let control_service: ServiceName = control_topic.as_str().try_into()?;
            let control_svc = node
                .service_builder(&control_service)
                .publish_subscribe::<PreviewControl>()
                .open_or_create()
                .map_err(ctx(&control_topic, "open_or_create"))?;
            preview_control.push(PreviewControlPublisher {
                channel_id: source.channel_id.clone(),
                resizable: source.preview_resize_policy.is_resizable(),
                publisher: control_svc
                    .publisher_builder()
                    .create()
                    .map_err(ctx(&control_topic, "publisher create"))?,
            });
        }

        let mut robot_subs = Vec::with_capacity(robot_sources.len());
        for source in robot_sources {
            let topic = source.state_topic.as_str();
            let service_name: ServiceName = topic.try_into()?;
            let subscriber = if source.state_kind.uses_pose_payload() {
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<Pose7>()
                    .subscriber_max_buffer_size(STATE_BUFFER)
                    .history_size(STATE_BUFFER)
                    .max_publishers(STATE_MAX_PUBLISHERS)
                    .max_subscribers(STATE_MAX_SUBSCRIBERS)
                    .max_nodes(STATE_MAX_NODES)
                    .open_or_create()
                    .map_err(ctx(topic, "open_or_create"))?;
                RobotStateSubscriber::Pose7(
                    service
                        .subscriber_builder()
                        .create()
                        .map_err(ctx(topic, "subscriber create"))?,
                )
            } else if source.state_kind.uses_controller_input_payload() {
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<XrControllerInput>()
                    .subscriber_max_buffer_size(STATE_BUFFER)
                    .history_size(STATE_BUFFER)
                    .max_publishers(STATE_MAX_PUBLISHERS)
                    .max_subscribers(STATE_MAX_SUBSCRIBERS)
                    .max_nodes(STATE_MAX_NODES)
                    .open_or_create()
                    .map_err(ctx(topic, "open_or_create"))?;
                RobotStateSubscriber::ControllerInput(
                    service
                        .subscriber_builder()
                        .create()
                        .map_err(ctx(topic, "subscriber create"))?,
                )
            } else if matches!(
                source.state_kind,
                RobotStateKind::ParallelPosition
                    | RobotStateKind::ParallelVelocity
                    | RobotStateKind::ParallelEffort
            ) {
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<ParallelVector2>()
                    .subscriber_max_buffer_size(STATE_BUFFER)
                    .history_size(STATE_BUFFER)
                    .max_publishers(STATE_MAX_PUBLISHERS)
                    .max_subscribers(STATE_MAX_SUBSCRIBERS)
                    .max_nodes(STATE_MAX_NODES)
                    .open_or_create()
                    .map_err(ctx(topic, "open_or_create"))?;
                RobotStateSubscriber::ParallelVector2(
                    service
                        .subscriber_builder()
                        .create()
                        .map_err(ctx(topic, "subscriber create"))?,
                )
            } else {
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<JointVector15>()
                    .subscriber_max_buffer_size(STATE_BUFFER)
                    .history_size(STATE_BUFFER)
                    .max_publishers(STATE_MAX_PUBLISHERS)
                    .max_subscribers(STATE_MAX_SUBSCRIBERS)
                    .max_nodes(STATE_MAX_NODES)
                    .open_or_create()
                    .map_err(ctx(topic, "open_or_create"))?;
                RobotStateSubscriber::JointVector15(
                    service
                        .subscriber_builder()
                        .create()
                        .map_err(ctx(topic, "subscriber create"))?,
                )
            };
            robot_subs.push(RobotSubscriber {
                name: source.channel_id.clone(),
                state_kind: source.state_kind,
                value_min: source.value_min.clone(),
                value_max: source.value_max.clone(),
                subscriber,
            });
        }

        let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
        let control_service = node
            .service_builder(&control_service_name)
            .publish_subscribe::<ControlEvent>()
            .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
            .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
            .max_nodes(CONTROL_EVENTS_MAX_NODES)
            .open_or_create()
            .map_err(ctx(CONTROL_EVENTS_SERVICE, "open_or_create"))?;
        let control_subscriber = control_service
            .subscriber_builder()
            .create()
            .map_err(ctx(CONTROL_EVENTS_SERVICE, "subscriber create"))?;

        let mut sensor_subs = Vec::with_capacity(sensor_sources.len());
        for source in sensor_sources {
            let topic = source.sample_topic.as_str();
            let service_name: ServiceName = topic.try_into()?;
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<[u8]>()
                .user_header::<SensorFrameHeader>()
                .subscriber_max_buffer_size(SAMPLE_BUFFER)
                .history_size(SAMPLE_BUFFER)
                .max_publishers(SAMPLE_MAX_PUBLISHERS)
                .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
                .max_nodes(SAMPLE_MAX_NODES)
                .open_or_create()
                .map_err(ctx(topic, "open_or_create"))?;
            let min_period = match source.sensor_kind {
                SensorStateKind::ImuAccelGyro => SENSOR_IMU_MIN_PERIOD,
                SensorStateKind::TactilePointCloud2 => SENSOR_TACTILE_MIN_PERIOD,
            };
            let tactile_grid = source.tactile_grid.map(|grid| (grid[0], grid[1]));
            sensor_subs.push(SensorSubscriber {
                name: source.channel_id.clone(),
                sensor_kind: source.sensor_kind,
                min_period,
                tactile_grid,
                tactile_point_count: source.tactile_point_count,
                last_sent: Cell::new(None),
                subscriber: service
                    .subscriber_builder()
                    .create()
                    .map_err(ctx(topic, "subscriber create"))?,
            });
        }

        Ok(Self {
            node,
            cameras,
            robot_subs,
            sensor_subs,
            control_subscriber,
            preview_control,
        })
    }

    /// Move the per-camera `PreviewControl` publishers out of the
    /// poller so the WS layer can own them. Called once at startup.
    pub fn take_preview_publishers(&mut self) -> Vec<PreviewControlPublisher> {
        std::mem::take(&mut self.preview_control)
    }

    pub fn poll(&self) -> Vec<IpcMessage> {
        let mut messages = Vec::new();
        for cam in &self.cameras {
            match &cam.kind {
                CameraKind::Jpeg(sub) => {
                    let mut latest: Option<IpcMessage> = None;
                    while let Ok(Some(sample)) = sub.receive() {
                        latest = Some(IpcMessage::JpegFrame {
                            name: cam.name.clone(),
                            header: *sample.user_header(),
                            payload: sample.payload().to_vec(),
                        });
                    }
                    if let Some(msg) = latest {
                        messages.push(msg);
                    }
                }
                CameraKind::Encoded { packets } => {
                    while let Ok(Some(sample)) = packets.receive() {
                        messages.push(IpcMessage::EncodedPacket {
                            name: cam.name.clone(),
                            header: *sample.user_header(),
                            payload: sample.payload().to_vec(),
                        });
                    }
                }
            }
        }

        for robot in &self.robot_subs {
            let mut latest: Option<IpcMessage> = None;
            match &robot.subscriber {
                RobotStateSubscriber::JointVector15(subscriber) => {
                    while let Ok(Some(sample)) = subscriber.receive() {
                        let payload = *sample.payload();
                        latest = Some(IpcMessage::RobotStateMsg {
                            name: robot.name.clone(),
                            state_kind: robot.state_kind,
                            timestamp_us: payload.timestamp_us,
                            values: payload.values[..payload.len as usize].to_vec(),
                            value_min: robot.value_min.clone(),
                            value_max: robot.value_max.clone(),
                        });
                    }
                }
                RobotStateSubscriber::ParallelVector2(subscriber) => {
                    while let Ok(Some(sample)) = subscriber.receive() {
                        let payload = *sample.payload();
                        latest = Some(IpcMessage::RobotStateMsg {
                            name: robot.name.clone(),
                            state_kind: robot.state_kind,
                            timestamp_us: payload.timestamp_us,
                            values: payload.values[..payload.len as usize].to_vec(),
                            value_min: robot.value_min.clone(),
                            value_max: robot.value_max.clone(),
                        });
                    }
                }
                RobotStateSubscriber::Pose7(subscriber) => {
                    while let Ok(Some(sample)) = subscriber.receive() {
                        let payload = *sample.payload();
                        latest = Some(IpcMessage::RobotStateMsg {
                            name: robot.name.clone(),
                            state_kind: robot.state_kind,
                            timestamp_us: payload.timestamp_us,
                            values: payload.values.to_vec(),
                            value_min: robot.value_min.clone(),
                            value_max: robot.value_max.clone(),
                        });
                    }
                }
                RobotStateSubscriber::ControllerInput(subscriber) => {
                    while let Ok(Some(sample)) = subscriber.receive() {
                        let payload = *sample.payload();
                        latest = Some(IpcMessage::RobotStateMsg {
                            name: robot.name.clone(),
                            state_kind: robot.state_kind,
                            timestamp_us: payload.timestamp_us,
                            values: payload.observation_values().to_vec(),
                            value_min: robot.value_min.clone(),
                            value_max: robot.value_max.clone(),
                        });
                    }
                }
            }
            if let Some(msg) = latest {
                messages.push(msg);
            }
        }

        for sensor in &self.sensor_subs {
            // Drain queued samples and keep only the most recent one
            // we are willing to broadcast — the per-channel throttle
            // bounds UI traffic regardless of publisher rate.
            let mut latest: Option<IpcMessage> = None;
            while let Ok(Some(sample)) = sensor.subscriber.receive() {
                let header = *sample.user_header();
                let payload = sample.payload();
                match decode_sensor_payload(sensor, &header, payload) {
                    Some(msg) => latest = Some(msg),
                    None => {
                        // Mis-shaped payloads are dropped silently —
                        // logging here would spam at the publisher rate.
                        continue;
                    }
                }
            }
            if let Some(msg) = latest {
                let now = Instant::now();
                let allow = sensor
                    .last_sent
                    .get()
                    .map(|last| now.duration_since(last) >= sensor.min_period)
                    .unwrap_or(true);
                if allow {
                    sensor.last_sent.set(Some(now));
                    messages.push(msg);
                }
            }
        }

        messages
    }

    pub fn poll_shutdown(&self) -> bool {
        let mut shutdown = false;
        while let Ok(Some(sample)) = self.control_subscriber.receive() {
            if matches!(*sample.payload(), ControlEvent::Shutdown) {
                shutdown = true;
            }
        }
        shutdown
    }

    pub fn node(&self) -> &Node<ipc::Service> {
        &self.node
    }
}

fn read_f32_le(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

/// Decode an inbound sensor sample into the visualizer-internal
/// message envelope. Returns `None` when the header/payload contradict
/// the channel's configured shape — those samples are silently dropped
/// to avoid spamming logs at the publisher rate.
fn decode_sensor_payload(
    sensor: &SensorSubscriber,
    header: &SensorFrameHeader,
    payload: &[u8],
) -> Option<IpcMessage> {
    let element_count = header.element_count();
    let byte_size = header.payload_size();
    if payload.len() < byte_size {
        return None;
    }
    match sensor.sensor_kind {
        SensorStateKind::ImuAccelGyro => {
            if element_count != 6 {
                return None;
            }
            let mut values = [0f32; 6];
            for (i, slot) in values.iter_mut().enumerate() {
                *slot = read_f32_le(payload, i * 4);
            }
            Some(IpcMessage::SensorImuMsg {
                name: sensor.name.clone(),
                timestamp_us: header.timestamp_us,
                sample_index: header.sample_index,
                values,
            })
        }
        SensorStateKind::TactilePointCloud2 => {
            // The driver hardcodes the Phase 1 layout and the config may omit
            // tactile_point_count/grid; fall back to the fixed 25-point / 5×5
            // layout rather than dropping every sample (which blanks preview).
            let expected_n = sensor
                .tactile_point_count
                .unwrap_or(rollio_types::config::TACTILE_DEFAULT_POINT_COUNT)
                .max(1) as usize;
            if element_count != expected_n * 6 {
                return None;
            }
            let (rows, cols) = sensor.tactile_grid.unwrap_or_else(|| {
                let g = rollio_types::config::TACTILE_DEFAULT_GRID;
                (g[0], g[1])
            });
            if (rows as usize) * (cols as usize) != expected_n {
                return None;
            }
            let mut points = Vec::with_capacity(expected_n * 6);
            for i in 0..expected_n {
                let base = i * 6 * 4;
                for j in 0..6 {
                    points.push(read_f32_le(payload, base + j * 4));
                }
            }
            Some(IpcMessage::SensorTactileMsg {
                name: sensor.name.clone(),
                timestamp_us: header.timestamp_us,
                sample_index: header.sample_index,
                rows,
                cols,
                points,
            })
        }
    }
}
