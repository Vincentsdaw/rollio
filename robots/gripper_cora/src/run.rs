//! Runtime: for each enabled gripper channel, ask the cora bridge to relay its
//! ROS topic, then run a worker thread that subscribes to `cora/relay/<topic>`,
//! decodes each raw-CDR `JointState` frame locally (no DDS participant), picks
//! the configured joint and republishes `JointVector15 { len: 1, values[0] }`
//! per requested `publish_states` kind (position / velocity / effort).
//!
//! Each worker owns its own iceoryx2 node; the main thread holds the bridge RPC
//! client and issues relay_subscribe/unsubscribe.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_mode_info_service_name, channel_state_service_name, DeviceClockOffset,
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS,
    STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{BinaryDeviceConfig, DeviceChannelConfigV2, DeviceType, RobotStateKind};
use rollio_types::messages::{ControlEvent, DeviceChannelMode, JointVector15};

use crate::config::GripperChannelExtra;
use crate::decode::{decode_joint_state, JointStateSample};
use crate::driver_name;

/// Relay subscribe round-trip deadline (> the bridge's 3s discovery wait).
const RELAY_SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(6);

pub struct RunArgs {
    pub config: Option<PathBuf>,
    pub config_inline: Option<String>,
    pub dry_run: bool,
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device(&args)?;
    if args.dry_run {
        return Ok(());
    }
    run_device(device)
}

fn load_device(args: &RunArgs) -> Result<BinaryDeviceConfig, Box<dyn Error>> {
    let device = if let Some(path) = &args.config {
        BinaryDeviceConfig::from_file(path)?
    } else if let Some(inline) = &args.config_inline {
        inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    if device.driver != driver_name() {
        return Err(format!(
            "device \"{}\" uses driver \"{}\", expected {}",
            device.name,
            device.driver,
            driver_name()
        )
        .into());
    }
    Ok(device)
}

fn run_device(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("gripper-cora: cannot reach cora bridge: {e}"))?;

    let mut handles = Vec::new();
    let mut subscribed_topics = Vec::new();

    for channel in device.channels.iter().filter(|c| c.enabled).cloned() {
        validate_channel(&device, &channel)?;
        let channel_extra = GripperChannelExtra::parse(&device, &channel)?;
        let publish_kinds: Vec<RobotStateKind> = channel
            .publish_states
            .iter()
            .copied()
            .filter(|k| {
                matches!(
                    k,
                    RobotStateKind::JointPosition
                        | RobotStateKind::JointVelocity
                        | RobotStateKind::JointEffort
                )
            })
            .collect();

        let (bus_root, rollio_channel_type) = channel_bus_binding(&device, &channel);

        client
            .relay_subscribe(&channel_extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
            .map_err(|e| {
                format!(
                    "gripper-cora: relay_subscribe(\"{}\") failed: {e}",
                    channel_extra.cora_topic
                )
            })?;
        subscribed_topics.push(channel_extra.cora_topic.clone());
        tracing::info!(
            "gripper-cora: relaying channel \"{}\" <- cora topic \"{}\" joint_name=\"{}\" publish_kinds={:?}, iceoryx2 channel \"{}\"",
            channel.channel_type,
            channel_extra.cora_topic,
            channel_extra.joint_name,
            publish_kinds,
            rollio_channel_type,
        );

        let cora_topic = channel_extra.cora_topic.clone();
        let joint_name = channel_extra.joint_name.clone();
        let stop_flag = Arc::clone(&stop);
        let thread = std::thread::Builder::new()
            .name(format!("gripper-cora-{rollio_channel_type}"))
            .spawn(move || {
                run_channel(
                    bus_root,
                    rollio_channel_type,
                    cora_topic,
                    joint_name,
                    publish_kinds,
                    stop_flag,
                )
            })?;
        handles.push(thread);
    }

    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }
    tracing::info!("gripper-cora: stop signal received; tearing down");

    for h in handles {
        let _ = h.join();
    }
    for topic in &subscribed_topics {
        if let Err(e) = client.relay_unsubscribe(topic, DEFAULT_RPC_TIMEOUT) {
            tracing::warn!(topic, error = %e, "gripper-cora: relay_unsubscribe failed");
        }
    }
    Ok(())
}

fn channel_bus_binding(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
) -> (String, String) {
    let bus_root = channel
        .extra
        .get("rollio_bus_root")
        .and_then(toml::Value::as_str)
        .unwrap_or(&device.bus_root)
        .to_owned();
    let channel_type = channel
        .extra
        .get("rollio_channel_type")
        .and_then(toml::Value::as_str)
        .unwrap_or(&channel.channel_type)
        .to_owned();
    (bus_root, channel_type)
}

fn validate_channel(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
) -> Result<(), Box<dyn Error>> {
    if channel.kind != DeviceType::Robot {
        return Err(format!(
            "device \"{}\" channel \"{}\": gripper-cora requires kind=robot (got {:?})",
            device.name, channel.channel_type, channel.kind
        )
        .into());
    }
    let dof = channel.dof.ok_or_else(|| {
        format!(
            "device \"{}\" channel \"{}\": dof is required (must be 1)",
            device.name, channel.channel_type
        )
    })?;
    if dof != 1 {
        return Err(format!(
            "device \"{}\" channel \"{}\": gripper-cora only supports dof=1 (got dof={})",
            device.name, channel.channel_type, dof
        )
        .into());
    }
    let kinds: Vec<RobotStateKind> = channel.publish_states.clone();
    if kinds.is_empty() {
        return Err(format!(
            "device \"{}\" channel \"{}\": publish_states must contain at least one of \
             joint_position / joint_velocity / joint_effort",
            device.name, channel.channel_type
        )
        .into());
    }
    for k in &kinds {
        if !matches!(
            k,
            RobotStateKind::JointPosition
                | RobotStateKind::JointVelocity
                | RobotStateKind::JointEffort
        ) {
            return Err(format!(
                "device \"{}\" channel \"{}\": gripper-cora does not publish state kind \"{:?}\" \
                 (allowed: joint_position, joint_velocity, joint_effort)",
                device.name, channel.channel_type, k
            )
            .into());
        }
    }
    Ok(())
}

/// Find (and cache) the position of `joint_name` in `sample.names`. Returns
/// `None` (with a one-shot warning) if the joint is not present.
fn resolve_index(
    sample: &JointStateSample,
    joint_name: &str,
    cached: &mut Option<usize>,
    warn: &mut bool,
    channel_type: &str,
) -> Option<usize> {
    if let Some(idx) = *cached {
        if sample.names.get(idx).map(String::as_str) == Some(joint_name) {
            return Some(idx);
        }
        *cached = None;
    }
    let found = sample.names.iter().position(|s| s == joint_name);
    if let Some(idx) = found {
        *cached = Some(idx);
        Some(idx)
    } else {
        if !*warn {
            *warn = true;
            tracing::warn!(
                "gripper-cora[{channel_type}]: joint_name \"{joint_name}\" not found in names={:?}; \
                 dropping message",
                sample.names
            );
        }
        None
    }
}

struct GripperPublish {
    ts_us: u64,
    position: Option<f64>,
    velocity: Option<f64>,
    effort: Option<f64>,
}

struct GripperConverter {
    joint_name: String,
    channel_type: String,
    cached_index: Option<usize>,
    warn_missing_joint: bool,
    warn_no_position: bool,
    warn_no_velocity: bool,
    warn_no_effort: bool,
}

impl GripperConverter {
    fn new(joint_name: String, channel_type: String) -> Self {
        Self {
            joint_name,
            channel_type,
            cached_index: None,
            warn_missing_joint: false,
            warn_no_position: false,
            warn_no_velocity: false,
            warn_no_effort: false,
        }
    }

    fn convert(
        &mut self,
        sample: &JointStateSample,
        publish_kinds: &[RobotStateKind],
    ) -> Option<GripperPublish> {
        let idx = resolve_index(
            sample,
            &self.joint_name,
            &mut self.cached_index,
            &mut self.warn_missing_joint,
            &self.channel_type,
        )?;

        let mut item = GripperPublish {
            ts_us: sample.ts_us,
            position: None,
            velocity: None,
            effort: None,
        };
        for kind in publish_kinds {
            match kind {
                RobotStateKind::JointPosition => {
                    if let Some(v) = sample.positions.get(idx).copied() {
                        item.position = Some(v);
                    } else if !self.warn_no_position {
                        self.warn_no_position = true;
                        tracing::warn!(
                            "gripper-cora[{}]: positions[{}] missing; skipping joint_position",
                            self.channel_type,
                            idx
                        );
                    }
                }
                RobotStateKind::JointVelocity => {
                    if let Some(v) = sample.velocities.get(idx).copied() {
                        item.velocity = Some(v);
                    } else if !self.warn_no_velocity {
                        self.warn_no_velocity = true;
                        tracing::warn!(
                            "gripper-cora[{}]: velocities[{}] missing; skipping joint_velocity",
                            self.channel_type,
                            idx
                        );
                    }
                }
                RobotStateKind::JointEffort => {
                    if let Some(v) = sample.efforts.get(idx).copied() {
                        item.effort = Some(v);
                    } else if !self.warn_no_effort {
                        self.warn_no_effort = true;
                        tracing::warn!(
                            "gripper-cora[{}]: efforts[{}] missing; skipping joint_effort",
                            self.channel_type,
                            idx
                        );
                    }
                }
                _ => {}
            }
        }
        Some(item)
    }
}

type JointVectorPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ChannelModePublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;

/// Per-channel worker: relay subscriber → decode → pick joint → state
/// publishers, on its own iceoryx2 node, until the stop flag flips or a
/// `Shutdown` control event lands.
fn run_channel(
    bus_root: String,
    rollio_channel_type: String,
    cora_topic: String,
    joint_name: String,
    publish_kinds: Vec<RobotStateKind>,
    stop: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("gripper-cora: NodeBuilder failed: {e}").into()
        })?;

    let relay =
        RelaySubscriber::open(&node, &cora_topic).map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("gripper-cora: relay subscriber open failed: {e}").into()
        })?;

    let mut position_pub: Option<JointVectorPublisher> = None;
    let mut velocity_pub: Option<JointVectorPublisher> = None;
    let mut effort_pub: Option<JointVectorPublisher> = None;
    for kind in &publish_kinds {
        let pub_ = open_state_publisher(&node, &bus_root, &rollio_channel_type, *kind)?;
        match kind {
            RobotStateKind::JointPosition => position_pub = Some(pub_),
            RobotStateKind::JointVelocity => velocity_pub = Some(pub_),
            RobotStateKind::JointEffort => effort_pub = Some(pub_),
            _ => {}
        }
    }
    let shutdown = open_shutdown_subscriber(&node)?;
    let mode_info = open_mode_info_publisher(&node, &bus_root, &rollio_channel_type)?;
    let _ = mode_info.send_copy(DeviceChannelMode::Enabled);
    let mut converter = GripperConverter::new(joint_name, rollio_channel_type);
    let mut decode_failures: u64 = 0;

    // The Cora producer stamps joint samples against its own clock — NOT this
    // host's CLOCK_MONOTONIC — so anchor against the device's own timestamps
    // (offset fixed at the first sample) to align the stream to host receipt.
    let mut clock_offset = DeviceClockOffset::new();

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown)? {
            stop.store(true, Ordering::Relaxed);
            let _ = mode_info.send_copy(DeviceChannelMode::Disabled);
            return Ok(());
        }

        let mut send_err: Option<Box<dyn Error + Send + Sync>> = None;
        let count = relay
            .poll(|frame| {
                if send_err.is_some() {
                    return;
                }
                let mut sample = match decode_joint_state(frame.bytes) {
                    Ok(s) => s,
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %cora_topic,
                                failures = decode_failures,
                                error = %e,
                                "gripper-cora: CDR decode failed (frame skipped)"
                            );
                        }
                        return;
                    }
                };
                if sample.ts_us == 0 {
                    sample.ts_us = frame.ts_us;
                }
                let Some(item) = converter.convert(&sample, &publish_kinds) else {
                    return;
                };
                if !clock_offset.observe(item.ts_us) {
                    // Host wall clock not yet NTP-synced; dropping pre-recording
                    // samples avoids freezing a decades-wrong offset.
                    return;
                }
                let ts_us = clock_offset.to_unix_us(item.ts_us);
                if let Err(e) = send_states(
                    ts_us,
                    &item,
                    position_pub.as_ref(),
                    velocity_pub.as_ref(),
                    effort_pub.as_ref(),
                ) {
                    send_err = Some(e);
                }
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: relay poll failed: {e}").into()
            })?;

        if let Some(e) = send_err {
            return Err(e);
        }
        if count == 0 {
            // Idle backoff only (data path stays tight). 5ms (~200Hz) keeps
            // sub-frame latency above the ~100Hz source at half the 2ms wake CPU.
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

fn send_states(
    ts_us: u64,
    item: &GripperPublish,
    position_pub: Option<&JointVectorPublisher>,
    velocity_pub: Option<&JointVectorPublisher>,
    effort_pub: Option<&JointVectorPublisher>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    if let (Some(v), Some(pub_)) = (item.position, position_pub) {
        pub_.send_copy(JointVector15::from_slice(ts_us, &[v]))
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: send joint_position failed: {e}").into()
            })?;
    }
    if let (Some(v), Some(pub_)) = (item.velocity, velocity_pub) {
        pub_.send_copy(JointVector15::from_slice(ts_us, &[v]))
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: send joint_velocity failed: {e}").into()
            })?;
    }
    if let (Some(v), Some(pub_)) = (item.effort, effort_pub) {
        pub_.send_copy(JointVector15::from_slice(ts_us, &[v]))
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: send joint_effort failed: {e}").into()
            })?;
    }
    Ok(())
}

fn open_state_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
    kind: RobotStateKind,
) -> Result<JointVectorPublisher, Box<dyn Error + Send + Sync>> {
    let topic = channel_state_service_name(bus_root, channel_type, kind.topic_suffix());
    let service_name: ServiceName =
        topic
            .as_str()
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad state service name \"{topic}\": {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("gripper-cora: open_or_create state service \"{topic}\": {e}").into()
        })?;
    let publisher =
        service
            .publisher_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: publisher_builder for \"{topic}\" failed: {e}").into()
            })?;
    Ok(publisher)
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error + Send + Sync>> {
    let service_name: ServiceName =
        CONTROL_EVENTS_SERVICE
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad CONTROL_EVENTS_SERVICE name: {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("gripper-cora: open_or_create control/events: {e}").into()
        })?;
    let subscriber =
        service
            .subscriber_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: subscriber_builder failed: {e}").into()
            })?;
    Ok(subscriber)
}

fn open_mode_info_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<ChannelModePublisher, Box<dyn Error + Send + Sync>> {
    let topic = channel_mode_info_service_name(bus_root, channel_type);
    let service_name: ServiceName =
        topic
            .as_str()
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad mode service \"{topic}\": {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("gripper-cora: open_or_create mode/info: {e}").into()
        })?;
    let publisher =
        service
            .publisher_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("gripper-cora: mode publisher_builder failed: {e}").into()
            })?;
    Ok(publisher)
}

fn drain_shutdown_events(
    subscriber: &ShutdownSubscriber,
) -> Result<bool, Box<dyn Error + Send + Sync>> {
    loop {
        match subscriber.receive() {
            Ok(Some(sample)) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            Ok(None) => return Ok(false),
            Err(e) => {
                return Err(format!("gripper-cora: shutdown receive failed: {e}").into());
            }
        }
    }
}
