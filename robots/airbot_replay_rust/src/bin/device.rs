use airbot_play_rust::model::KinematicsDynamicsBackend;
use airbot_play_rust::replay::{
    probe_replay_all, probe_replay_product_serials, ReplayCanDevice, ReplayDiscoveredInstance,
    ReplayLossWatchdog, ReplaySnapshot,
};
use clap::{Args, Parser, Subcommand};
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_mode_control_service_name, channel_mode_info_service_name, channel_state_service_name,
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS,
    STATE_MAX_SUBSCRIBERS,
};
use rollio_device_airbot_replay::{
    arm_positions_from_snapshot, build_query_device, build_runtime_config,
    e2_position_from_snapshot, is_active_replay_mode, load_replay_fk_model, replay_fk_pose,
    select_interface_for_sn, RuntimeConfig, DRIVER_NAME,
};
use rollio_types::config::{
    BinaryDeviceConfig, DeviceQueryDevice, DeviceQueryResponse, RobotMode, RobotStateKind,
};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, JointVector15, ParallelVector2, Pose7,
};
use serde_json::json;
use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const DEFAULT_PROBE_TIMEOUT_MS: u64 = 250;
const LOSS_TIMEOUT: Duration = Duration::from_millis(500);
const WARNING_INTERVAL: Duration = Duration::from_secs(1);

type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ModeSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, DeviceChannelMode, ()>;
type ModePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;
type JointPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>;
type PosePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, Pose7, ()>;
type ParallelPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, ParallelVector2, ()>;

#[derive(Debug, Parser)]
#[command(name = "rollio-device-airbot-replay")]
#[command(about = "Read-only AIRBOT Replay encoder driver")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Clone, Subcommand)]
enum Command {
    Probe {
        #[arg(long, default_value_t = DEFAULT_PROBE_TIMEOUT_MS)]
        timeout_ms: u64,
        #[arg(long)]
        json: bool,
        #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
        config: Option<PathBuf>,
        #[arg(long, value_name = "TOML", conflicts_with = "config")]
        config_inline: Option<String>,
    },
    Validate {
        id: String,
        #[arg(long = "channel-type")]
        channel_types: Vec<String>,
        #[arg(long, default_value_t = DEFAULT_PROBE_TIMEOUT_MS)]
        timeout_ms: u64,
        #[arg(long)]
        json: bool,
        #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
        config: Option<PathBuf>,
        #[arg(long, value_name = "TOML", conflicts_with = "config")]
        config_inline: Option<String>,
    },
    Query {
        id: String,
        #[arg(long, default_value_t = DEFAULT_PROBE_TIMEOUT_MS)]
        timeout_ms: u64,
        #[arg(long)]
        json: bool,
        #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
        config: Option<PathBuf>,
        #[arg(long, value_name = "TOML", conflicts_with = "config")]
        config_inline: Option<String>,
    },
    Run(RunArgs),
}

#[derive(Debug, Clone, Args)]
struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
    #[arg(long)]
    dry_run: bool,
}

struct ModePort {
    subscriber: ModeSubscriber,
    publisher: ModePublisher,
    current: RobotMode,
}

struct ArmPublishers {
    joint_position: Option<JointPublisher>,
    end_effector_pose: Option<PosePublisher>,
}

struct E2Publishers {
    parallel_position: Option<ParallelPublisher>,
}

#[derive(Default)]
struct WarningRateLimiter {
    last_warning: Option<Instant>,
}

impl WarningRateLimiter {
    fn should_emit(&mut self, now: Instant) -> bool {
        if self
            .last_warning
            .is_some_and(|last| now.saturating_duration_since(last) < WARNING_INTERVAL)
        {
            return false;
        }
        self.last_warning = Some(now);
        true
    }
}

#[tokio::main]
async fn main() {
    if let Err(error) = run_cli(Cli::parse()).await {
        eprintln!("rollio-device-airbot-replay: {error}");
        std::process::exit(1);
    }
}

async fn run_cli(cli: Cli) -> Result<(), Box<dyn Error>> {
    match cli.command {
        Command::Probe {
            timeout_ms,
            json,
            config: _,
            config_inline: _,
        } => {
            let devices = probe_devices(Duration::from_millis(timeout_ms)).await?;
            if json {
                let ids = devices
                    .iter()
                    .map(|device| device.id.clone())
                    .collect::<Vec<_>>();
                println!("{}", serde_json::to_string_pretty(&ids)?);
            } else {
                for device in devices {
                    println!("AIRBOT Replay ({})", device.id);
                }
            }
        }
        Command::Validate {
            id,
            channel_types,
            timeout_ms,
            json,
            config: _,
            config_inline: _,
        } => {
            let valid_channels = channel_types
                .iter()
                .all(|channel| matches!(channel.as_str(), "arm" | "e2"));
            let instance = resolve_replay_instance(&id, Duration::from_millis(timeout_ms)).await?;
            let device = ReplayCanDevice::open(instance.interface.clone())?;
            let complete_cycle = device
                .poll_snapshot((1_u8..=7_u8).collect(), Duration::from_millis(timeout_ms))
                .await?
                .is_some();
            let valid = valid_channels && complete_cycle;
            let report = json!({
                "valid": valid,
                "id": instance.product_sn,
                "channel_types": channel_types,
                "complete_encoder_cycle": complete_cycle,
            });
            if json {
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else if valid {
                println!("{} is valid", id);
            } else {
                println!("{} is invalid", id);
            }
            if !valid {
                return Err("airbot-replay validate failed".into());
            }
        }
        Command::Query {
            id,
            timeout_ms,
            json,
            config: _,
            config_inline: _,
        } => {
            let instance = resolve_replay_instance(&id, Duration::from_millis(timeout_ms)).await?;
            let response = DeviceQueryResponse {
                driver: DRIVER_NAME.into(),
                devices: vec![build_query_device(&instance)],
            };
            if json {
                println!("{}", serde_json::to_string_pretty(&response)?);
            } else {
                println!("AIRBOT Replay ({})", instance.product_sn);
                println!("  - arm [robot]");
                println!("  - e2 [robot]");
            }
        }
        Command::Run(args) => {
            let config = load_runtime_config(&args)?;
            if !args.dry_run {
                run_device(config).await?;
            }
        }
    }
    Ok(())
}

async fn probe_devices(timeout: Duration) -> Result<Vec<DeviceQueryDevice>, Box<dyn Error>> {
    let result = probe_replay_all(timeout).await?;
    print_probe_warnings(&result.warnings);
    Ok(result.instances.iter().map(build_query_device).collect())
}

async fn resolve_replay_instance(
    id: &str,
    timeout: Duration,
) -> Result<ReplayDiscoveredInstance, Box<dyn Error>> {
    let result = probe_replay_all(timeout).await?;
    print_probe_warnings(&result.warnings);
    let matches = result
        .instances
        .into_iter()
        .filter(|instance| instance.product_sn.trim() == id.trim())
        .collect::<Vec<_>>();
    match matches.as_slice() {
        [] => Err(format!("unknown AIRBOT Replay device id: {id}").into()),
        [instance] => Ok(instance.clone()),
        _ => Err(format!("multiple AIRBOT Replay devices reported product SN {id}").into()),
    }
}

fn print_probe_warnings(warnings: &[airbot_play_rust::warnings::WarningEvent]) {
    for warning in warnings {
        eprintln!(
            "AIRBOT Replay probe warning on {}: {}",
            warning.interface.as_deref().unwrap_or("unknown interface"),
            warning.message
        );
    }
}

fn load_runtime_config(args: &RunArgs) -> Result<RuntimeConfig, Box<dyn Error>> {
    let device = if let Some(path) = &args.config {
        BinaryDeviceConfig::from_file(path)?
    } else if let Some(inline) = &args.config_inline {
        inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    build_runtime_config(device)
}

async fn run_device(mut config: RuntimeConfig) -> Result<(), Box<dyn Error>> {
    let serial_probe =
        probe_replay_product_serials(Duration::from_millis(DEFAULT_PROBE_TIMEOUT_MS)).await?;
    print_probe_warnings(&serial_probe.warnings);
    let matches = serial_probe
        .matches
        .into_iter()
        .map(|matched| (matched.interface, matched.product_sn))
        .collect::<Vec<_>>();
    let interface = select_interface_for_sn(&config.id, &matches)?;
    eprintln!("AIRBOT Replay SN {} resolved to {interface}", config.id);
    let device = ReplayCanDevice::open(interface)?;

    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let shutdown_subscriber = open_shutdown_subscriber(&node)?;
    let mut arm_mode = config
        .arm
        .as_ref()
        .map(|channel| open_mode_port(&node, &config.bus_root, &channel.channel_type, channel.mode))
        .transpose()?;
    let mut e2_mode = config
        .e2
        .as_ref()
        .map(|channel| open_mode_port(&node, &config.bus_root, &channel.channel_type, channel.mode))
        .transpose()?;
    let arm_publishers = config
        .arm
        .as_ref()
        .map(|channel| open_arm_publishers(&node, &config.bus_root, channel))
        .transpose()?;
    let e2_publishers = config
        .e2
        .as_ref()
        .map(|channel| open_e2_publishers(&node, &config.bus_root, channel))
        .transpose()?;
    let fk_model = config
        .arm
        .as_ref()
        .filter(|channel| {
            channel
                .publish_states
                .contains(&RobotStateKind::EndEffectorPose)
        })
        .map(|_| load_replay_fk_model())
        .transpose()?;

    publish_mode(&arm_mode)?;
    publish_mode(&e2_mode)?;

    let period = Duration::from_secs_f64(1.0 / config.control_frequency_hz);
    let poll_timeout = period.min(Duration::from_millis(20));
    let mut next_tick = tokio::time::Instant::now();
    let mut watchdog = ReplayLossWatchdog::new(LOSS_TIMEOUT);
    let mut warning_limiter = WarningRateLimiter::default();

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown_subscriber)? {
            break;
        }
        update_mode(&mut arm_mode)?;
        update_mode(&mut e2_mode)?;
        if let (Some(channel), Some(port)) = (config.arm.as_mut(), arm_mode.as_ref()) {
            channel.mode = port.current;
        }
        if let (Some(channel), Some(port)) = (config.e2.as_mut(), e2_mode.as_ref()) {
            channel.mode = port.current;
        }
        publish_mode(&arm_mode)?;
        publish_mode(&e2_mode)?;

        let encoder_ids = config.active_encoder_ids();
        let now = Instant::now();
        watchdog.set_active(!encoder_ids.is_empty(), now);
        if !encoder_ids.is_empty() {
            match device.poll_snapshot(encoder_ids, poll_timeout).await {
                Ok(Some(snapshot)) => {
                    watchdog.observe_complete(Instant::now());
                    publish_snapshot(
                        &config,
                        &snapshot,
                        arm_publishers.as_ref(),
                        e2_publishers.as_ref(),
                        fk_model.as_deref(),
                    )?;
                }
                Ok(None) => {
                    if warning_limiter.should_emit(Instant::now()) {
                        eprintln!(
                            "AIRBOT Replay warning: incomplete encoder poll cycle on {}",
                            device.interface()
                        );
                    }
                }
                Err(error) => {
                    if warning_limiter.should_emit(Instant::now()) {
                        eprintln!(
                            "AIRBOT Replay warning: transient CAN polling error on {}: {error}",
                            device.interface()
                        );
                    }
                }
            }
            if watchdog.expired(Instant::now()) {
                return Err(format!(
                    "AIRBOT Replay lost complete active snapshots for {} ms",
                    LOSS_TIMEOUT.as_millis()
                )
                .into());
            }
        }

        next_tick += period;
        let now = tokio::time::Instant::now();
        if next_tick > now {
            tokio::time::sleep_until(next_tick).await;
        } else {
            next_tick = now;
        }
    }

    Ok(())
}

fn publish_snapshot(
    config: &RuntimeConfig,
    snapshot: &ReplaySnapshot,
    arm_publishers: Option<&ArmPublishers>,
    e2_publishers: Option<&E2Publishers>,
    fk_model: Option<&dyn KinematicsDynamicsBackend>,
) -> Result<(), Box<dyn Error>> {
    let timestamp_us = snapshot.timestamp_micros.min(u128::from(u64::MAX)) as u64;
    if config
        .arm
        .as_ref()
        .is_some_and(|channel| is_active_replay_mode(channel.mode))
    {
        let positions =
            arm_positions_from_snapshot(snapshot).ok_or("active arm snapshot is incomplete")?;
        if let Some(publishers) = arm_publishers {
            if let Some(publisher) = &publishers.joint_position {
                publisher.send_copy(JointVector15::from_slice(timestamp_us, &positions))?;
            }
            if let (Some(publisher), Some(model)) = (&publishers.end_effector_pose, fk_model) {
                let pose: [f64; 7] = replay_fk_pose(model, &positions)?
                    .try_into()
                    .map_err(|_| "AIRBOT Replay FK pose did not contain seven values")?;
                publisher.send_copy(Pose7 {
                    timestamp_us,
                    values: pose,
                })?;
            }
        }
    }
    if config
        .e2
        .as_ref()
        .is_some_and(|channel| is_active_replay_mode(channel.mode))
    {
        let position =
            e2_position_from_snapshot(snapshot).ok_or("active E2 snapshot is incomplete")?;
        if let Some(publisher) =
            e2_publishers.and_then(|publishers| publishers.parallel_position.as_ref())
        {
            publisher.send_copy(ParallelVector2::from_slice(timestamp_us, &[position]))?;
        }
    }
    Ok(())
}

fn open_arm_publishers(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel: &rollio_device_airbot_replay::ReplayChannelRuntime,
) -> Result<ArmPublishers, Box<dyn Error>> {
    Ok(ArmPublishers {
        joint_position: channel
            .publish_states
            .contains(&RobotStateKind::JointPosition)
            .then(|| {
                open_joint_publisher(
                    node,
                    bus_root,
                    &channel.channel_type,
                    RobotStateKind::JointPosition,
                )
            })
            .transpose()?,
        end_effector_pose: channel
            .publish_states
            .contains(&RobotStateKind::EndEffectorPose)
            .then(|| open_pose_publisher(node, bus_root, &channel.channel_type))
            .transpose()?,
    })
}

fn open_e2_publishers(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel: &rollio_device_airbot_replay::ReplayChannelRuntime,
) -> Result<E2Publishers, Box<dyn Error>> {
    Ok(E2Publishers {
        parallel_position: channel
            .publish_states
            .contains(&RobotStateKind::ParallelPosition)
            .then(|| open_parallel_publisher(node, bus_root, &channel.channel_type))
            .transpose()?,
    })
}

fn open_joint_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
    state_kind: RobotStateKind,
) -> Result<JointPublisher, Box<dyn Error>> {
    let topic: ServiceName =
        channel_state_service_name(bus_root, channel_type, state_kind.topic_suffix())
            .as_str()
            .try_into()?;
    let service = node
        .service_builder(&topic)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_pose_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<PosePublisher, Box<dyn Error>> {
    let topic: ServiceName = channel_state_service_name(
        bus_root,
        channel_type,
        RobotStateKind::EndEffectorPose.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let service = node
        .service_builder(&topic)
        .publish_subscribe::<Pose7>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_parallel_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<ParallelPublisher, Box<dyn Error>> {
    let topic: ServiceName = channel_state_service_name(
        bus_root,
        channel_type,
        RobotStateKind::ParallelPosition.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let service = node
        .service_builder(&topic)
        .publish_subscribe::<ParallelVector2>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error>> {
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

fn open_mode_port(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
    current: RobotMode,
) -> Result<ModePort, Box<dyn Error>> {
    let control_name: ServiceName = channel_mode_control_service_name(bus_root, channel_type)
        .as_str()
        .try_into()?;
    let control_service = node
        .service_builder(&control_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()?;
    let info_name: ServiceName = channel_mode_info_service_name(bus_root, channel_type)
        .as_str()
        .try_into()?;
    let info_service = node
        .service_builder(&info_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()?;
    Ok(ModePort {
        subscriber: control_service.subscriber_builder().create()?,
        publisher: info_service.publisher_builder().create()?,
        current,
    })
}

fn drain_shutdown_events(subscriber: &ShutdownSubscriber) -> Result<bool, Box<dyn Error>> {
    while let Some(sample) = subscriber.receive()? {
        if matches!(*sample.payload(), ControlEvent::Shutdown) {
            return Ok(true);
        }
    }
    Ok(false)
}

fn update_mode(port: &mut Option<ModePort>) -> Result<(), Box<dyn Error>> {
    let Some(port) = port else {
        return Ok(());
    };
    while let Some(sample) = port.subscriber.receive()? {
        port.current = requested_robot_mode(*sample.payload())?;
    }
    Ok(())
}

fn publish_mode(port: &Option<ModePort>) -> Result<(), Box<dyn Error>> {
    if let Some(port) = port {
        let mode = reported_channel_mode(port.current)?;
        port.publisher.send_copy(mode)?;
    }
    Ok(())
}

fn requested_robot_mode(mode: DeviceChannelMode) -> Result<RobotMode, Box<dyn Error>> {
    match mode {
        DeviceChannelMode::FreeDrive | DeviceChannelMode::Enabled => Ok(RobotMode::FreeDrive),
        DeviceChannelMode::Identifying => Ok(RobotMode::Identifying),
        DeviceChannelMode::Park => Err("parking not supported".into()),
        DeviceChannelMode::Disabled => Ok(RobotMode::Disabled),
        DeviceChannelMode::CommandFollowing => {
            Err("AIRBOT Replay is read-only and cannot enter command-following mode".into())
        }
    }
}

fn reported_channel_mode(mode: RobotMode) -> Result<DeviceChannelMode, Box<dyn Error>> {
    match mode {
        RobotMode::FreeDrive => Ok(DeviceChannelMode::FreeDrive),
        RobotMode::Identifying => Ok(DeviceChannelMode::Identifying),
        RobotMode::Disabled => Ok(DeviceChannelMode::Disabled),
        RobotMode::CommandFollowing => {
            Err("AIRBOT Replay runtime entered unsupported command-following mode".into())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{reported_channel_mode, requested_robot_mode};
    use rollio_types::config::RobotMode;
    use rollio_types::messages::DeviceChannelMode;

    #[test]
    fn identifying_mode_round_trips_without_losing_logical_state() {
        assert_eq!(
            requested_robot_mode(DeviceChannelMode::Identifying)
                .expect("Replay accepts identifying mode"),
            RobotMode::Identifying
        );
        assert_eq!(
            reported_channel_mode(RobotMode::Identifying).expect("Replay reports identifying mode"),
            DeviceChannelMode::Identifying
        );
    }

    #[test]
    fn mode_mapping_keeps_legacy_enabled_and_rejects_command_following() {
        assert_eq!(
            requested_robot_mode(DeviceChannelMode::Enabled)
                .expect("legacy enabled maps to free-drive"),
            RobotMode::FreeDrive
        );
        assert!(requested_robot_mode(DeviceChannelMode::CommandFollowing).is_err());
        assert!(reported_channel_mode(RobotMode::CommandFollowing).is_err());
    }
}
