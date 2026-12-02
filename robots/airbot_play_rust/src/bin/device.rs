use airbot_play_rust::arm::{
    ArmJointFeedback, ArmState, ARM_DOF, DEFAULT_FOLLOWING_KD, DEFAULT_FOLLOWING_KP,
    PLAY_ARM_JOINT_POSITION_MAX, PLAY_ARM_JOINT_POSITION_MIN,
};
use airbot_play_rust::can::worker::{CanTxPriority, CanWorkerBackend};
use airbot_play_rust::client::AirbotPlayClient;
use airbot_play_rust::eef::{
    default_mit_gains_for, g2, g2t, G2CommandMode, G2tCommandMode, SingleEefCommand,
};
use airbot_play_rust::model::{ModelBackendKind, MountedEefType, Pose};
use airbot_play_rust::probe::discover::{probe_all, probe_product_serials};
use airbot_play_rust::protocol::board::gpio::PlayLedProtocol;
use clap::{Args, Parser, Subcommand};
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_command_service_name, channel_mode_control_service_name,
    channel_mode_info_service_name, channel_state_service_name, CONTROL_EVENTS_MAX_NODES,
    CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE,
    STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    BinaryDeviceConfig, CartesianMotionLimits, ChannelCommandDefaults, DeviceQueryChannel,
    DeviceQueryDevice, DeviceQueryResponse, DeviceType, DirectJointCompatibility,
    DirectJointCompatibilityPeer, MotionLimits, ParallelControlMode, RobotCommandKind, RobotMode,
    RobotStateKind, StateValueLimitsEntry,
};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, JointMitCommand15, JointVector15, ParallelMitCommand2,
    ParallelVector2, Pose7,
};
use serde_json::json;
use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const DRIVER_NAME: &str = "airbot-play";
/// Per-CAN-request timeout used by the upstream `probe_all`. Real AIRBOT
/// replies arrive in tens of milliseconds; the previous 1000ms default was
/// chosen for slow CAN hardware but multiplies with the four sequential
/// `pcba_name` / `product_sn` / `pcba_sn` / `eef_type` requests that
/// `probe_all` issues per interface — so an empty CAN bus took ~4 seconds
/// to clear, easily blowing the controller's `DISCOVERY_TIMEOUT`. 250ms is
/// well above any observed real-hardware response time and drops the
/// empty-bus probe to ~1 second total.
const DEFAULT_PROBE_TIMEOUT_MS: u64 = 250;

// AIRBOT Play arm velocity / effort bounds use conservative max-rate values
// from the motor protocol. Joint position limits are shared with the
// low-level AIRBOT model so Play and Replay expose one mechanical envelope.
const ARM_JOINT_VELOCITY_BOUND: f64 = std::f64::consts::PI; // ±180°/s
const ARM_JOINT_EFFORT_BOUND: f64 = 50.0; // Nm; conservative upper envelope

// Per-joint kinematic limits fed to the teleop router's ruckig trajectory
// generator (rad/s, rad/s^2, rad/s^3). Velocity matches the visualization
// envelope; acceleration / jerk are conservative values that keep the
// generated motion well inside the arm's mechanical capability while still
// allowing it to track normal operator motion. `max_tracking_error` bounds
// how far the published command may lead the live follower before the
// router stops advancing (the wedged-follower guard).
const ARM_JOINT_MAX_ACCELERATION: f64 = 10.0;
const ARM_JOINT_MAX_JERK: f64 = 100.0;
const ARM_JOINT_MAX_TRACKING_ERROR: f64 = 0.25;

// Cartesian (end_pose) limits for the arm: linear in m/s, m/s^2, m/s^3;
// angular in rad/s, rad/s^2, rad/s^3; tracking errors in m / rad.
const ARM_CARTESIAN_LINEAR_VELOCITY: f64 = 1.0;
const ARM_CARTESIAN_LINEAR_ACCELERATION: f64 = 10.0;
const ARM_CARTESIAN_LINEAR_JERK: f64 = 100.0;
const ARM_CARTESIAN_ANGULAR_VELOCITY: f64 = 2.0;
const ARM_CARTESIAN_ANGULAR_ACCELERATION: f64 = 20.0;
const ARM_CARTESIAN_ANGULAR_JERK: f64 = 200.0;
const ARM_CARTESIAN_LINEAR_TRACKING_ERROR: f64 = 0.05;
const ARM_CARTESIAN_ANGULAR_TRACKING_ERROR: f64 = 0.1;

// Parallel gripper kinematic limits (m/s, m/s^2, m/s^3, m).
const EEF_MAX_ACCELERATION: f64 = 5.0;
const EEF_MAX_JERK: f64 = 50.0;
const EEF_MAX_TRACKING_ERROR: f64 = 0.02;

// EE pose: x/y/z in metres, qx/qy/qz/qw unit quaternion.
const ARM_EE_POSE_MIN: [f64; 7] = [-0.6, -0.6, -0.1, -1.0, -1.0, -1.0, -1.0];
const ARM_EE_POSE_MAX: [f64; 7] = [0.6, 0.6, 0.7, 1.0, 1.0, 1.0, 1.0];

// Parallel gripper envelope (e2 / g2): position in metres, velocity m/s,
// effort in newtons.
const EEF_POSITION_MIN: f64 = 0.0;
const EEF_POSITION_MAX: f64 = 0.07;
const G2T_POSITION_MAX: f64 = 0.0973;
const EEF_VELOCITY_BOUND: f64 = 0.5;
const EEF_EFFORT_BOUND: f64 = 10.0;

fn arm_value_limits() -> Vec<StateValueLimitsEntry> {
    vec![
        StateValueLimitsEntry::new(
            RobotStateKind::JointPosition,
            PLAY_ARM_JOINT_POSITION_MIN.to_vec(),
            PLAY_ARM_JOINT_POSITION_MAX.to_vec(),
        ),
        StateValueLimitsEntry::symmetric(
            RobotStateKind::JointVelocity,
            ARM_JOINT_VELOCITY_BOUND,
            ARM_DOF,
        ),
        StateValueLimitsEntry::symmetric(
            RobotStateKind::JointEffort,
            ARM_JOINT_EFFORT_BOUND,
            ARM_DOF,
        ),
        StateValueLimitsEntry::new(
            RobotStateKind::EndEffectorPose,
            ARM_EE_POSE_MIN.to_vec(),
            ARM_EE_POSE_MAX.to_vec(),
        ),
    ]
}

fn eef_value_limits(mounted: Option<&MountedEefType>) -> Vec<StateValueLimitsEntry> {
    let position_max = match mounted {
        Some(MountedEefType::G2t) => G2T_POSITION_MAX,
        _ => EEF_POSITION_MAX,
    };
    vec![
        StateValueLimitsEntry::uniform(
            RobotStateKind::ParallelPosition,
            EEF_POSITION_MIN,
            position_max,
            1,
        ),
        StateValueLimitsEntry::symmetric(RobotStateKind::ParallelVelocity, EEF_VELOCITY_BOUND, 1),
        StateValueLimitsEntry::symmetric(RobotStateKind::ParallelEffort, EEF_EFFORT_BOUND, 1),
    ]
}

fn arm_motion_limits() -> MotionLimits {
    MotionLimits {
        max_velocity: vec![ARM_JOINT_VELOCITY_BOUND; ARM_DOF],
        max_acceleration: vec![ARM_JOINT_MAX_ACCELERATION; ARM_DOF],
        max_jerk: vec![ARM_JOINT_MAX_JERK; ARM_DOF],
        max_tracking_error: vec![ARM_JOINT_MAX_TRACKING_ERROR; ARM_DOF],
        cartesian: Some(CartesianMotionLimits {
            max_linear_velocity: ARM_CARTESIAN_LINEAR_VELOCITY,
            max_linear_acceleration: ARM_CARTESIAN_LINEAR_ACCELERATION,
            max_linear_jerk: ARM_CARTESIAN_LINEAR_JERK,
            max_angular_velocity: ARM_CARTESIAN_ANGULAR_VELOCITY,
            max_angular_acceleration: ARM_CARTESIAN_ANGULAR_ACCELERATION,
            max_angular_jerk: ARM_CARTESIAN_ANGULAR_JERK,
            max_linear_tracking_error: ARM_CARTESIAN_LINEAR_TRACKING_ERROR,
            max_angular_tracking_error: ARM_CARTESIAN_ANGULAR_TRACKING_ERROR,
        }),
    }
}

fn eef_motion_limits() -> MotionLimits {
    MotionLimits::uniform(
        1,
        EEF_VELOCITY_BOUND,
        EEF_MAX_ACCELERATION,
        EEF_MAX_JERK,
        EEF_MAX_TRACKING_ERROR,
    )
}

#[derive(Debug, Parser)]
#[command(name = "rollio-device-airbot-play")]
#[command(about = "AIRBOT Play device driver on the Sprint Extra A contract")]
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
        /// Operator-provided config (path) — hardware reports take precedence.
        #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
        config: Option<PathBuf>,
        /// Operator-provided config (inline TOML) — hardware reports take precedence.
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

#[derive(Debug, Clone)]
struct RuntimeConfig {
    bus_root: String,
    id: String,
    forced_eef: Option<MountedEefType>,
    arm: Option<ArmChannelRuntime>,
    eef: Option<EefChannelRuntime>,
}

#[derive(Debug, Clone)]
struct ArmChannelRuntime {
    channel_type: String,
    mode: RobotMode,
    dof: usize,
    control_frequency_hz: f64,
    publish_states: Vec<RobotStateKind>,
    command_defaults: ChannelCommandDefaults,
}

#[derive(Debug, Clone)]
struct EefChannelRuntime {
    channel_type: String,
    mode: RobotMode,
    control_frequency_hz: f64,
    command_defaults: ChannelCommandDefaults,
    mounted: MountedEefType,
}

type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ChannelModeSubscriber =
    iceoryx2::port::subscriber::Subscriber<ipc::Service, DeviceChannelMode, ()>;
type ChannelModePublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;
type ParallelPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, ParallelVector2, ()>;
type ParallelPositionSubscriber =
    iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelVector2, ()>;
type ParallelMitSubscriber =
    iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelMitCommand2, ()>;

/// Coordinates the physical AIRBOT Play base LED so it stays on while **either** the arm or EEF
/// channel is in identifying mode (each channel has its own mode IPC service).
struct IdentifyLedGate {
    arm_identifying: AtomicBool,
    eef_identifying: AtomicBool,
    led_on: AtomicBool,
}

impl IdentifyLedGate {
    fn new() -> Self {
        Self {
            arm_identifying: AtomicBool::new(false),
            eef_identifying: AtomicBool::new(false),
            led_on: AtomicBool::new(false),
        }
    }

    fn set_arm_identifying(
        &self,
        runtime: &tokio::runtime::Runtime,
        client: &AirbotPlayClient,
        identifying: bool,
    ) -> Result<(), Box<dyn Error>> {
        self.arm_identifying.store(identifying, Ordering::Relaxed);
        self.sync(runtime, client)
    }

    fn set_eef_identifying(
        &self,
        runtime: &tokio::runtime::Runtime,
        client: &AirbotPlayClient,
        identifying: bool,
    ) -> Result<(), Box<dyn Error>> {
        self.eef_identifying.store(identifying, Ordering::Relaxed);
        self.sync(runtime, client)
    }

    fn sync(
        &self,
        runtime: &tokio::runtime::Runtime,
        client: &AirbotPlayClient,
    ) -> Result<(), Box<dyn Error>> {
        let want = self.arm_identifying.load(Ordering::Relaxed)
            || self.eef_identifying.load(Ordering::Relaxed);
        let prev = self.led_on.load(Ordering::Relaxed);
        if want == prev {
            return Ok(());
        }
        set_identify_led(runtime, client, want)?;
        self.led_on.store(want, Ordering::Relaxed);
        Ok(())
    }
}

#[tokio::main]
async fn main() {
    if let Err(error) = run_cli(Cli::parse()).await {
        eprintln!("rollio-device-airbot-play: {error}");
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
                for device in &devices {
                    println!("AIRBOT Play ({})", device.id);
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
            let device = resolve_probe_device(&id, Duration::from_millis(timeout_ms)).await?;
            let valid =
                channel_types.is_empty() || channel_types.iter().all(|value| value == "arm");
            let report = json!({
                "valid": valid,
                "id": device.id,
                "channel_types": channel_types,
            });
            if json {
                println!("{}", serde_json::to_string_pretty(&report)?);
            } else if valid {
                println!("{} is valid", id);
            } else {
                println!("{} is invalid", id);
            }
            if !valid {
                return Err("airbot-play validate failed".into());
            }
        }
        Command::Query {
            id,
            timeout_ms,
            json,
            config: _,
            config_inline: _,
        } => {
            let response = query_device(&id, Duration::from_millis(timeout_ms)).await?;
            if json {
                println!("{}", serde_json::to_string_pretty(&response)?);
            } else {
                for device in &response.devices {
                    println!("{} ({})", device.device_label, device.id);
                    for channel in &device.channels {
                        println!("  - {} [robot]", channel.channel_type);
                    }
                }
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
    let instances = probe_all(timeout).await?.instances;
    let mut devices = Vec::new();
    for instance in instances {
        let Some(id) = instance
            .product_sn
            .as_deref()
            .map(str::trim)
            .filter(|value| !value.is_empty())
        else {
            continue;
        };
        let mut channels = vec![DeviceQueryChannel {
            channel_type: "arm".into(),
            kind: DeviceType::Robot,
            available: true,
            channel_label: Some("AIRBOT Play".into()),
            default_name: Some("airbot_play_arm".into()),
            modes: vec![
                "free-drive".into(),
                "command-following".into(),
                "identifying".into(),
                "disabled".into(),
            ],
            profiles: Vec::new(),
            supported_states: vec![
                RobotStateKind::JointPosition,
                RobotStateKind::JointVelocity,
                RobotStateKind::JointEffort,
                RobotStateKind::EndEffectorPose,
            ],
            supported_commands: vec![
                RobotCommandKind::JointPosition,
                RobotCommandKind::JointMit,
                RobotCommandKind::EndPose,
            ],
            supports_fk: true,
            supports_ik: true,
            dof: Some(ARM_DOF as u32),
            default_control_frequency_hz: Some(250.0),
            direct_joint_compatibility: arm_direct_joint_compatibility(),
            defaults: merged_arm_command_defaults(&ChannelCommandDefaults::default()),
            value_limits: arm_value_limits(),
            motion_limits: arm_motion_limits(),
            supported_sensor_kinds: Vec::new(),
            default_sample_rate_hz: None,
            sensor_shape_hints: Default::default(),
            optional_info: Default::default(),
        }];
        let mounted = instance
            .mounted_eef
            .as_deref()
            .map(MountedEefType::from_label);
        if let Some((eef_channel_type, defaults)) = mounted_eef_channel(mounted.as_ref()) {
            let (channel_label, default_name) = match eef_channel_type.as_str() {
                "e2" => ("AIRBOT E2".to_string(), "airbot_e2".to_string()),
                "g2" => ("AIRBOT G2".to_string(), "airbot_g2".to_string()),
                other => (
                    format!("AIRBOT {}", other.to_uppercase()),
                    format!("airbot_{other}"),
                ),
            };
            // EEF pairing legality: e2 can only be a follower of g2; g2 can
            // both lead and follow e2 or g2. Encoded directly here so the
            // controller's pairing validator stays driver-agnostic.
            let direct_joint_compatibility = match eef_channel_type.as_str() {
                "e2" => DirectJointCompatibility {
                    can_lead: Vec::new(),
                    can_follow: vec![DirectJointCompatibilityPeer {
                        driver: DRIVER_NAME.into(),
                        channel_type: "g2".into(),
                    }],
                },
                "g2" => DirectJointCompatibility {
                    can_lead: vec![
                        DirectJointCompatibilityPeer {
                            driver: DRIVER_NAME.into(),
                            channel_type: "e2".into(),
                        },
                        DirectJointCompatibilityPeer {
                            driver: DRIVER_NAME.into(),
                            channel_type: "g2".into(),
                        },
                    ],
                    can_follow: vec![
                        DirectJointCompatibilityPeer {
                            driver: DRIVER_NAME.into(),
                            channel_type: "e2".into(),
                        },
                        DirectJointCompatibilityPeer {
                            driver: DRIVER_NAME.into(),
                            channel_type: "g2".into(),
                        },
                    ],
                },
                "g2t" => DirectJointCompatibility {
                    can_lead: vec![DirectJointCompatibilityPeer {
                        driver: DRIVER_NAME.into(),
                        channel_type: "g2t".into(),
                    }],
                    can_follow: vec![DirectJointCompatibilityPeer {
                        driver: DRIVER_NAME.into(),
                        channel_type: "g2t".into(),
                    }],
                },
                _ => DirectJointCompatibility::default(),
            };
            // E2 is a passive parallel gripper (no actuation), so it can
            // only be observed in free-drive — there is no servo to follow
            // commands, identify, or be electrically disabled. G2 actuates
            // and exposes the full mode set. Keeping this driver-side
            // makes the controller's mode cycle fully capability-driven:
            // the wizard simply hides modes the driver doesn't advertise.
            let modes: Vec<String> = match eef_channel_type.as_str() {
                "e2" => vec!["free-drive".into()],
                _ => vec![
                    "free-drive".into(),
                    "command-following".into(),
                    "identifying".into(),
                    "disabled".into(),
                ],
            };
            channels.push(DeviceQueryChannel {
                channel_type: eef_channel_type,
                kind: DeviceType::Robot,
                available: true,
                channel_label: Some(channel_label),
                default_name: Some(default_name),
                modes,
                profiles: Vec::new(),
                supported_states: vec![
                    RobotStateKind::ParallelPosition,
                    RobotStateKind::ParallelVelocity,
                    RobotStateKind::ParallelEffort,
                ],
                supported_commands: vec![
                    RobotCommandKind::ParallelPosition,
                    RobotCommandKind::ParallelMit,
                ],
                supports_fk: false,
                supports_ik: false,
                dof: Some(1),
                default_control_frequency_hz: Some(250.0),
                direct_joint_compatibility,
                defaults,
                value_limits: eef_value_limits(mounted.as_ref()),
                motion_limits: eef_motion_limits(),
                supported_sensor_kinds: Vec::new(),
                default_sample_rate_hz: None,
                sensor_shape_hints: Default::default(),
                optional_info: Default::default(),
            });
        }
        let mut device = DeviceQueryDevice {
            id: id.to_owned(),
            device_class: DRIVER_NAME.into(),
            device_label: "AIRBOT Play".into(),
            default_device_name: Some("airbot_play".into()),
            optional_info: Default::default(),
            channels,
        };
        populate_airbot_optional_info(&mut device, mounted.as_ref());
        devices.push(device);
    }
    Ok(devices)
}

fn populate_airbot_optional_info(device: &mut DeviceQueryDevice, mounted: Option<&MountedEefType>) {
    device
        .optional_info
        .insert("transport".into(), "can".into());
    if let Some(mounted) = mounted.filter(|mounted| !matches!(mounted, MountedEefType::None)) {
        device
            .optional_info
            .insert("end_effector".into(), mounted.as_label().to_owned().into());
    }
}

async fn resolve_probe_device(
    id: &str,
    timeout: Duration,
) -> Result<DeviceQueryDevice, Box<dyn Error>> {
    let devices = probe_devices(timeout).await?;
    devices
        .into_iter()
        .find(|device| device.id == id)
        .ok_or_else(|| format!("unknown AIRBOT Play device id: {id}").into())
}

async fn query_device(id: &str, timeout: Duration) -> Result<DeviceQueryResponse, Box<dyn Error>> {
    let device = resolve_probe_device(id, timeout).await?;
    Ok(DeviceQueryResponse {
        driver: DRIVER_NAME.into(),
        devices: vec![device],
    })
}

fn select_interface_for_sn(id: &str, matches: &[(String, String)]) -> Result<String, String> {
    let id = id.trim();
    if id.is_empty() {
        return Err("AIRBOT Play device SN must not be empty".into());
    }
    let interfaces: Vec<&str> = matches
        .iter()
        .filter(|(_, product_sn)| product_sn.trim() == id)
        .map(|(interface, _)| interface.as_str())
        .collect();
    match interfaces.as_slice() {
        [] => Err(format!("no CAN interface reported AIRBOT Play SN {id}")),
        [interface] => Ok((*interface).to_owned()),
        _ => Err(format!(
            "multiple CAN interfaces reported AIRBOT Play SN {id}: {}",
            interfaces.join(", ")
        )),
    }
}

fn load_runtime_config(args: &RunArgs) -> Result<RuntimeConfig, Box<dyn Error>> {
    let device = if let Some(config_path) = &args.config {
        BinaryDeviceConfig::from_file(config_path)?
    } else if let Some(config_inline) = &args.config_inline {
        config_inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    if device.driver != DRIVER_NAME {
        return Err(format!("expected driver {DRIVER_NAME}, got {}", device.driver).into());
    }
    let mounted = MountedEefType::from_label(
        device
            .extra
            .get("end_effector")
            .and_then(|value| value.as_str())
            .unwrap_or("none"),
    );
    let id = device.id.trim().to_owned();
    let forced_eef = match &mounted {
        MountedEefType::None => None,
        _ => Some(mounted.clone()),
    };
    Ok(RuntimeConfig {
        bus_root: device.bus_root,
        id,
        forced_eef,
        arm: device
            .channels
            .iter()
            .find(|channel| {
                channel.enabled
                    && channel.kind == DeviceType::Robot
                    && channel.channel_type == "arm"
            })
            .map(|channel| ArmChannelRuntime {
                channel_type: channel.channel_type.clone(),
                mode: channel.mode.unwrap_or(RobotMode::FreeDrive),
                dof: channel.dof.unwrap_or(ARM_DOF as u32) as usize,
                control_frequency_hz: channel.control_frequency_hz.unwrap_or(250.0),
                publish_states: if channel.publish_states.is_empty() {
                    vec![
                        RobotStateKind::JointPosition,
                        RobotStateKind::JointVelocity,
                        RobotStateKind::JointEffort,
                        RobotStateKind::EndEffectorPose,
                    ]
                } else {
                    channel.publish_states.clone()
                },
                command_defaults: merged_arm_command_defaults(&channel.command_defaults),
            }),
        eef: device
            .channels
            .iter()
            .find(|channel| {
                channel.enabled
                    && channel.kind == DeviceType::Robot
                    && channel.channel_type != "arm"
            })
            .map(|channel| EefChannelRuntime {
                channel_type: channel.channel_type.clone(),
                mode: channel.mode.unwrap_or(RobotMode::FreeDrive),
                control_frequency_hz: channel.control_frequency_hz.unwrap_or(250.0),
                command_defaults: merged_eef_command_defaults(&mounted, &channel.command_defaults),
                mounted,
            }),
    })
}

async fn run_device(config: RuntimeConfig) -> Result<(), Box<dyn Error>> {
    let serial_probe =
        probe_product_serials(Duration::from_millis(DEFAULT_PROBE_TIMEOUT_MS)).await?;
    for warning in &serial_probe.warnings {
        eprintln!(
            "AIRBOT serial probe warning on {}: {}",
            warning.interface.as_deref().unwrap_or("unknown interface"),
            warning.message
        );
    }
    let matches: Vec<(String, String)> = serial_probe
        .matches
        .into_iter()
        .map(|matched| (matched.interface, matched.product_sn))
        .collect();
    let interface = select_interface_for_sn(&config.id, &matches)?;
    eprintln!("AIRBOT Play SN {} resolved to {interface}", config.id);
    let client = Arc::new(
        AirbotPlayClient::connect_control_with_backends_forced_eef(
            interface,
            CanWorkerBackend::AsyncFd,
            ModelBackendKind::PlayAnalytical,
            config.forced_eef.clone(),
        )
        .await?,
    );
    let identify_led_gate = Arc::new(IdentifyLedGate::new());
    let stop = Arc::new(AtomicBool::new(false));

    // Catch SIGINT / SIGTERM and flip the same `stop` flag the channel
    // loops already poll, so the cleanup at the end of `run_arm_channel` /
    // `run_eef_channel` can run `set_arm_state(ArmState::Disabled)` /
    // `set_eef_state(EefState::Disabled)` before the process exits. Without
    // this, Ctrl+C in the controller's terminal also reaches the device
    // process group and kills the device with the default SIGINT action,
    // bypassing the cleanup — so the arm motors stayed energized after a
    // collect session ended.
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let mut handles = Vec::new();

    if let Some(arm) = config.arm.clone() {
        let client = Arc::clone(&client);
        let bus_root = config.bus_root.clone();
        let stop_flag = Arc::clone(&stop);
        let identify_led_gate = Arc::clone(&identify_led_gate);
        let handle = std::thread::Builder::new()
            .name(format!("rollio-airbot-arm-{}", arm.channel_type))
            .spawn(move || {
                let result = run_arm_channel(
                    client,
                    bus_root,
                    arm,
                    Arc::clone(&stop_flag),
                    identify_led_gate,
                );
                if result.is_err() {
                    stop_flag.store(true, Ordering::Relaxed);
                }
                result.map_err(|error| error.to_string())
            })?;
        handles.push(handle);
    }

    if let Some(eef) = config.eef.clone() {
        let client = Arc::clone(&client);
        let bus_root = config.bus_root.clone();
        let stop_flag = Arc::clone(&stop);
        let identify_led_gate = Arc::clone(&identify_led_gate);
        let handle = std::thread::Builder::new()
            .name(format!("rollio-airbot-eef-{}", eef.channel_type))
            .spawn(move || {
                let result = run_eef_channel(
                    client,
                    bus_root,
                    eef,
                    Arc::clone(&stop_flag),
                    identify_led_gate,
                );
                if result.is_err() {
                    stop_flag.store(true, Ordering::Relaxed);
                }
                result.map_err(|error| error.to_string())
            })?;
        handles.push(handle);
    }

    let mut first_error = None;
    for handle in handles {
        match handle.join() {
            Ok(Ok(())) => {}
            Ok(Err(error)) => {
                if first_error.is_none() {
                    first_error = Some(error);
                }
            }
            Err(_) => {
                if first_error.is_none() {
                    first_error = Some("AIRBOT channel thread panicked".to_owned());
                }
            }
        }
    }

    client.shutdown_gracefully().await?;

    if let Some(error) = first_error {
        Err(error.into())
    } else {
        Ok(())
    }
}

fn arm_state_for_mode(mode: RobotMode) -> ArmState {
    match mode {
        RobotMode::Disabled => ArmState::Disabled,
        RobotMode::FreeDrive | RobotMode::Identifying => ArmState::FreeDrive,
        RobotMode::CommandFollowing => ArmState::CommandFollowing,
    }
}

fn eef_state_for_mode(mode: RobotMode) -> airbot_play_rust::eef::EefState {
    match mode {
        RobotMode::Disabled => airbot_play_rust::eef::EefState::Disabled,
        RobotMode::FreeDrive => airbot_play_rust::eef::EefState::FreeDrive,
        RobotMode::CommandFollowing | RobotMode::Identifying => {
            airbot_play_rust::eef::EefState::Enabled
        }
    }
}

fn run_arm_channel(
    client: Arc<AirbotPlayClient>,
    bus_root: String,
    config: ArmChannelRuntime,
    stop: Arc<AtomicBool>,
    identify_led_gate: Arc<IdentifyLedGate>,
) -> Result<(), Box<dyn Error>> {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let joint_position_topic: ServiceName = channel_state_service_name(
        &bus_root,
        &config.channel_type,
        RobotStateKind::JointPosition.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let joint_velocity_topic: ServiceName = channel_state_service_name(
        &bus_root,
        &config.channel_type,
        RobotStateKind::JointVelocity.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let joint_effort_topic: ServiceName = channel_state_service_name(
        &bus_root,
        &config.channel_type,
        RobotStateKind::JointEffort.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let ee_pose_topic: ServiceName = channel_state_service_name(
        &bus_root,
        &config.channel_type,
        RobotStateKind::EndEffectorPose.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let joint_position_command_topic: ServiceName = channel_command_service_name(
        &bus_root,
        &config.channel_type,
        RobotCommandKind::JointPosition.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let joint_mit_command_topic: ServiceName = channel_command_service_name(
        &bus_root,
        &config.channel_type,
        RobotCommandKind::JointMit.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let end_pose_command_topic: ServiceName = channel_command_service_name(
        &bus_root,
        &config.channel_type,
        RobotCommandKind::EndPose.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    // Bump the iceoryx2 ring buffer / history caps on every state and
    // command topic to `STATE_BUFFER` so the consumer (assembler / teleop
    // router) can absorb up to ~4 s of work without silently overwriting
    // unread 250 Hz samples. See `rollio_bus::STATE_BUFFER` for rationale.
    let joint_position_service = node
        .service_builder(&joint_position_topic)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let joint_velocity_service = node
        .service_builder(&joint_velocity_topic)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let joint_effort_service = node
        .service_builder(&joint_effort_topic)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let ee_pose_service = node
        .service_builder(&ee_pose_topic)
        .publish_subscribe::<Pose7>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let joint_position_publisher = joint_position_service.publisher_builder().create()?;
    let joint_velocity_publisher = joint_velocity_service.publisher_builder().create()?;
    let joint_effort_publisher = joint_effort_service.publisher_builder().create()?;
    let ee_pose_publisher = ee_pose_service.publisher_builder().create()?;
    let joint_position_command_service = node
        .service_builder(&joint_position_command_topic)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let joint_mit_command_service = node
        .service_builder(&joint_mit_command_topic)
        .publish_subscribe::<JointMitCommand15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let end_pose_command_service = node
        .service_builder(&end_pose_command_topic)
        .publish_subscribe::<Pose7>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let joint_position_subscriber = joint_position_command_service
        .subscriber_builder()
        .create()?;
    let joint_mit_subscriber = joint_mit_command_service.subscriber_builder().create()?;
    let end_pose_subscriber = end_pose_command_service.subscriber_builder().create()?;
    let shutdown_subscriber = open_shutdown_subscriber(&node)?;
    let mode_subscriber = open_channel_mode_subscriber(&node, &bus_root, &config.channel_type)?;
    let mode_info_publisher = open_channel_mode_publisher(&node, &bus_root, &config.channel_type)?;
    let mut current_mode = config.mode;
    let (following_kp, following_kd) = resolve_arm_following_gains(&config.command_defaults);
    client.arm().set_following_gains(following_kp, following_kd);

    let period = Duration::from_secs_f64(1.0 / config.control_frequency_hz.max(1.0));
    let mut next_tick = std::time::Instant::now();

    runtime.block_on(async { client.set_arm_state(arm_state_for_mode(current_mode)).await })?;
    mode_info_publisher.send_copy(robot_mode_to_channel_mode(current_mode))?;
    if current_mode == RobotMode::Identifying {
        identify_led_gate.set_arm_identifying(&runtime, &client, true)?;
    }

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown_subscriber)? {
            break;
        }
        if let Some(next_mode) = drain_channel_mode_events(&mode_subscriber)? {
            if next_mode != current_mode {
                if current_mode == RobotMode::Identifying {
                    identify_led_gate.set_arm_identifying(&runtime, &client, false)?;
                }
                runtime.block_on(async {
                    client.set_arm_state(arm_state_for_mode(next_mode)).await
                })?;
                if next_mode == RobotMode::Identifying {
                    identify_led_gate.set_arm_identifying(&runtime, &client, true)?;
                }
                current_mode = next_mode;
            }
        }
        mode_info_publisher.send_copy(robot_mode_to_channel_mode(current_mode))?;

        if current_mode == RobotMode::CommandFollowing {
            if let Some(command) = drain_joint_position_command(&joint_position_subscriber)? {
                client.submit_joint_target(command).map(|_| ())?;
            }
            if let Some(command) = drain_joint_mit_command(&joint_mit_subscriber)? {
                client.submit_joint_target(command).map(|_| ())?;
            }
            if let Some(command) = drain_end_pose_command(&end_pose_subscriber)? {
                client.submit_task_target(&command)?;
            }
        } else {
            let _ = drain_joint_position_command(&joint_position_subscriber)?;
            let _ = drain_joint_mit_command(&joint_mit_subscriber)?;
            let _ = drain_end_pose_command(&end_pose_subscriber)?;
        }

        if let Some(feedback) = client.arm().latest_feedback() {
            publish_states(
                &config,
                &feedback,
                client.query_current_pose().ok(),
                &joint_position_publisher,
                &joint_velocity_publisher,
                &joint_effort_publisher,
                &ee_pose_publisher,
            )?;
        }

        let now = std::time::Instant::now();
        next_tick += period;
        if next_tick > now {
            std::thread::sleep(next_tick - now);
        } else {
            next_tick = now;
        }
    }

    identify_led_gate.set_arm_identifying(&runtime, &client, false)?;
    runtime.block_on(async { client.set_arm_state(ArmState::Disabled).await })?;
    Ok(())
}

struct EefStatePublishers {
    position: Option<ParallelPublisher>,
    velocity: Option<ParallelPublisher>,
    effort: Option<ParallelPublisher>,
}

fn run_eef_channel(
    client: Arc<AirbotPlayClient>,
    bus_root: String,
    mut config: EefChannelRuntime,
    stop: Arc<AtomicBool>,
    identify_led_gate: Arc<IdentifyLedGate>,
) -> Result<(), Box<dyn Error>> {
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()?;
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let publishers = open_eef_state_publishers(&node, &bus_root, &config)?;
    let parallel_position_sub = open_parallel_position_subscriber(&node, &bus_root, &config)?;
    let parallel_mit_sub = open_parallel_mit_subscriber(&node, &bus_root, &config)?;
    let shutdown_subscriber = open_shutdown_subscriber(&node)?;
    let mode_subscriber = open_channel_mode_subscriber(&node, &bus_root, &config.channel_type)?;
    let mode_info_publisher = open_channel_mode_publisher(&node, &bus_root, &config.channel_type)?;
    let mut current_mode = config.mode;
    let period = Duration::from_secs_f64(1.0 / config.control_frequency_hz.max(1.0));
    let mut next_tick = std::time::Instant::now();
    let mut identify_started_at = None;

    let (pvt_velocity, pvt_current_threshold) = parallel_pvt_params(&config);
    match &config.mounted {
        MountedEefType::G2 => runtime.block_on(async {
            client
                .set_g2_command_mode(
                    g2_command_mode_from_config(&config.command_defaults.parallel_control_mode),
                    pvt_velocity,
                    pvt_current_threshold,
                )
                .await
        })?,
        MountedEefType::G2t => client.set_g2t_command_mode(
            g2t_command_mode_from_config(&config.command_defaults.parallel_control_mode),
            pvt_velocity,
            pvt_current_threshold,
        )?,
        _ => {}
    }

    runtime.block_on(async { client.set_eef_state(eef_state_for_mode(current_mode)).await })?;
    mode_info_publisher.send_copy(robot_mode_to_channel_mode(current_mode))?;
    if current_mode == RobotMode::Identifying {
        identify_led_gate.set_eef_identifying(&runtime, &client, true)?;
        identify_started_at = Some(std::time::Instant::now());
    }

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown_subscriber)? {
            break;
        }
        if let Some(next_mode) = drain_channel_mode_events(&mode_subscriber)? {
            if next_mode != current_mode {
                if current_mode == RobotMode::Identifying {
                    identify_led_gate.set_eef_identifying(&runtime, &client, false)?;
                    identify_started_at = None;
                }
                runtime.block_on(async {
                    client.set_eef_state(eef_state_for_mode(next_mode)).await
                })?;
                if next_mode == RobotMode::Identifying {
                    identify_led_gate.set_eef_identifying(&runtime, &client, true)?;
                    identify_started_at = Some(std::time::Instant::now());
                }
                current_mode = next_mode;
                config.mode = current_mode;
            }
        }
        mode_info_publisher.send_copy(robot_mode_to_channel_mode(current_mode))?;

        match current_mode {
            RobotMode::CommandFollowing => {
                if let Some(command) =
                    drain_eef_command(&parallel_position_sub, &parallel_mit_sub, &config)?
                {
                    submit_eef_command(&runtime, &client, &config.mounted, &command)?;
                }
            }
            RobotMode::Identifying => {
                let _ = drain_eef_command(&parallel_position_sub, &parallel_mit_sub, &config)?;
                if matches!(config.mounted, MountedEefType::G2 | MountedEefType::G2t) {
                    let command = identifying_g2_command(
                        &config.command_defaults,
                        identify_started_at.unwrap_or_else(std::time::Instant::now),
                    );
                    submit_eef_command(&runtime, &client, &config.mounted, &command)?;
                }
            }
            RobotMode::FreeDrive => {
                let _ = drain_eef_command(&parallel_position_sub, &parallel_mit_sub, &config)?;
            }
            RobotMode::Disabled => {
                let _ = drain_eef_command(&parallel_position_sub, &parallel_mit_sub, &config)?;
            }
        }

        if let Some(feedback) = client.eef().latest_feedback() {
            publish_eef_state(&publishers, &config.publish_states(), &feedback)?;
        }

        let now = std::time::Instant::now();
        next_tick += period;
        if next_tick > now {
            std::thread::sleep(next_tick - now);
        } else {
            next_tick = now;
        }
    }

    identify_led_gate.set_eef_identifying(&runtime, &client, false)?;
    runtime.block_on(async {
        client
            .set_eef_state(airbot_play_rust::eef::EefState::Disabled)
            .await
    })?;
    Ok(())
}

fn drain_shutdown_events(subscriber: &ShutdownSubscriber) -> Result<bool, Box<dyn Error>> {
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            None => return Ok(false),
        }
    }
}

fn drain_joint_position_command(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>,
) -> Result<Option<[f64; ARM_DOF]>, Box<dyn Error>> {
    let mut latest = None;
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                let payload = sample.payload();
                let mut targets = [0.0; ARM_DOF];
                let active = (payload.len as usize).min(ARM_DOF);
                targets[..active].copy_from_slice(&payload.values[..active]);
                latest = Some(targets);
            }
            None => return Ok(latest),
        }
    }
}

fn drain_joint_mit_command(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, JointMitCommand15, ()>,
) -> Result<Option<[f64; ARM_DOF]>, Box<dyn Error>> {
    let mut latest = None;
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                let payload = sample.payload();
                let mut targets = [0.0; ARM_DOF];
                let active = (payload.len as usize).min(ARM_DOF);
                targets[..active].copy_from_slice(&payload.position[..active]);
                latest = Some(targets);
            }
            None => return Ok(latest),
        }
    }
}

fn drain_end_pose_command(
    subscriber: &iceoryx2::port::subscriber::Subscriber<ipc::Service, Pose7, ()>,
) -> Result<Option<Pose>, Box<dyn Error>> {
    let mut latest = None;
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                latest = Some(Pose::from_slice(&sample.payload().values)?);
            }
            None => return Ok(latest),
        }
    }
}

fn publish_states(
    config: &ArmChannelRuntime,
    feedback: &ArmJointFeedback,
    pose: Option<Pose>,
    joint_position_publisher: &iceoryx2::port::publisher::Publisher<
        ipc::Service,
        JointVector15,
        (),
    >,
    joint_velocity_publisher: &iceoryx2::port::publisher::Publisher<
        ipc::Service,
        JointVector15,
        (),
    >,
    joint_effort_publisher: &iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>,
    ee_pose_publisher: &iceoryx2::port::publisher::Publisher<ipc::Service, Pose7, ()>,
) -> Result<(), Box<dyn Error>> {
    if !feedback.valid {
        return Ok(());
    }
    // Phase 7: stamp at sensor-feedback receipt time, not at publish time.
    // `ArmJointFeedback::timestamp_micros` is populated inside the
    // upstream `refresh_feedback_from_motors` callback at `SystemTime::now()`
    // when the latest CAN motor snapshot arrives — i.e. the moment the
    // measurement was actually received on the bus, before any control-loop
    // jitter or `next_tick` sleep on this thread shifts it.
    let timestamp_us = feedback_timestamp_us(feedback.timestamp_micros);
    if config
        .publish_states
        .contains(&RobotStateKind::JointPosition)
    {
        joint_position_publisher.send_copy(JointVector15::from_slice(
            timestamp_us,
            &feedback.positions[..config.dof.min(ARM_DOF)],
        ))?;
    }
    if config
        .publish_states
        .contains(&RobotStateKind::JointVelocity)
    {
        joint_velocity_publisher.send_copy(JointVector15::from_slice(
            timestamp_us,
            &feedback.velocities[..config.dof.min(ARM_DOF)],
        ))?;
    }
    if config.publish_states.contains(&RobotStateKind::JointEffort) {
        joint_effort_publisher.send_copy(JointVector15::from_slice(
            timestamp_us,
            &feedback.torques[..config.dof.min(ARM_DOF)],
        ))?;
    }
    if config
        .publish_states
        .contains(&RobotStateKind::EndEffectorPose)
    {
        if let Some(pose) = pose {
            let pose_values: [f64; 7] = pose
                .as_vec()
                .try_into()
                .map_err(|_| "AIRBOT pose did not contain 7 values")?;
            ee_pose_publisher.send_copy(Pose7 {
                timestamp_us,
                values: pose_values,
            })?;
        }
    }
    Ok(())
}

fn parallel_mit_gains(config: &EefChannelRuntime) -> (f64, f64) {
    let driver = default_mit_gains_for(&config.mounted);
    (
        config
            .command_defaults
            .parallel_mit_kp
            .first()
            .copied()
            .unwrap_or(driver.kp),
        config
            .command_defaults
            .parallel_mit_kd
            .first()
            .copied()
            .unwrap_or(driver.kd),
    )
}

fn drain_eef_command(
    position_subscriber: &ParallelPositionSubscriber,
    mit_subscriber: &ParallelMitSubscriber,
    config: &EefChannelRuntime,
) -> Result<Option<SingleEefCommand>, Box<dyn Error>> {
    let (default_kp, default_kd) = parallel_mit_gains(config);
    let mut latest = None;
    while let Some(sample) = position_subscriber.receive()? {
        latest = Some(SingleEefCommand {
            position: sample.payload().values[0],
            velocity: 0.0,
            effort: 0.0,
            mit_kp: default_kp,
            mit_kd: default_kd,
            current_threshold: 0.0,
        });
    }
    while let Some(sample) = mit_subscriber.receive()? {
        latest = Some(SingleEefCommand {
            position: sample.payload().position[0],
            velocity: sample.payload().velocity[0],
            effort: sample.payload().effort[0],
            mit_kp: if sample.payload().kp[0] == 0.0 {
                default_kp
            } else {
                sample.payload().kp[0]
            },
            mit_kd: if sample.payload().kd[0] == 0.0 {
                default_kd
            } else {
                sample.payload().kd[0]
            },
            current_threshold: 0.0,
        });
    }
    Ok(latest)
}

fn publish_eef_state(
    publishers: &EefStatePublishers,
    publish_states: &[RobotStateKind],
    feedback: &airbot_play_rust::eef::SingleEefFeedback,
) -> Result<(), Box<dyn Error>> {
    // Phase 7: stamp at sensor-feedback receipt time. See `publish_states`
    // for the same rationale on the arm side. `SingleEefFeedback` carries
    // its own `timestamp_micros` set at the moment the EEF CAN snapshot
    // landed inside the upstream runtime.
    let timestamp_us = feedback_timestamp_us(feedback.timestamp_micros);
    if publish_states.contains(&RobotStateKind::ParallelPosition) {
        if let Some(publisher) = &publishers.position {
            publisher.send_copy(ParallelVector2::from_slice(
                timestamp_us,
                &[feedback.position],
            ))?;
        }
    }
    if publish_states.contains(&RobotStateKind::ParallelVelocity) {
        if let Some(publisher) = &publishers.velocity {
            publisher.send_copy(ParallelVector2::from_slice(
                timestamp_us,
                &[feedback.velocity],
            ))?;
        }
    }
    if publish_states.contains(&RobotStateKind::ParallelEffort) {
        if let Some(publisher) = &publishers.effort {
            publisher.send_copy(ParallelVector2::from_slice(
                timestamp_us,
                &[feedback.effort],
            ))?;
        }
    }
    Ok(())
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error>> {
    let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let control_service = node
        .service_builder(&control_service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(control_service.subscriber_builder().create()?)
}

fn open_channel_mode_subscriber(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<ChannelModeSubscriber, Box<dyn Error>> {
    let mode_service_name: ServiceName = channel_mode_control_service_name(bus_root, channel_type)
        .as_str()
        .try_into()?;
    let mode_service = node
        .service_builder(&mode_service_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()?;
    Ok(mode_service.subscriber_builder().create()?)
}

fn open_channel_mode_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<ChannelModePublisher, Box<dyn Error>> {
    let mode_service_name: ServiceName = channel_mode_info_service_name(bus_root, channel_type)
        .as_str()
        .try_into()?;
    let mode_service = node
        .service_builder(&mode_service_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()?;
    Ok(mode_service.publisher_builder().create()?)
}

fn drain_channel_mode_events(
    subscriber: &ChannelModeSubscriber,
) -> Result<Option<RobotMode>, Box<dyn Error>> {
    let mut latest = None;
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                latest = match *sample.payload() {
                    DeviceChannelMode::FreeDrive => Some(RobotMode::FreeDrive),
                    DeviceChannelMode::CommandFollowing => Some(RobotMode::CommandFollowing),
                    DeviceChannelMode::Identifying => Some(RobotMode::Identifying),
                    DeviceChannelMode::Park => None,
                    DeviceChannelMode::Disabled => Some(RobotMode::Disabled),
                    DeviceChannelMode::Enabled => Some(RobotMode::FreeDrive),
                };
            }
            None => return Ok(latest),
        }
    }
}

fn robot_mode_to_channel_mode(mode: RobotMode) -> DeviceChannelMode {
    match mode {
        RobotMode::FreeDrive => DeviceChannelMode::FreeDrive,
        RobotMode::CommandFollowing => DeviceChannelMode::CommandFollowing,
        RobotMode::Identifying => DeviceChannelMode::Identifying,
        RobotMode::Disabled => DeviceChannelMode::Disabled,
    }
}

fn open_eef_state_publishers(
    node: &Node<ipc::Service>,
    bus_root: &str,
    config: &EefChannelRuntime,
) -> Result<EefStatePublishers, Box<dyn Error>> {
    let mut position = None;
    let mut velocity = None;
    let mut effort = None;
    if config
        .publish_states()
        .contains(&RobotStateKind::ParallelPosition)
    {
        position = Some(open_parallel_publisher(
            node,
            bus_root,
            &config.channel_type,
            RobotStateKind::ParallelPosition,
        )?);
    }
    if config
        .publish_states()
        .contains(&RobotStateKind::ParallelVelocity)
    {
        velocity = Some(open_parallel_publisher(
            node,
            bus_root,
            &config.channel_type,
            RobotStateKind::ParallelVelocity,
        )?);
    }
    if config
        .publish_states()
        .contains(&RobotStateKind::ParallelEffort)
    {
        effort = Some(open_parallel_publisher(
            node,
            bus_root,
            &config.channel_type,
            RobotStateKind::ParallelEffort,
        )?);
    }
    Ok(EefStatePublishers {
        position,
        velocity,
        effort,
    })
}

fn open_parallel_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
    state_kind: RobotStateKind,
) -> Result<ParallelPublisher, Box<dyn Error>> {
    let topic: ServiceName =
        channel_state_service_name(bus_root, channel_type, state_kind.topic_suffix())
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

fn open_parallel_position_subscriber(
    node: &Node<ipc::Service>,
    bus_root: &str,
    config: &EefChannelRuntime,
) -> Result<ParallelPositionSubscriber, Box<dyn Error>> {
    let topic: ServiceName = channel_command_service_name(
        bus_root,
        &config.channel_type,
        RobotCommandKind::ParallelPosition.topic_suffix(),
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
    Ok(service.subscriber_builder().create()?)
}

fn open_parallel_mit_subscriber(
    node: &Node<ipc::Service>,
    bus_root: &str,
    config: &EefChannelRuntime,
) -> Result<ParallelMitSubscriber, Box<dyn Error>> {
    let topic: ServiceName = channel_command_service_name(
        bus_root,
        &config.channel_type,
        RobotCommandKind::ParallelMit.topic_suffix(),
    )
    .as_str()
    .try_into()?;
    let service = node
        .service_builder(&topic)
        .publish_subscribe::<ParallelMitCommand2>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn submit_eef_command(
    runtime: &tokio::runtime::Runtime,
    client: &AirbotPlayClient,
    mounted: &MountedEefType,
    command: &SingleEefCommand,
) -> Result<(), Box<dyn Error>> {
    match mounted {
        MountedEefType::E2B => {
            runtime.block_on(async { client.submit_e2_command(command).await })?;
        }
        MountedEefType::G2 => {
            runtime.block_on(async { client.submit_g2_command(command).await })?;
        }
        MountedEefType::G2t => {
            runtime.block_on(async { client.submit_g2t_mit_command(command).await })?;
        }
        _ => {}
    }
    Ok(())
}

fn set_identify_led(
    runtime: &tokio::runtime::Runtime,
    client: &AirbotPlayClient,
    enabled: bool,
) -> Result<(), Box<dyn Error>> {
    let frames =
        PlayLedProtocol::new(0x00).generate_led_effect(if enabled { 0x22 } else { 0x1F })?;
    runtime.block_on(async {
        client
            .worker()
            .send_frames(CanTxPriority::Lifecycle, frames)
            .await
    })?;
    Ok(())
}

fn identifying_g2_command(
    defaults: &ChannelCommandDefaults,
    started_at: std::time::Instant,
) -> SingleEefCommand {
    let elapsed = started_at.elapsed().as_secs_f64();
    let phase = elapsed.rem_euclid(2.0);
    let position = if phase < 1.0 {
        0.07 * phase
    } else {
        0.07 * (2.0 - phase)
    };
    SingleEefCommand {
        position,
        velocity: 0.0,
        effort: 0.0,
        mit_kp: defaults.parallel_mit_kp.first().copied().unwrap_or(0.0),
        mit_kd: defaults.parallel_mit_kd.first().copied().unwrap_or(0.0),
        current_threshold: 0.0,
    }
}

impl EefChannelRuntime {
    fn publish_states(&self) -> Vec<RobotStateKind> {
        vec![
            RobotStateKind::ParallelPosition,
            RobotStateKind::ParallelVelocity,
            RobotStateKind::ParallelEffort,
        ]
    }
}

fn resolve_arm_following_gains(
    from_config: &ChannelCommandDefaults,
) -> ([f64; ARM_DOF], [f64; ARM_DOF]) {
    let mut kp = DEFAULT_FOLLOWING_KP;
    let mut kd = DEFAULT_FOLLOWING_KD;
    if !from_config.joint_mit_kp.is_empty() {
        for (index, value) in from_config.joint_mit_kp.iter().enumerate().take(ARM_DOF) {
            kp[index] = *value;
        }
    }
    if !from_config.joint_mit_kd.is_empty() {
        for (index, value) in from_config.joint_mit_kd.iter().enumerate().take(ARM_DOF) {
            kd[index] = *value;
        }
    }
    (kp, kd)
}

fn merged_arm_command_defaults(from_config: &ChannelCommandDefaults) -> ChannelCommandDefaults {
    let (kp, kd) = resolve_arm_following_gains(from_config);
    ChannelCommandDefaults {
        joint_mit_kp: kp.to_vec(),
        joint_mit_kd: kd.to_vec(),
        ..ChannelCommandDefaults::default()
    }
}

fn merged_eef_command_defaults(
    mounted: &MountedEefType,
    from_config: &ChannelCommandDefaults,
) -> ChannelCommandDefaults {
    let driver = default_mit_gains_for(mounted);
    let (default_pvt_velocity, default_pvt_current_threshold) = match mounted {
        MountedEefType::G2 => (g2::DEFAULT_PVT_VELOCITY, g2::DEFAULT_PVT_CURRENT_THRESHOLD),
        _ => (
            g2t::DEFAULT_PVT_VELOCITY,
            g2t::DEFAULT_PVT_CURRENT_THRESHOLD,
        ),
    };
    ChannelCommandDefaults {
        joint_mit_kp: from_config.joint_mit_kp.clone(),
        joint_mit_kd: from_config.joint_mit_kd.clone(),
        parallel_mit_kp: if from_config.parallel_mit_kp.is_empty() {
            vec![driver.kp]
        } else {
            from_config.parallel_mit_kp.clone()
        },
        parallel_mit_kd: if from_config.parallel_mit_kd.is_empty() {
            vec![driver.kd]
        } else {
            from_config.parallel_mit_kd.clone()
        },
        parallel_control_mode: from_config.parallel_control_mode,
        parallel_pvt_velocity: if from_config.parallel_pvt_velocity.is_empty() {
            vec![default_pvt_velocity]
        } else {
            from_config.parallel_pvt_velocity.clone()
        },
        parallel_pvt_current_threshold: if from_config.parallel_pvt_current_threshold.is_empty() {
            vec![default_pvt_current_threshold]
        } else {
            from_config.parallel_pvt_current_threshold.clone()
        },
    }
}

fn g2t_command_mode_from_config(mode: &ParallelControlMode) -> G2tCommandMode {
    match mode {
        ParallelControlMode::Pvt => G2tCommandMode::Pvt,
        ParallelControlMode::Mit => G2tCommandMode::Mit,
    }
}

fn g2_command_mode_from_config(mode: &ParallelControlMode) -> G2CommandMode {
    match mode {
        ParallelControlMode::Pvt => G2CommandMode::Pvt,
        ParallelControlMode::Mit => G2CommandMode::Mit,
    }
}

fn parallel_pvt_params(config: &EefChannelRuntime) -> (f64, f64) {
    let (default_velocity, default_current_threshold) = match config.mounted {
        MountedEefType::G2 => (g2::DEFAULT_PVT_VELOCITY, g2::DEFAULT_PVT_CURRENT_THRESHOLD),
        _ => (
            g2t::DEFAULT_PVT_VELOCITY,
            g2t::DEFAULT_PVT_CURRENT_THRESHOLD,
        ),
    };
    (
        config
            .command_defaults
            .parallel_pvt_velocity
            .first()
            .copied()
            .unwrap_or(default_velocity),
        config
            .command_defaults
            .parallel_pvt_current_threshold
            .first()
            .copied()
            .unwrap_or(default_current_threshold),
    )
}

fn mounted_eef_channel_label(mounted: &MountedEefType) -> Option<&'static str> {
    match mounted {
        MountedEefType::E2B => Some("e2"),
        MountedEefType::G2 => Some("g2"),
        MountedEefType::G2t => Some("g2t"),
        MountedEefType::Gt => Some("gt"),
        MountedEefType::None | MountedEefType::Other(_) => None,
    }
}

fn arm_direct_joint_compatibility() -> DirectJointCompatibility {
    let mut can_lead = vec![DirectJointCompatibilityPeer {
        driver: DRIVER_NAME.into(),
        channel_type: "arm".into(),
    }];
    let mut can_follow = vec![
        DirectJointCompatibilityPeer {
            driver: DRIVER_NAME.into(),
            channel_type: "arm".into(),
        },
        DirectJointCompatibilityPeer {
            driver: "airbot-replay".into(),
            channel_type: "arm".into(),
        },
    ];
    can_lead.extend(rollio_device_cmd_core::airbot_arm_peers_for_cmd());
    can_follow.extend(rollio_device_cmd_core::airbot_arm_peers_for_cmd());
    DirectJointCompatibility {
        can_lead,
        can_follow,
    }
}

fn mounted_eef_channel(
    mounted: Option<&MountedEefType>,
) -> Option<(String, ChannelCommandDefaults)> {
    let mounted = mounted?;
    let channel_type = mounted_eef_channel_label(mounted)?;
    Some((
        channel_type.to_owned(),
        merged_eef_command_defaults(mounted, &ChannelCommandDefaults::default()),
    ))
}

fn unix_timestamp_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}

/// Convert the upstream `timestamp_micros` (UNIX-epoch microseconds, set
/// at sensor-feedback receipt time inside `airbot_play_rust`) into the
/// `u64` field that Rollio's iceoryx2 message types expect.
///
/// On the rare path where the upstream runtime returns a 0 timestamp
/// (motor snapshot captured before the system clock was set), fall back
/// to the current wall clock so subscribers don't see a 1970-epoch value.
/// The `min(u64::MAX)` saturating cast is purely defensive — `u64` of
/// microseconds covers ~584,554 years from epoch.
fn feedback_timestamp_us(timestamp_micros: u128) -> u64 {
    if timestamp_micros == 0 {
        return unix_timestamp_us();
    }
    timestamp_micros.min(u128::from(u64::MAX)) as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arm_direct_joint_compatibility_accepts_replay_leaders() {
        let compatibility = arm_direct_joint_compatibility();

        assert!(compatibility
            .can_follow
            .iter()
            .any(|peer| { peer.driver == "airbot-replay" && peer.channel_type == "arm" }));
    }

    #[test]
    fn runtime_config_accepts_sn_without_interface() {
        let args = RunArgs {
            config: None,
            config_inline: Some(
                r#"
name = "airbot_play"
driver = "airbot-play"
id = "SN_A"
bus_root = "airbot_play"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "disabled"
dof = 6
publish_states = ["joint_position"]
supported_commands = ["joint-position"]
"#
                .into(),
            ),
            dry_run: true,
        };

        let config = load_runtime_config(&args).expect("SN-only config should load");
        assert_eq!(config.id, "SN_A");
    }

    #[test]
    fn runtime_config_ignores_legacy_can_interface() {
        let args = RunArgs {
            config: None,
            config_inline: Some(
                r#"
name = "airbot_play"
driver = "airbot-play"
id = "SN_A"
bus_root = "airbot_play"
can_interface = "can99"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "disabled"
dof = 6
publish_states = ["joint_position"]
supported_commands = ["joint-position"]
"#
                .into(),
            ),
            dry_run: true,
        };

        let config = load_runtime_config(&args)
            .expect("legacy can_interface must remain accepted and ignored");
        assert_eq!(config.id, "SN_A");
    }

    #[test]
    fn interface_selection_requires_one_exact_sn_match() {
        let matches = vec![
            ("can0".to_owned(), "SN_A".to_owned()),
            ("can1".to_owned(), "SN_B".to_owned()),
        ];
        assert_eq!(
            select_interface_for_sn(" SN_B ", &matches).expect("SN_B has one match"),
            "can1"
        );

        let missing =
            select_interface_for_sn("SN_C", &matches).expect_err("an absent SN must fail closed");
        assert!(missing.contains("no CAN interface"));

        let duplicate = vec![
            ("can0".to_owned(), "SN_A".to_owned()),
            ("can2".to_owned(), "SN_A".to_owned()),
        ];
        let ambiguous = select_interface_for_sn("SN_A", &duplicate)
            .expect_err("duplicate SNs must fail closed");
        assert!(ambiguous.contains("multiple CAN interfaces"));
    }

    #[test]
    fn query_metadata_omits_transient_can_interface() {
        let mut device = DeviceQueryDevice {
            id: "SN_A".into(),
            device_class: DRIVER_NAME.into(),
            device_label: "AIRBOT Play".into(),
            default_device_name: Some("airbot_play".into()),
            optional_info: Default::default(),
            channels: Vec::new(),
        };

        populate_airbot_optional_info(&mut device, Some(&MountedEefType::E2B));

        assert_eq!(
            device
                .optional_info
                .get("transport")
                .and_then(|value| value.as_str()),
            Some("can")
        );
        assert_eq!(
            device
                .optional_info
                .get("end_effector")
                .and_then(|value| value.as_str()),
            Some("E2B")
        );
        assert!(!device.optional_info.contains_key("interface"));
    }

    #[test]
    fn feedback_timestamp_us_passes_through_microseconds() {
        // After the upstream switch to microseconds, no scaling is needed.
        assert_eq!(
            feedback_timestamp_us(1_700_000_000_123_456),
            1_700_000_000_123_456
        );
    }

    #[test]
    fn feedback_timestamp_us_falls_back_when_upstream_value_is_zero() {
        let before_us = unix_timestamp_us();
        let result = feedback_timestamp_us(0);
        let after_us = unix_timestamp_us();
        assert!(
            result >= before_us && result <= after_us,
            "fallback should come from the current wall clock; got {result} not in [{before_us}, {after_us}]"
        );
    }

    #[test]
    fn feedback_timestamp_us_saturates_on_extreme_inputs() {
        // u128 inputs larger than u64::MAX saturate instead of wrapping.
        // `u64::MAX` microseconds is ~584,554 years from epoch, so this is
        // purely defensive.
        let result = feedback_timestamp_us(u128::MAX);
        assert_eq!(result, u64::MAX);
    }

    #[test]
    fn merged_arm_command_defaults_use_driver_constants_when_toml_empty() {
        let merged = merged_arm_command_defaults(&ChannelCommandDefaults::default());
        assert_eq!(
            merged.joint_mit_kp,
            DEFAULT_FOLLOWING_KP.to_vec(),
            "empty joint_mit_kp should fall back to driver defaults"
        );
        assert_eq!(
            merged.joint_mit_kd,
            DEFAULT_FOLLOWING_KD.to_vec(),
            "empty joint_mit_kd should fall back to driver defaults"
        );
    }

    #[test]
    fn merged_arm_command_defaults_keep_toml_override() {
        let from_toml = ChannelCommandDefaults {
            joint_mit_kp: vec![50.0, 50.0, 50.0, 10.0, 10.0, 10.0],
            joint_mit_kd: vec![2.0, 2.0, 2.0, 0.5, 0.5, 0.5],
            ..ChannelCommandDefaults::default()
        };
        let merged = merged_arm_command_defaults(&from_toml);
        assert_eq!(merged.joint_mit_kp, from_toml.joint_mit_kp);
        assert_eq!(merged.joint_mit_kd, from_toml.joint_mit_kd);
    }

    #[test]
    fn merged_eef_command_defaults_use_driver_constants_when_toml_empty() {
        use airbot_play_rust::eef::{g2, g2t, gt};

        let g2t_defaults =
            merged_eef_command_defaults(&MountedEefType::G2t, &ChannelCommandDefaults::default());
        assert_eq!(g2t_defaults.parallel_mit_kp, vec![g2t::DEFAULT_MIT_KP]);
        assert_eq!(g2t_defaults.parallel_mit_kd, vec![g2t::DEFAULT_MIT_KD]);

        let g2_defaults =
            merged_eef_command_defaults(&MountedEefType::G2, &ChannelCommandDefaults::default());
        assert_eq!(g2_defaults.parallel_mit_kp, vec![g2::DEFAULT_MIT_KP]);
        assert_eq!(
            g2_defaults.parallel_pvt_velocity,
            vec![g2::DEFAULT_PVT_VELOCITY]
        );
        assert_eq!(
            g2_defaults.parallel_pvt_current_threshold,
            vec![g2::DEFAULT_PVT_CURRENT_THRESHOLD]
        );

        let gt_defaults =
            merged_eef_command_defaults(&MountedEefType::Gt, &ChannelCommandDefaults::default());
        assert_eq!(gt_defaults.parallel_mit_kp, vec![gt::DEFAULT_MIT_KP]);
    }

    #[test]
    fn merged_eef_command_defaults_keep_toml_override() {
        let from_toml = ChannelCommandDefaults {
            parallel_mit_kp: vec![0.25],
            parallel_mit_kd: vec![0.03],
            ..ChannelCommandDefaults::default()
        };
        let merged = merged_eef_command_defaults(&MountedEefType::G2t, &from_toml);
        assert_eq!(merged.parallel_mit_kp, vec![0.25]);
        assert_eq!(merged.parallel_mit_kd, vec![0.03]);
    }

    #[test]
    fn mounted_eef_channel_defaults_match_driver_constants() {
        use airbot_play_rust::eef::g2t;

        let (_, defaults) = mounted_eef_channel(Some(&MountedEefType::G2t)).expect("g2t channel");
        assert_eq!(defaults.parallel_mit_kp, vec![g2t::DEFAULT_MIT_KP]);
        assert_eq!(defaults.parallel_mit_kd, vec![g2t::DEFAULT_MIT_KD]);
    }

    #[test]
    fn parallel_control_mode_maps_to_g2_runtime_mode() {
        assert_eq!(
            g2_command_mode_from_config(&ParallelControlMode::Pvt),
            G2CommandMode::Pvt
        );
        assert_eq!(
            g2_command_mode_from_config(&ParallelControlMode::Mit),
            G2CommandMode::Mit
        );
    }
}
