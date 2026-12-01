use clap::{Args, Parser, Subcommand};
use rollio_device_cmd::config::DRIVER_NAME;
use rollio_device_cmd::runtime;
use rollio_device_cmd_core::SupportedChannelType;
use rollio_types::config::{
    BinaryDeviceConfig, ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice,
    DeviceQueryResponse, DeviceType, DirectJointCompatibility, MotionLimits, RobotStateKind,
};
use serde_json::json;
use std::error::Error;
use std::path::PathBuf;

const VIRTUAL_DEVICE_ID: &str = "virtual";

#[derive(Debug, Parser)]
#[command(name = "rollio-device-cmd")]
#[command(about = "Virtual cmd device — bridges remote algorithm to rollio bus via WebSocket")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Probe(ProbeArgs),
    Validate(ValidateArgs),
    Query(QueryArgs),
    Run(RunArgs),
}

#[derive(Debug, Clone, Args)]
struct ProbeArgs {
    #[arg(long)]
    json: bool,
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
}

#[derive(Debug, Clone, Args)]
struct ValidateArgs {
    id: String,
    #[arg(long = "channel-type")]
    channel_types: Vec<String>,
    #[arg(long)]
    json: bool,
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
}

#[derive(Debug, Clone, Args)]
struct QueryArgs {
    id: String,
    #[arg(long)]
    json: bool,
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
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

fn main() -> Result<(), Box<dyn Error>> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let cli = Cli::parse();
    match cli.command {
        Command::Probe(args) => run_probe(args),
        Command::Validate(args) => run_validate(args),
        Command::Query(args) => run_query(args),
        Command::Run(args) => run_device(args),
    }
}

fn run_probe(args: ProbeArgs) -> Result<(), Box<dyn Error>> {
    // The cmd device is fully virtual — always advertise exactly one instance.
    let ids = vec![VIRTUAL_DEVICE_ID.to_string()];
    if args.json {
        println!("{}", serde_json::to_string_pretty(&ids)?);
    } else {
        for id in ids {
            println!("{id}");
        }
    }
    Ok(())
}

fn run_validate(args: ValidateArgs) -> Result<(), Box<dyn Error>> {
    // The cmd device is fully virtual — any id chosen by the operator is valid.
    let valid = !args.id.trim().is_empty();
    let report = json!({
        "valid": valid,
        "id": args.id,
        "channel_types": args.channel_types,
    });
    if args.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else if valid {
        println!("{} is valid", args.id);
    } else {
        println!("{} is invalid", args.id);
    }
    if valid {
        Ok(())
    } else {
        Err("cmd validate failed: empty id".into())
    }
}

fn run_query(args: QueryArgs) -> Result<(), Box<dyn Error>> {
    if args.id.trim().is_empty() {
        return Err("cmd query failed: empty id".into());
    }
    // When the controller calls us it passes `--config-inline <device toml>`
    // so we can echo each user-configured channel back with synthesized
    // value_limits. Fallback (manual invocation): one generic "arm" channel.
    let device_config =
        load_optional_config(args.config.as_deref(), args.config_inline.as_deref())?;
    let channels = if let Some(cfg) = &device_config {
        cfg.channels
            .iter()
            .filter(|c| c.enabled && c.kind == DeviceType::Robot)
            .map(query_channel_from_config)
            .collect()
    } else {
        vec![generic_arm_channel()]
    };
    let device = DeviceQueryDevice {
        id: args.id.clone(),
        device_class: "cmd-virtual".into(),
        device_label: "Remote Policy Cmd Device".into(),
        default_device_name: Some("policy_cmd".into()),
        optional_info: Default::default(),
        channels,
    };
    let response = DeviceQueryResponse {
        driver: DRIVER_NAME.into(),
        devices: vec![device],
    };
    if args.json {
        println!("{}", serde_json::to_string_pretty(&response)?);
    } else {
        println!("driver: {}", response.driver);
        for d in &response.devices {
            println!("  device {} ({})", d.id, d.device_label);
        }
    }
    Ok(())
}

/// Build the query channel response for a single configured channel,
/// synthesizing ±π joint limits / ±5m end-effector limits etc.
fn query_channel_from_config(
    channel: &rollio_types::config::DeviceChannelConfigV2,
) -> DeviceQueryChannel {
    use rollio_types::config::StateValueLimitsEntry;
    let dof = channel.dof.unwrap_or(6);
    let value_limits = channel
        .publish_states
        .iter()
        .map(|state| {
            let (min, max) = state_kind_default_limits(*state, dof);
            StateValueLimitsEntry {
                state_kind: *state,
                min,
                max,
            }
        })
        .collect();
    DeviceQueryChannel {
        channel_type: channel.channel_type.clone(),
        kind: DeviceType::Robot,
        available: true,
        channel_label: channel.channel_label.clone(),
        default_name: channel.name.clone(),
        modes: vec!["command-following".into(), "disabled".into()],
        profiles: Vec::new(),
        supported_states: channel.publish_states.clone(),
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: Some(dof),
        default_control_frequency_hz: channel.control_frequency_hz,
        direct_joint_compatibility: SupportedChannelType::parse(&channel.channel_type)
            .map(SupportedChannelType::direct_joint_compatibility)
            .unwrap_or_default(),
        defaults: ChannelCommandDefaults::default(),
        value_limits,
        motion_limits: channel_default_motion_limits(dof, &channel.publish_states),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: Default::default(),
        optional_info: Default::default(),
    }
}

fn state_kind_default_limits(state: RobotStateKind, dof: u32) -> (Vec<f64>, Vec<f64>) {
    rollio_device_cmd_core::state_kind::state_kind_default_limits(state, dof)
}

fn channel_default_motion_limits(dof: u32, states: &[RobotStateKind]) -> MotionLimits {
    rollio_device_cmd_core::state_kind::channel_default_motion_limits(dof, states)
}

fn generic_arm_channel() -> DeviceQueryChannel {
    DeviceQueryChannel {
        channel_type: "arm".into(),
        kind: DeviceType::Robot,
        available: true,
        channel_label: Some("Remote-driven arm".into()),
        default_name: Some("policy_cmd".into()),
        modes: vec!["command-following".into(), "disabled".into()],
        profiles: Vec::new(),
        supported_states: vec![
            RobotStateKind::JointPosition,
            RobotStateKind::EndEffectorPose,
            RobotStateKind::ParallelPosition,
        ],
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: Some(6),
        default_control_frequency_hz: Some(10.0),
        direct_joint_compatibility: DirectJointCompatibility::default(),
        defaults: ChannelCommandDefaults::default(),
        value_limits: Vec::new(),
        motion_limits: channel_default_motion_limits(
            6,
            &[
                RobotStateKind::JointPosition,
                RobotStateKind::EndEffectorPose,
                RobotStateKind::ParallelPosition,
            ],
        ),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: Default::default(),
        optional_info: Default::default(),
    }
}

fn run_device(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device_config(&args)?;
    if args.dry_run {
        return Ok(());
    }
    runtime::run(device)
}

fn load_optional_config(
    config_path: Option<&std::path::Path>,
    config_inline: Option<&str>,
) -> Result<Option<BinaryDeviceConfig>, Box<dyn Error>> {
    if let Some(path) = config_path {
        return Ok(Some(BinaryDeviceConfig::from_file(path)?));
    }
    if let Some(inline) = config_inline {
        if !inline.trim().is_empty() {
            return Ok(Some(inline.parse::<BinaryDeviceConfig>()?));
        }
    }
    Ok(None)
}

fn load_device_config(args: &RunArgs) -> Result<BinaryDeviceConfig, Box<dyn Error>> {
    let device = if let Some(config_path) = &args.config {
        BinaryDeviceConfig::from_file(config_path)?
    } else if let Some(config_inline) = &args.config_inline {
        config_inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    if device.driver != DRIVER_NAME {
        return Err(format!(
            "device \"{}\" uses driver \"{}\", expected {DRIVER_NAME}",
            device.name, device.driver
        )
        .into());
    }
    Ok(device)
}
