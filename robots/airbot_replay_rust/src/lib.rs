use airbot_play_rust::arm::{ARM_DOF, PLAY_ARM_JOINT_POSITION_MAX, PLAY_ARM_JOINT_POSITION_MIN};
use airbot_play_rust::model::{
    KinematicsDynamicsBackend, ModelBackendKind, ModelError, ModelRegistry, MountedEefType,
};
use airbot_play_rust::replay::{
    active_encoder_ids, is_replay_product_serial, ReplayDiscoveredInstance, ReplaySnapshot,
};
use rollio_types::config::{
    BinaryDeviceConfig, ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceType,
    DirectJointCompatibility, DirectJointCompatibilityPeer, MotionLimits, RobotMode,
    RobotStateKind, StateValueLimitsEntry,
};
use std::error::Error;
use std::sync::Arc;

pub const DRIVER_NAME: &str = "airbot-replay";
pub const DEFAULT_CONTROL_FREQUENCY_HZ: f64 = 250.0;
pub const E2_METERS_PER_RADIAN: f64 = 0.027;

const ARM_EE_POSE_MIN: [f64; 7] = [-0.6, -0.6, -0.1, -1.0, -1.0, -1.0, -1.0];
const ARM_EE_POSE_MAX: [f64; 7] = [0.6, 0.6, 0.7, 1.0, 1.0, 1.0, 1.0];
const E2_POSITION_MIN: f64 = 0.0;
const E2_POSITION_MAX: f64 = 0.07;

#[derive(Clone, Debug)]
pub struct ReplayChannelRuntime {
    pub channel_type: String,
    pub mode: RobotMode,
    pub publish_states: Vec<RobotStateKind>,
}

#[derive(Clone, Debug)]
pub struct RuntimeConfig {
    pub bus_root: String,
    pub id: String,
    pub control_frequency_hz: f64,
    pub arm: Option<ReplayChannelRuntime>,
    pub e2: Option<ReplayChannelRuntime>,
}

impl RuntimeConfig {
    pub fn active_encoder_ids(&self) -> Vec<u8> {
        active_encoder_ids(
            self.arm
                .as_ref()
                .is_some_and(|channel| is_active_replay_mode(channel.mode)),
            self.e2
                .as_ref()
                .is_some_and(|channel| is_active_replay_mode(channel.mode)),
        )
    }
}

/// Replay keeps sampling and publishing in both steady free-drive and the
/// transient setup identify mode. Identifying changes only the logical mode;
/// the read-only hardware behavior remains identical to free-drive.
pub fn is_active_replay_mode(mode: RobotMode) -> bool {
    matches!(mode, RobotMode::FreeDrive | RobotMode::Identifying)
}

pub fn select_interface_for_sn(id: &str, matches: &[(String, String)]) -> Result<String, String> {
    let id = id.trim();
    if !is_replay_product_serial(id) {
        return Err("AIRBOT Replay device SN must be a full PB* product serial".into());
    }
    let interfaces = matches
        .iter()
        .filter(|(_, product_sn)| product_sn.trim() == id)
        .map(|(interface, _)| interface.as_str())
        .collect::<Vec<_>>();
    match interfaces.as_slice() {
        [] => Err(format!("no CAN interface reported AIRBOT Replay SN {id}")),
        [interface] => Ok((*interface).to_owned()),
        _ => Err(format!(
            "multiple CAN interfaces reported AIRBOT Replay SN {id}: {}",
            interfaces.join(", ")
        )),
    }
}

pub fn build_query_device(instance: &ReplayDiscoveredInstance) -> DeviceQueryDevice {
    let arm = DeviceQueryChannel {
        channel_type: "arm".into(),
        kind: DeviceType::Robot,
        available: true,
        channel_label: Some("AIRBOT Replay arm".into()),
        default_name: Some("airbot_replay_arm".into()),
        modes: vec!["free-drive".into(), "identifying".into(), "disabled".into()],
        profiles: Vec::new(),
        supported_states: vec![
            RobotStateKind::JointPosition,
            RobotStateKind::EndEffectorPose,
        ],
        supported_commands: Vec::new(),
        supports_fk: true,
        supports_ik: false,
        dof: Some(ARM_DOF as u32),
        default_control_frequency_hz: Some(DEFAULT_CONTROL_FREQUENCY_HZ),
        direct_joint_compatibility: DirectJointCompatibility {
            can_lead: vec![DirectJointCompatibilityPeer {
                driver: "airbot-play".into(),
                channel_type: "arm".into(),
            }],
            can_follow: Vec::new(),
        },
        defaults: ChannelCommandDefaults::default(),
        value_limits: vec![
            StateValueLimitsEntry::new(
                RobotStateKind::JointPosition,
                PLAY_ARM_JOINT_POSITION_MIN.to_vec(),
                PLAY_ARM_JOINT_POSITION_MAX.to_vec(),
            ),
            StateValueLimitsEntry::new(
                RobotStateKind::EndEffectorPose,
                ARM_EE_POSE_MIN.to_vec(),
                ARM_EE_POSE_MAX.to_vec(),
            ),
        ],
        motion_limits: MotionLimits::default(),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: Default::default(),
        optional_info: Default::default(),
    };
    let e2 = DeviceQueryChannel {
        channel_type: "e2".into(),
        kind: DeviceType::Robot,
        available: true,
        channel_label: Some("AIRBOT Replay E2".into()),
        default_name: Some("airbot_replay_e2".into()),
        modes: vec!["free-drive".into(), "identifying".into(), "disabled".into()],
        profiles: Vec::new(),
        supported_states: vec![RobotStateKind::ParallelPosition],
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: Some(1),
        default_control_frequency_hz: Some(DEFAULT_CONTROL_FREQUENCY_HZ),
        direct_joint_compatibility: DirectJointCompatibility::default(),
        defaults: ChannelCommandDefaults::default(),
        value_limits: vec![StateValueLimitsEntry::uniform(
            RobotStateKind::ParallelPosition,
            E2_POSITION_MIN,
            E2_POSITION_MAX,
            1,
        )],
        motion_limits: MotionLimits::default(),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: Default::default(),
        optional_info: Default::default(),
    };

    let mut device = DeviceQueryDevice {
        id: instance.product_sn.clone(),
        device_class: DRIVER_NAME.into(),
        device_label: "AIRBOT Replay".into(),
        default_device_name: Some("airbot_replay".into()),
        optional_info: Default::default(),
        channels: vec![arm, e2],
    };
    device
        .optional_info
        .insert("transport".into(), "can".into());
    device
        .optional_info
        .insert("product_sn".into(), instance.product_sn.clone().into());
    if let Some(board_id) = instance.board_id {
        device
            .optional_info
            .insert("board_id".into(), i64::from(board_id).into());
    }
    if let Some(firmware_version) = &instance.firmware_version {
        device
            .optional_info
            .insert("board_firmware".into(), firmware_version.clone().into());
    }
    if let Some(pcba_sn) = &instance.pcba_sn {
        device
            .optional_info
            .insert("pcba_sn".into(), pcba_sn.clone().into());
    }
    device
}

pub fn load_runtime_config_from_str(value: &str) -> Result<RuntimeConfig, Box<dyn Error>> {
    let device = value.parse::<BinaryDeviceConfig>()?;
    build_runtime_config(device)
}

pub fn build_runtime_config(device: BinaryDeviceConfig) -> Result<RuntimeConfig, Box<dyn Error>> {
    if device.driver != DRIVER_NAME {
        return Err(format!("expected driver {DRIVER_NAME}, got {}", device.driver).into());
    }
    let id = device.id.trim().to_owned();
    if !is_replay_product_serial(&id) {
        return Err("AIRBOT Replay id must be a full PB* product serial".into());
    }

    let mut arm = None;
    let mut e2 = None;
    let mut control_frequency_hz = None;
    for channel in device.channels.iter().filter(|channel| channel.enabled) {
        if channel.kind != DeviceType::Robot {
            return Err(format!(
                "AIRBOT Replay channel {} must be kind=robot",
                channel.channel_type
            )
            .into());
        }
        let mode = channel.mode.unwrap_or(RobotMode::FreeDrive);
        if !matches!(
            mode,
            RobotMode::FreeDrive | RobotMode::Identifying | RobotMode::Disabled
        ) {
            return Err(format!(
                "AIRBOT Replay is read-only; channel {} supports only free-drive, identifying, or disabled",
                channel.channel_type
            )
            .into());
        }
        let rate = channel
            .control_frequency_hz
            .unwrap_or(DEFAULT_CONTROL_FREQUENCY_HZ);
        if !rate.is_finite() || rate <= 0.0 {
            return Err("AIRBOT Replay control_frequency_hz must be finite and positive".into());
        }
        if let Some(expected) = control_frequency_hz {
            if rate != expected {
                return Err(
                    "enabled AIRBOT Replay channels must use the same control_frequency_hz".into(),
                );
            }
        } else {
            control_frequency_hz = Some(rate);
        }

        match channel.channel_type.as_str() {
            "arm" => {
                if arm.is_some() {
                    return Err("AIRBOT Replay config contains duplicate arm channels".into());
                }
                if channel.dof.unwrap_or(ARM_DOF as u32) != ARM_DOF as u32 {
                    return Err("AIRBOT Replay arm must have dof=6".into());
                }
                arm = Some(ReplayChannelRuntime {
                    channel_type: channel.channel_type.clone(),
                    mode,
                    publish_states: if channel.publish_states.is_empty() {
                        vec![
                            RobotStateKind::JointPosition,
                            RobotStateKind::EndEffectorPose,
                        ]
                    } else {
                        channel.publish_states.clone()
                    },
                });
            }
            "e2" => {
                if e2.is_some() {
                    return Err("AIRBOT Replay config contains duplicate e2 channels".into());
                }
                if channel.dof.unwrap_or(1) != 1 {
                    return Err("AIRBOT Replay e2 must have dof=1".into());
                }
                e2 = Some(ReplayChannelRuntime {
                    channel_type: channel.channel_type.clone(),
                    mode,
                    publish_states: if channel.publish_states.is_empty() {
                        vec![RobotStateKind::ParallelPosition]
                    } else {
                        channel.publish_states.clone()
                    },
                });
            }
            other => {
                return Err(format!("unsupported AIRBOT Replay channel `{other}`").into());
            }
        }
    }
    let Some(control_frequency_hz) = control_frequency_hz else {
        return Err("AIRBOT Replay requires at least one enabled arm or e2 channel".into());
    };

    Ok(RuntimeConfig {
        bus_root: device.bus_root,
        id,
        control_frequency_hz,
        arm,
        e2,
    })
}

pub fn arm_positions_from_snapshot(snapshot: &ReplaySnapshot) -> Option<[f64; ARM_DOF]> {
    let mut positions = [0.0; ARM_DOF];
    for encoder_id in 1_u8..=ARM_DOF as u8 {
        positions[usize::from(encoder_id - 1)] = snapshot_position(snapshot, encoder_id)?;
    }
    Some(positions)
}

pub fn e2_position_from_snapshot(snapshot: &ReplaySnapshot) -> Option<f64> {
    snapshot_position(snapshot, 7).map(parallel_position_from_encoder)
}

pub fn parallel_position_from_encoder(encoder_position_rad: f64) -> f64 {
    -encoder_position_rad * E2_METERS_PER_RADIAN
}

pub fn load_replay_fk_model() -> Result<Arc<dyn KinematicsDynamicsBackend>, ModelError> {
    ModelRegistry::load(ModelBackendKind::Pinocchio, MountedEefType::E2B)
}

pub fn replay_fk_pose(
    model: &dyn KinematicsDynamicsBackend,
    positions: &[f64; ARM_DOF],
) -> Result<Vec<f64>, ModelError> {
    model
        .forward_kinematics(positions)
        .map(|pose| pose.as_vec())
}

fn snapshot_position(snapshot: &ReplaySnapshot, encoder_id: u8) -> Option<f64> {
    snapshot
        .required_encoder_ids
        .iter()
        .position(|candidate| *candidate == encoder_id)
        .and_then(|index| snapshot.positions_rad.get(index).copied())
}

#[cfg(test)]
mod tests {
    use super::*;
    use airbot_play_rust::replay::{ReplayDiscoveredInstance, ReplaySnapshot};
    use rollio_types::config::{RobotCommandKind, RobotMode, RobotStateKind};

    fn discovered_replay() -> ReplayDiscoveredInstance {
        ReplayDiscoveredInstance {
            interface: "can7".to_owned(),
            board_id: Some(42),
            firmware_version: Some("01 02 03 04".to_owned()),
            pcba_sn: Some("PCBA000000000001".to_owned()),
            product_sn: "PB11C02532000180".to_owned(),
        }
    }

    fn snapshot() -> ReplaySnapshot {
        ReplaySnapshot {
            required_encoder_ids: vec![1, 2, 3, 4, 5, 6, 7],
            positions_rad: vec![0.0, 0.1, 0.2, 0.3, 0.4, 0.5, -1.0],
            timestamp_micros: 123_456,
        }
    }

    #[test]
    fn query_advertises_exact_read_only_replay_capabilities() {
        let device = build_query_device(&discovered_replay());

        assert_eq!(device.id, "PB11C02532000180");
        assert_eq!(device.device_class, DRIVER_NAME);
        assert_eq!(device.device_label, "AIRBOT Replay");
        assert_eq!(device.default_device_name.as_deref(), Some("airbot_replay"));
        assert_eq!(device.channels.len(), 2);

        let arm = &device.channels[0];
        assert_eq!(arm.channel_type, "arm");
        assert_eq!(arm.default_name.as_deref(), Some("airbot_replay_arm"));
        assert_eq!(arm.modes, vec!["free-drive", "identifying", "disabled"]);
        assert_eq!(
            arm.supported_states,
            vec![
                RobotStateKind::JointPosition,
                RobotStateKind::EndEffectorPose,
            ]
        );
        assert!(arm.supported_commands.is_empty());
        assert!(arm.supports_fk);
        assert!(!arm.supports_ik);
        assert_eq!(arm.dof, Some(6));
        assert_eq!(arm.default_control_frequency_hz, Some(250.0));
        assert_eq!(arm.direct_joint_compatibility.can_lead.len(), 1);
        assert_eq!(
            arm.direct_joint_compatibility.can_lead[0].driver,
            "airbot-play"
        );
        assert!(arm.direct_joint_compatibility.can_follow.is_empty());

        let e2 = &device.channels[1];
        assert_eq!(e2.channel_type, "e2");
        assert_eq!(e2.default_name.as_deref(), Some("airbot_replay_e2"));
        assert_eq!(e2.modes, vec!["free-drive", "identifying", "disabled"]);
        assert_eq!(e2.supported_states, vec![RobotStateKind::ParallelPosition]);
        assert!(e2.supported_commands.is_empty());
        assert_eq!(e2.dof, Some(1));

        assert_eq!(
            device.optional_info["product_sn"].as_str(),
            Some("PB11C02532000180")
        );
        assert_eq!(
            device.optional_info["pcba_sn"].as_str(),
            Some("PCBA000000000001")
        );
        assert_eq!(
            device.optional_info["board_firmware"].as_str(),
            Some("01 02 03 04")
        );
        assert_eq!(device.optional_info["transport"].as_str(), Some("can"));
        assert!(!device.optional_info.contains_key("interface"));
    }

    #[test]
    fn runtime_config_requires_equal_enabled_channel_rates() {
        let error = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "free-drive"
dof = 6
control_frequency_hz = 250.0
publish_states = ["joint_position", "end_effector_pose"]

[[channels]]
channel_type = "e2"
kind = "robot"
mode = "free-drive"
dof = 1
control_frequency_hz = 200.0
publish_states = ["parallel_position"]
"#,
        )
        .expect_err("mismatched Replay channel rates must fail");
        assert!(error.to_string().contains("same control_frequency_hz"));
    }

    #[test]
    fn dry_run_config_loading_defaults_both_channels_to_250_hz() {
        let config = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "disabled"
dof = 6
publish_states = ["joint_position"]

[[channels]]
channel_type = "e2"
kind = "robot"
mode = "disabled"
dof = 1
publish_states = ["parallel_position"]
"#,
        )
        .expect("valid dry-run config");

        assert_eq!(config.control_frequency_hz, 250.0);
        assert_eq!(config.arm.expect("arm channel").mode, RobotMode::Disabled);
        assert_eq!(config.e2.expect("E2 channel").mode, RobotMode::Disabled);
    }

    #[test]
    fn runtime_config_accepts_identifying_for_both_channels() {
        let config = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "identifying"
dof = 6
publish_states = ["joint_position", "end_effector_pose"]

[[channels]]
channel_type = "e2"
kind = "robot"
mode = "identifying"
dof = 1
publish_states = ["parallel_position"]
"#,
        )
        .expect("identifying uses Replay free-drive behavior");

        assert_eq!(
            config.arm.as_ref().expect("arm channel").mode,
            RobotMode::Identifying
        );
        assert_eq!(
            config.e2.as_ref().expect("E2 channel").mode,
            RobotMode::Identifying
        );
        assert_eq!(config.active_encoder_ids(), vec![1, 2, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn runtime_config_rejects_command_following_and_unknown_channels() {
        let command_following = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "command-following"
dof = 6
publish_states = ["joint_position"]
"#,
        )
        .expect_err("Replay cannot follow commands");
        let command_following = command_following.to_string();
        assert!(
            command_following.contains("read-only"),
            "unexpected error: {command_following}"
        );

        let unknown = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "gripper"
kind = "robot"
mode = "free-drive"
dof = 1
publish_states = ["parallel_position"]
"#,
        )
        .expect_err("only arm and e2 are supported");
        let unknown = unknown.to_string();
        assert!(
            unknown.contains("unsupported AIRBOT Replay channel"),
            "unexpected error: {unknown}"
        );
    }

    #[test]
    fn snapshot_maps_encoders_directly_and_converts_e2_parallel_position() {
        let snapshot = snapshot();
        assert_eq!(
            arm_positions_from_snapshot(&snapshot),
            Some([0.0, 0.1, 0.2, 0.3, 0.4, 0.5])
        );
        assert_eq!(
            e2_position_from_snapshot(&snapshot),
            Some(0.027),
            "parallel_position_m = -encoder_7_rad * 0.027"
        );
        assert_eq!(parallel_position_from_encoder(-2.0), 0.054);
    }

    #[test]
    fn replay_fk_uses_e2_model_and_publishes_xyzw_pose() {
        let model = load_replay_fk_model().expect("Replay E2 FK model");
        let pose = replay_fk_pose(model.as_ref(), &[0.0; 6]).expect("zero-joint FK");
        assert_eq!(pose.len(), 7);
        assert!(pose.iter().all(|value| value.is_finite()));
        let quaternion_norm = pose[3..]
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        assert!((quaternion_norm - 1.0).abs() < 1e-9);
    }

    #[test]
    fn query_never_advertises_commands() {
        let device = build_query_device(&discovered_replay());
        assert!(device
            .channels
            .iter()
            .flat_map(|channel| &channel.supported_commands)
            .all(|kind| !matches!(
                kind,
                RobotCommandKind::JointPosition
                    | RobotCommandKind::JointMit
                    | RobotCommandKind::EndPose
                    | RobotCommandKind::ParallelPosition
                    | RobotCommandKind::ParallelMit
            )));
    }

    #[test]
    fn interface_selection_requires_one_exact_full_product_serial() {
        let matches = vec![
            ("can0".to_owned(), "PB11C02532000180".to_owned()),
            ("can1".to_owned(), "PB11C02532000181".to_owned()),
        ];
        assert_eq!(
            select_interface_for_sn(" PB11C02532000181 ", &matches)
                .expect("one exact Replay match"),
            "can1"
        );
        assert!(select_interface_for_sn("PB11C0253200018", &matches).is_err());
        assert!(select_interface_for_sn(
            "PB11C02532000180",
            &[
                ("can0".to_owned(), "PB11C02532000180".to_owned()),
                ("can2".to_owned(), "PB11C02532000180".to_owned()),
            ],
        )
        .is_err());
    }

    #[test]
    fn active_encoder_ids_follow_runtime_channel_modes() {
        let mut config = load_runtime_config_from_str(
            r#"
name = "replay"
driver = "airbot-replay"
id = "PB11C02532000180"
bus_root = "replay"

[[channels]]
channel_type = "arm"
kind = "robot"
mode = "free-drive"
dof = 6
publish_states = ["joint_position"]

[[channels]]
channel_type = "e2"
kind = "robot"
mode = "disabled"
dof = 1
publish_states = ["parallel_position"]
"#,
        )
        .expect("valid config");

        assert_eq!(config.active_encoder_ids(), vec![1, 2, 3, 4, 5, 6]);
        config.arm.as_mut().expect("arm").mode = RobotMode::Identifying;
        assert_eq!(config.active_encoder_ids(), vec![1, 2, 3, 4, 5, 6]);
        config.arm.as_mut().expect("arm").mode = RobotMode::Disabled;
        config.e2.as_mut().expect("e2").mode = RobotMode::Identifying;
        assert_eq!(config.active_encoder_ids(), vec![7]);
        config.arm.as_mut().expect("arm").mode = RobotMode::FreeDrive;
        assert_eq!(config.active_encoder_ids(), vec![1, 2, 3, 4, 5, 6, 7]);
    }
}
