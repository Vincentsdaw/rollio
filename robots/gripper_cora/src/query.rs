//! `query --json <id>` reports the gripper-cora capability: kind=Robot,
//! dof=1, supported_states=["joint_position","joint_velocity","joint_effort"].
//! The actual `publish_states` per-channel is chosen by the user in
//! `config.toml`; this query response just advertises what the driver can do.

use rollio_types::config::{
    ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
    DirectJointCompatibility, MotionLimits, RobotStateKind, StateValueLimitsEntry,
};

use crate::{descriptor, driver_name};

pub const DEFAULT_CHANNEL_TYPE: &str = "gripper";
const DOF: u32 = 1;

pub fn run(id: &str, json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let default_name = descriptor::name_from_id(id);
    let cora_topic = descriptor::topic_from_id(id);

    let value_limits = vec![
        StateValueLimitsEntry::symmetric(RobotStateKind::JointPosition, 0.1, 1),
        StateValueLimitsEntry::symmetric(RobotStateKind::JointVelocity, 1.0, 1),
        StateValueLimitsEntry::symmetric(RobotStateKind::JointEffort, 10.0, 1),
    ];

    let mut channel_extra = toml::Table::new();
    channel_extra.insert("cora_topic".to_string(), toml::Value::String(cora_topic));
    // joint_name must match a name inside the publisher's JointState.names[]
    // at runtime. The cora gripper publisher uses `encoder_left`/`encoder_right`
    // as the joint name regardless of the topic path; map left/right grippers
    // to those values so the wizard-generated config works out of the box.
    // Operator can still override via TOML for non-standard setups.
    let joint_name_default = default_joint_name(&default_name);
    channel_extra.insert(
        "joint_name".to_string(),
        toml::Value::String(joint_name_default),
    );

    let channel = DeviceQueryChannel {
        channel_type: DEFAULT_CHANNEL_TYPE.to_string(),
        kind: DeviceType::Robot,
        available: true,
        channel_label: Some("Cora JointState gripper (dof=1)".to_string()),
        default_name: Some(DEFAULT_CHANNEL_TYPE.to_string()),
        modes: vec!["free-drive".to_string(), "disabled".to_string()],
        profiles: Vec::new(),
        supported_states: vec![
            RobotStateKind::JointPosition,
            RobotStateKind::JointVelocity,
            RobotStateKind::JointEffort,
        ],
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: Some(DOF),
        default_control_frequency_hz: None,
        direct_joint_compatibility: DirectJointCompatibility::default(),
        defaults: ChannelCommandDefaults::default(),
        value_limits,
        // dof=1 joint gripper: rad/s, rad/s^2, rad/s^3, rad tracking error.
        motion_limits: MotionLimits::uniform(DOF as usize, 1.0, 10.0, 100.0, 0.05),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: Default::default(),
        optional_info: channel_extra,
    };
    // The bridge owns domain / participant / QoS now, so the device carries no
    // cora_* connection config.
    let device_optional_info = toml::Table::new();

    let device = DeviceQueryDevice {
        id: id.to_string(),
        device_class: "robot".to_string(),
        device_label: "Cora JointState gripper passthrough".to_string(),
        default_device_name: Some(default_name.clone()),
        optional_info: device_optional_info,
        channels: vec![channel],
    };
    let response = DeviceQueryResponse {
        driver: driver_name().to_string(),
        devices: vec![device],
    };
    if json {
        println!("{}", serde_json::to_string_pretty(&response)?);
    } else {
        println!(
            "{}: device id={} name={} class=robot channel_type={} kind=robot dof={} supported_states=[joint_position, joint_velocity, joint_effort]",
            driver_name(),
            id,
            default_name,
            DEFAULT_CHANNEL_TYPE,
            DOF,
        );
    }
    Ok(())
}

/// Map a discovered gripper device name to the joint name the cora
/// publisher places inside `JointState.names[]`. The convention used by
/// the airbot stack is `encoder_left` / `encoder_right`; anything else
/// falls back to the device name so non-standard publishers still
/// generate a non-empty default the operator can edit.
fn default_joint_name(device_name: &str) -> String {
    let lower = device_name.to_ascii_lowercase();
    if lower.contains("left") {
        "encoder_left".to_string()
    } else if lower.contains("right") {
        "encoder_right".to_string()
    } else {
        device_name.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::default_joint_name;

    #[test]
    fn maps_left_and_right_grippers_to_encoder_names() {
        assert_eq!(default_joint_name("left_gripper"), "encoder_left");
        assert_eq!(default_joint_name("right_gripper"), "encoder_right");
        assert_eq!(default_joint_name("Left_Gripper"), "encoder_left");
    }

    #[test]
    fn unknown_names_fall_back_to_device_name() {
        assert_eq!(default_joint_name("gripper"), "gripper");
        assert_eq!(default_joint_name("custom_grip"), "custom_grip");
    }
}
