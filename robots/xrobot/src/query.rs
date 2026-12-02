use rollio_types::config::{
    ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
    DirectJointCompatibility, MotionLimits, RobotStateKind,
};

use crate::{DEFAULT_RATE_HZ, DRIVER_NAME};

pub fn response(id: &str) -> DeviceQueryResponse {
    DeviceQueryResponse {
        driver: DRIVER_NAME.into(),
        devices: vec![device(id)],
    }
}

fn device(id: &str) -> DeviceQueryDevice {
    let channels = ["left", "right"]
        .into_iter()
        .map(|hand| DeviceQueryChannel {
            channel_type: format!("{hand}_controller"),
            kind: DeviceType::Robot,
            available: true,
            channel_label: Some(format!("XR {hand} controller")),
            default_name: Some(format!("xrobot_{hand}_controller")),
            modes: vec!["free-drive".into()],
            profiles: Vec::new(),
            supported_states: vec![RobotStateKind::Pose, RobotStateKind::ControllerInput],
            supported_commands: Vec::new(),
            supports_fk: false,
            supports_ik: false,
            dof: Some(6),
            default_control_frequency_hz: Some(DEFAULT_RATE_HZ),
            direct_joint_compatibility: DirectJointCompatibility::default(),
            defaults: ChannelCommandDefaults::default(),
            value_limits: Vec::new(),
            motion_limits: MotionLimits::default(),
            supported_sensor_kinds: Vec::new(),
            default_sample_rate_hz: None,
            sensor_shape_hints: Default::default(),
            optional_info: Default::default(),
        })
        .collect();
    DeviceQueryDevice {
        id: id.into(),
        device_class: DRIVER_NAME.into(),
        device_label: "XRoboToolkit controller".into(),
        default_device_name: Some("xrobot".into()),
        optional_info: Default::default(),
        channels,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn query_exposes_both_controller_channels_without_limits_or_commands() {
        let device = response("local").devices.into_iter().next().unwrap();
        assert_eq!(device.channels.len(), 2);
        for channel in device.channels {
            assert_eq!(channel.dof, Some(6));
            assert_eq!(
                channel.supported_states,
                vec![RobotStateKind::Pose, RobotStateKind::ControllerInput]
            );
            assert!(channel.supported_commands.is_empty());
            assert!(channel.value_limits.is_empty());
            assert_eq!(channel.motion_limits, MotionLimits::default());
        }
    }
}
