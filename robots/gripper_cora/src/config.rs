//! `[devices.channels.extra]` shape for gripper-cora.
//!
//! The bridge owns the DDS domain, participant and QoS now, so a channel only
//! needs its cora ROS topic and the joint name to pick out of the JointState.

use rollio_types::config::{BinaryDeviceConfig, DeviceChannelConfigV2};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error(
        "device \"{device}\" channel \"{channel}\": [devices.channels.extra].{key} is required"
    )]
    MissingChannelExtra {
        device: String,
        channel: String,
        key: &'static str,
    },
    #[error("device \"{device}\" channel \"{channel}\": [devices.channels.extra].{key} must be {expected}")]
    ChannelExtraType {
        device: String,
        channel: String,
        key: &'static str,
        expected: &'static str,
    },
}

#[derive(Debug, Clone)]
pub struct GripperChannelExtra {
    /// The cora ROS topic this channel relays (e.g.
    /// `/robot/left_gripper/joint_state`).
    pub cora_topic: String,
    /// Name of the joint to pick out of the JointState `name[]` array.
    pub joint_name: String,
}

impl GripperChannelExtra {
    pub fn parse(
        device: &BinaryDeviceConfig,
        channel: &DeviceChannelConfigV2,
    ) -> Result<Self, ConfigError> {
        let cora_topic = Self::required_string(device, channel, "cora_topic")?;
        let joint_name = Self::required_string(device, channel, "joint_name")?;
        Ok(Self {
            cora_topic,
            joint_name,
        })
    }

    fn required_string(
        device: &BinaryDeviceConfig,
        channel: &DeviceChannelConfigV2,
        key: &'static str,
    ) -> Result<String, ConfigError> {
        match channel.extra.get(key) {
            Some(toml::Value::String(s)) if !s.is_empty() => Ok(s.clone()),
            Some(toml::Value::String(_)) => Err(ConfigError::ChannelExtraType {
                device: device.name.clone(),
                channel: channel.channel_type.clone(),
                key,
                expected: "non-empty string",
            }),
            Some(_) => Err(ConfigError::ChannelExtraType {
                device: device.name.clone(),
                channel: channel.channel_type.clone(),
                key,
                expected: "string",
            }),
            None => Err(ConfigError::MissingChannelExtra {
                device: device.name.clone(),
                channel: channel.channel_type.clone(),
                key,
            }),
        }
    }
}
