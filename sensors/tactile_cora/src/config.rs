//! `[devices.channels.extra]` shape for tactile-cora.
//!
//! The bridge owns the DDS domain, participant and QoS now, so a channel only
//! needs to name its cora ROS topic. The tactile layout is fixed at the Phase 1
//! 5×5 / 25-point heatmap (see `run.rs` constants), so `tactile_point_count`
//! and `pointcloud_field_map` are no longer configurable.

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
pub struct TactileChannelExtra {
    /// The cora ROS topic this channel relays (e.g.
    /// `/robot/tactile/left_gripper/finger0/points`).
    pub cora_topic: String,
}

impl TactileChannelExtra {
    pub fn parse(
        device: &BinaryDeviceConfig,
        channel: &DeviceChannelConfigV2,
    ) -> Result<Self, ConfigError> {
        let cora_topic = match channel.extra.get("cora_topic") {
            Some(toml::Value::String(s)) if !s.is_empty() => s.clone(),
            Some(toml::Value::String(_)) => {
                return Err(ConfigError::ChannelExtraType {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "cora_topic",
                    expected: "non-empty string",
                })
            }
            Some(_) => {
                return Err(ConfigError::ChannelExtraType {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "cora_topic",
                    expected: "string",
                })
            }
            None => {
                return Err(ConfigError::MissingChannelExtra {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "cora_topic",
                })
            }
        };
        Ok(Self { cora_topic })
    }
}
