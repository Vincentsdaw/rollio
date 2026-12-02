//! `[devices.channels.extra]` shape for imu-cora.
//!
//! The bridge owns the DDS domain, participant and QoS now, so a channel only
//! needs to name its cora ROS topic. Parsing errors out with a clear message
//! identifying the offending channel.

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
pub struct ImuChannelExtra {
    /// The cora ROS topic this channel relays (e.g. `/robot/imu/head/data`).
    pub cora_topic: String,
}

impl ImuChannelExtra {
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
