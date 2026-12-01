//! `[devices.channels.extra]` shape for button-cora. The bridge owns the DDS
//! domain/participant/QoS, so a channel needs only its cora ROS topic plus the
//! double-click window (default 500 ms, matching the legacy clapper deployment).

use rollio_types::config::{BinaryDeviceConfig, DeviceChannelConfigV2};
use thiserror::Error;

pub const DEFAULT_DOUBLE_CLICK_WINDOW_MS: u64 = 500;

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
pub struct ButtonChannelExtra {
    /// The cora ROS topic this channel relays (e.g. `/robot/button/left_gripper`).
    pub cora_topic: String,
    /// Double-click detection window in milliseconds.
    pub double_click_window_ms: u64,
}

impl ButtonChannelExtra {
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
        let double_click_window_ms = match channel.extra.get("double_click_window_ms") {
            None => DEFAULT_DOUBLE_CLICK_WINDOW_MS,
            Some(toml::Value::Integer(n)) if *n > 0 => *n as u64,
            Some(_) => {
                return Err(ConfigError::ChannelExtraType {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "double_click_window_ms",
                    expected: "positive integer",
                })
            }
        };
        Ok(Self {
            cora_topic,
            double_click_window_ms,
        })
    }
}
