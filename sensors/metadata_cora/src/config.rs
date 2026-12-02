//! `[devices.channels.extra]` shape for metadata-cora. The bridge owns DDS, so
//! a channel needs its cora ROS topic plus which decode path it feeds
//! (`camera_info` or `tf_static`).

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MetadataKind {
    CameraInfo,
    TfStatic,
}

impl MetadataKind {
    pub fn as_str(self) -> &'static str {
        match self {
            MetadataKind::CameraInfo => "camera_info",
            MetadataKind::TfStatic => "tf_static",
        }
    }

    /// Parse the `channel_kind` extra string. Mirrors the strings emitted by
    /// `descriptor::channel_kind_for`, so the bridge-derived fallback in `run`
    /// and the config-authored value share one mapping.
    pub fn from_extra_str(s: &str) -> Option<Self> {
        match s {
            "camera_info" => Some(MetadataKind::CameraInfo),
            "tf_static" => Some(MetadataKind::TfStatic),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct MetadataChannelExtra {
    /// The cora ROS topic this channel relays (e.g.
    /// `/robot/camera/head/left/camera_info` or `/tf_static`).
    pub cora_topic: String,
    /// Decode path. Optional in config: when absent, `run` derives it from the
    /// bridge discovery snapshot (cora_topic → dds_type → kind). A present-but
    /// -invalid value is still an error.
    pub channel_kind: Option<MetadataKind>,
}

impl MetadataChannelExtra {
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
        let channel_kind = match channel.extra.get("channel_kind") {
            // Absent: defer to the bridge-derived fallback in `run`.
            None => None,
            // Present: must be a valid discriminator string.
            Some(value) => match value.as_str().and_then(MetadataKind::from_extra_str) {
                Some(kind) => Some(kind),
                None => {
                    return Err(ConfigError::ChannelExtraType {
                        device: device.name.clone(),
                        channel: channel.channel_type.clone(),
                        key: "channel_kind",
                        expected: "\"camera_info\" or \"tf_static\"",
                    })
                }
            },
        };
        Ok(Self {
            cora_topic,
            channel_kind,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a `BinaryDeviceConfig` (+ one channel) from a minimal TOML
    /// snippet. The base header is fixed; callers supply only the
    /// `[[channels]]` body so the extra-field shape can vary per case.
    fn device_with_channel(channel_body: &str) -> BinaryDeviceConfig {
        let toml = format!(
            r#"
id = "metadata_cora"
name = "metadata"
driver = "metadata-cora"
bus_root = "robot"

[[channels]]
{channel_body}
"#
        );
        toml.parse::<BinaryDeviceConfig>()
            .expect("test fixture TOML must parse + validate")
    }

    #[test]
    fn parse_camera_info_ok() {
        let device = device_with_channel(
            r#"channel_type = "camera_info_head_left"
kind = "sensor"
enabled = false
cora_topic = "/x"
channel_kind = "camera_info"
"#,
        );
        let extra = MetadataChannelExtra::parse(&device, &device.channels[0])
            .expect("camera_info channel must parse");
        assert_eq!(extra.cora_topic, "/x");
        assert_eq!(extra.channel_kind, Some(MetadataKind::CameraInfo));
    }

    #[test]
    fn parse_tf_static_ok() {
        let device = device_with_channel(
            r#"channel_type = "tf_static"
kind = "sensor"
enabled = false
cora_topic = "/tf_static"
channel_kind = "tf_static"
"#,
        );
        let extra = MetadataChannelExtra::parse(&device, &device.channels[0])
            .expect("tf_static channel must parse");
        assert_eq!(extra.cora_topic, "/tf_static");
        assert_eq!(extra.channel_kind, Some(MetadataKind::TfStatic));
    }

    #[test]
    fn parse_missing_cora_topic_errors() {
        let device = device_with_channel(
            r#"channel_type = "camera_info_head_left"
kind = "sensor"
enabled = false
channel_kind = "camera_info"
"#,
        );
        let err = MetadataChannelExtra::parse(&device, &device.channels[0])
            .expect_err("missing cora_topic must error");
        match err {
            ConfigError::MissingChannelExtra { key, .. } => assert_eq!(key, "cora_topic"),
            other => {
                panic!("expected MissingChannelExtra {{ key: \"cora_topic\" }}, got {other:?}")
            }
        }
    }

    #[test]
    fn parse_bad_channel_kind_errors() {
        let device = device_with_channel(
            r#"channel_type = "camera_info_head_left"
kind = "sensor"
enabled = false
cora_topic = "/x"
channel_kind = "foo"
"#,
        );
        let err = MetadataChannelExtra::parse(&device, &device.channels[0])
            .expect_err("bad channel_kind must error");
        match err {
            ConfigError::ChannelExtraType { key, .. } => assert_eq!(key, "channel_kind"),
            other => panic!("expected ChannelExtraType {{ key: \"channel_kind\" }}, got {other:?}"),
        }
    }

    #[test]
    fn parse_missing_channel_kind_defers_to_bridge() {
        let device = device_with_channel(
            r#"channel_type = "camera_info_head_left"
kind = "sensor"
enabled = false
cora_topic = "/x"
"#,
        );
        // Absent channel_kind is not an error: `run` derives it from the bridge
        // discovery snapshot (cora_topic → dds_type → kind).
        let extra = MetadataChannelExtra::parse(&device, &device.channels[0])
            .expect("missing channel_kind must parse (deferred to bridge)");
        assert_eq!(extra.cora_topic, "/x");
        assert_eq!(extra.channel_kind, None);
    }
}
