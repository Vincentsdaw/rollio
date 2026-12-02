//! `[devices.channels.extra]` shape for camera-cora. The bridge owns DDS, so a
//! channel needs its cora ROS topic plus decode hints (pixel format, optional
//! bgr8 conversion, Annex-B validation mode). DDS-side fields live in the
//! bridge config, never here.

// Consumed by `run.rs` (Task 9); the parse path + format helpers are exercised
// by tests here but not yet referenced from a binary code path.
#![allow(dead_code)]

use rollio_types::config::{BinaryDeviceConfig, DeviceChannelConfigV2};
use rollio_types::messages::PixelFormat;
use thiserror::Error;

use crate::descriptor::{self, ChannelKind};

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

/// How the h264 channel worker decides whether each Annex-B access unit is a
/// keyframe / well-formed: scan the NAL stream, trust the message metadata, or
/// auto (scan, falling back to metadata).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AnnexBValidation {
    Scan,
    Metadata,
    #[default]
    Auto,
}

impl AnnexBValidation {
    pub fn from_str_opt(s: &str) -> Option<Self> {
        match s {
            "scan" => Some(AnnexBValidation::Scan),
            "metadata" => Some(AnnexBValidation::Metadata),
            "auto" => Some(AnnexBValidation::Auto),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CameraChannelExtra {
    /// The cora ROS topic this channel relays (e.g.
    /// `/robot/camera/head/left/image`).
    pub cora_topic: String,
    /// Decode role: raw `Image` or h264 `CompressedVideo`. Derived from the
    /// channel_type suffix (`_raw` / `_h264`), with an optional `kind` extra
    /// override.
    pub kind: ChannelKind,
    /// Wire pixel format. Defaults from `kind` (raw → Nv12, h264 → H264AnnexB);
    /// an optional `pixel_format` extra overrides it.
    pub pixel_format: PixelFormat,
    /// Convert decoded frames to BGR8 before republishing.
    pub convert_to_bgr8: bool,
    /// Annex-B keyframe/validation strategy (h264 only; ignored for raw).
    pub annexb_validation: AnnexBValidation,
    /// Frame width carried in `CameraFrameHeader` for h264 channels (the
    /// CompressedVideo wire message has no dims). Optional `width` extra,
    /// default 640. Ignored for raw (dims come per-frame from the CDR).
    pub width: u32,
    /// Frame height for h264 channels. Optional `height` extra, default 480.
    pub height: u32,
}

/// Default h264 frame dimensions when the channel omits `width`/`height`.
const DEFAULT_H264_WIDTH: u32 = 640;
const DEFAULT_H264_HEIGHT: u32 = 480;

fn pixel_format_from_str(s: &str) -> Option<PixelFormat> {
    match s {
        "rgb24" => Some(PixelFormat::Rgb24),
        "bgr24" => Some(PixelFormat::Bgr24),
        "yuyv" => Some(PixelFormat::Yuyv),
        "mjpeg" => Some(PixelFormat::Mjpeg),
        "depth16" => Some(PixelFormat::Depth16),
        "gray8" => Some(PixelFormat::Gray8),
        "h264-annex-b" | "h264annexb" | "h264" => Some(PixelFormat::H264AnnexB),
        "nv12" => Some(PixelFormat::Nv12),
        _ => None,
    }
}

fn default_pixel_format(kind: ChannelKind) -> PixelFormat {
    match kind {
        ChannelKind::RawImage => PixelFormat::Nv12,
        ChannelKind::H264AnnexB => PixelFormat::H264AnnexB,
    }
}

impl CameraChannelExtra {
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

        // kind: derive from channel_type suffix; allow an explicit `kind`
        // extra override ("raw_image" | "h264").
        let kind = match channel.extra.get("kind") {
            None => descriptor::channel_kind_from_type(&channel.channel_type).ok_or(
                ConfigError::MissingChannelExtra {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "kind",
                },
            )?,
            Some(value) => match value.as_str() {
                Some("raw_image") => ChannelKind::RawImage,
                Some("h264") => ChannelKind::H264AnnexB,
                _ => {
                    return Err(ConfigError::ChannelExtraType {
                        device: device.name.clone(),
                        channel: channel.channel_type.clone(),
                        key: "kind",
                        expected: "\"raw_image\" or \"h264\"",
                    })
                }
            },
        };

        let pixel_format = match channel.extra.get("pixel_format") {
            None => default_pixel_format(kind),
            Some(value) => match value.as_str().and_then(pixel_format_from_str) {
                Some(pf) => pf,
                None => {
                    return Err(ConfigError::ChannelExtraType {
                        device: device.name.clone(),
                        channel: channel.channel_type.clone(),
                        key: "pixel_format",
                        expected: "a known pixel-format name",
                    })
                }
            },
        };

        let convert_to_bgr8 = match channel.extra.get("convert_to_bgr8") {
            None => false,
            Some(toml::Value::Boolean(b)) => *b,
            Some(_) => {
                return Err(ConfigError::ChannelExtraType {
                    device: device.name.clone(),
                    channel: channel.channel_type.clone(),
                    key: "convert_to_bgr8",
                    expected: "boolean",
                })
            }
        };

        let annexb_validation = match channel.extra.get("annexb_validation") {
            None => AnnexBValidation::Auto,
            Some(value) => match value.as_str().and_then(AnnexBValidation::from_str_opt) {
                Some(v) => v,
                None => {
                    return Err(ConfigError::ChannelExtraType {
                        device: device.name.clone(),
                        channel: channel.channel_type.clone(),
                        key: "annexb_validation",
                        expected: "\"scan\", \"metadata\" or \"auto\"",
                    })
                }
            },
        };

        let width = parse_dim(device, channel, "width", DEFAULT_H264_WIDTH)?;
        let height = parse_dim(device, channel, "height", DEFAULT_H264_HEIGHT)?;

        Ok(Self {
            cora_topic,
            kind,
            pixel_format,
            convert_to_bgr8,
            annexb_validation,
            width,
            height,
        })
    }
}

/// Parse an optional positive integer dimension extra (`width`/`height`),
/// falling back to `default`. Rejects non-integer and non-positive values.
fn parse_dim(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
    key: &'static str,
    default: u32,
) -> Result<u32, ConfigError> {
    match channel.extra.get(key) {
        None => Ok(default),
        Some(toml::Value::Integer(n)) if *n > 0 && *n <= u32::MAX as i64 => Ok(*n as u32),
        Some(_) => Err(ConfigError::ChannelExtraType {
            device: device.name.clone(),
            channel: channel.channel_type.clone(),
            key,
            expected: "positive integer",
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device_with_channel(channel_body: &str) -> BinaryDeviceConfig {
        let toml = format!(
            r#"
id = "camera_cora"
name = "camera"
driver = "camera-cora"
bus_root = "robot"

[[channels]]
{channel_body}
"#
        );
        toml.parse::<BinaryDeviceConfig>()
            .expect("test fixture TOML must parse + validate")
    }

    #[test]
    fn parse_raw_channel_ok() {
        let device = device_with_channel(
            r#"channel_type = "left_raw"
kind = "sensor"
enabled = false
cora_topic = "/robot/camera/head/left/image"
"#,
        );
        let extra = CameraChannelExtra::parse(&device, &device.channels[0])
            .expect("left_raw channel must parse");
        assert_eq!(extra.cora_topic, "/robot/camera/head/left/image");
        assert_eq!(extra.kind, ChannelKind::RawImage);
        assert_eq!(extra.pixel_format, PixelFormat::Nv12);
        assert!(!extra.convert_to_bgr8);
        assert_eq!(extra.annexb_validation, AnnexBValidation::Auto);
        assert_eq!(extra.width, 640);
        assert_eq!(extra.height, 480);
    }

    #[test]
    fn parse_h264_dims_override() {
        let device = device_with_channel(
            r#"channel_type = "left_h264"
kind = "sensor"
enabled = false
cora_topic = "/robot/camera/head/left/video_encoded"
width = 1280
height = 720
"#,
        );
        let extra = CameraChannelExtra::parse(&device, &device.channels[0])
            .expect("h264 with dims must parse");
        assert_eq!(extra.width, 1280);
        assert_eq!(extra.height, 720);
    }

    #[test]
    fn parse_h264_channel_ok() {
        let device = device_with_channel(
            r#"channel_type = "left_h264"
kind = "sensor"
enabled = false
cora_topic = "/robot/camera/head/left/video_encoded"
"#,
        );
        let extra = CameraChannelExtra::parse(&device, &device.channels[0])
            .expect("left_h264 channel must parse");
        assert_eq!(extra.kind, ChannelKind::H264AnnexB);
        assert_eq!(extra.pixel_format, PixelFormat::H264AnnexB);
    }

    #[test]
    fn parse_missing_cora_topic_errors() {
        let device = device_with_channel(
            r#"channel_type = "left_raw"
kind = "sensor"
enabled = false
"#,
        );
        let err = CameraChannelExtra::parse(&device, &device.channels[0])
            .expect_err("missing cora_topic must error");
        match err {
            ConfigError::MissingChannelExtra { key, .. } => assert_eq!(key, "cora_topic"),
            other => panic!("expected MissingChannelExtra cora_topic, got {other:?}"),
        }
    }

    #[test]
    fn parse_bad_pixel_format_errors() {
        let device = device_with_channel(
            r#"channel_type = "left_raw"
kind = "sensor"
enabled = false
cora_topic = "/x"
pixel_format = "bogus"
"#,
        );
        let err = CameraChannelExtra::parse(&device, &device.channels[0])
            .expect_err("bad pixel_format must error");
        match err {
            ConfigError::ChannelExtraType { key, .. } => assert_eq!(key, "pixel_format"),
            other => panic!("expected ChannelExtraType pixel_format, got {other:?}"),
        }
    }
}
