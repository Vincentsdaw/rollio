//! `query --json <id>` reports a single camera mount and its four static
//! channels (left/right × raw/h264). Each channel carries its cora topic, decode
//! `kind`, a nominal capture profile, and the C9 record/preview defaults
//! (h264 record+preview on, raw off) in `optional_info`.
//!
//! The profile advertises the coracam's nominal 640×480@30 so setup can build a
//! valid camera channel config (the controller requires a profile on enabled
//! camera channels). The runtime decode path still reads the real width/height
//! from each frame's CDR (design C8) — the profile is only the discovery/UI
//! hint and the encoder seed for the raw recording path.

use rollio_types::config::{
    CameraChannelProfile, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
};
use rollio_types::messages::PixelFormat;

use crate::descriptor::{self, ChannelDesc, ChannelKind};

/// Nominal coracam capture geometry (the real dims are read per-frame at
/// runtime; this only seeds discovery/UI and the encoder bitrate default).
const NOMINAL_WIDTH: u32 = 640;
const NOMINAL_HEIGHT: u32 = 480;
const NOMINAL_FPS: u32 = 30;

fn kind_str(kind: ChannelKind) -> &'static str {
    match kind {
        ChannelKind::RawImage => "raw_image",
        ChannelKind::H264AnnexB => "h264",
    }
}

/// Nominal profile for a channel. raw publishes NV12 frames; h264 publishes
/// pre-encoded Annex-B access units (encoder passthrough).
fn channel_profile(ch: &ChannelDesc) -> CameraChannelProfile {
    let (pixel_format, native) = match ch.kind {
        ChannelKind::RawImage => (PixelFormat::Nv12, "nv12"),
        ChannelKind::H264AnnexB => (PixelFormat::H264AnnexB, "h264-annex-b"),
    };
    CameraChannelProfile {
        width: NOMINAL_WIDTH,
        height: NOMINAL_HEIGHT,
        fps: NOMINAL_FPS,
        pixel_format,
        native_pixel_format: Some(native.to_string()),
        mjpeg_quality: None,
        h264_bitrate_bps: None,
        h264_gop: None,
        h264_preset: None,
        h264_tune: None,
        h264_profile: None,
    }
}

fn query_channel(mount: &descriptor::MountDesc, ch: &ChannelDesc) -> DeviceQueryChannel {
    let cora_topic = descriptor::channel_topic(mount, ch);
    // C9: h264 records + previews by default; raw does neither. A discovered
    // raw channel also starts fully disabled (channel-level `enabled = false`)
    // so its redundant stream is not relayed/forwarded until an operator opts
    // in; h264 channels start enabled.
    let record_default = ch.default_record;
    let preview_default = matches!(ch.kind, ChannelKind::H264AnnexB);
    let enabled_default = matches!(ch.kind, ChannelKind::H264AnnexB);

    // NOTE: deliberately NOT inserting a "kind" key here. `optional_info` is
    // flattened into the channel config's `extra` table at discovery, and a
    // "kind" key collides with `DeviceChannelConfigV2.kind` (a DeviceType:
    // camera/robot/sensor) — the runtime would fail to parse `kind = "h264"`.
    // config.rs derives the decode kind from the `_raw`/`_h264` channel_type
    // suffix instead.
    let mut optional_info = toml::Table::new();
    optional_info.insert("cora_topic".to_string(), toml::Value::String(cora_topic));
    optional_info.insert(
        "record_default".to_string(),
        toml::Value::Boolean(record_default),
    );
    optional_info.insert(
        "preview_default".to_string(),
        toml::Value::Boolean(preview_default),
    );
    optional_info.insert(
        "enabled_default".to_string(),
        toml::Value::Boolean(enabled_default),
    );

    DeviceQueryChannel {
        channel_type: ch.channel_type.to_string(),
        kind: DeviceType::Camera,
        available: true,
        channel_label: Some(ch.label.to_string()),
        default_name: Some(ch.channel_type.to_string()),
        modes: vec!["enabled".to_string(), "disabled".to_string()],
        profiles: vec![channel_profile(ch)],
        supported_states: Vec::new(),
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: None,
        default_control_frequency_hz: None,
        direct_joint_compatibility: Default::default(),
        defaults: Default::default(),
        value_limits: Vec::new(),
        motion_limits: Default::default(),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: std::collections::BTreeMap::new(),
        optional_info,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_channel_has_a_profile() {
        // The controller rejects an enabled camera channel with no profile, so
        // every channel must advertise one (regression guard for the e2e bug
        // where `profiles` was empty).
        let head = descriptor::mount_by_id("cora-head").unwrap();
        for ch in head.channels {
            let qc = query_channel(head, ch);
            assert_eq!(
                qc.profiles.len(),
                1,
                "channel {} missing profile",
                ch.channel_type
            );
            let p = &qc.profiles[0];
            assert!(p.width > 0 && p.height > 0 && p.fps > 0);
        }
    }

    #[test]
    fn record_default_honours_c9() {
        let head = descriptor::mount_by_id("cora-head").unwrap();
        for ch in head.channels {
            let qc = query_channel(head, ch);
            let rec = qc
                .optional_info
                .get("record_default")
                .and_then(|v| v.as_bool())
                .unwrap();
            let en = qc
                .optional_info
                .get("enabled_default")
                .and_then(|v| v.as_bool())
                .unwrap();
            match ch.kind {
                ChannelKind::H264AnnexB => {
                    assert!(rec, "h264 records by default");
                    assert!(en, "h264 channel enabled by default");
                }
                ChannelKind::RawImage => {
                    assert!(!rec, "raw does not record by default");
                    assert!(!en, "raw channel disabled by default");
                }
            }
        }
    }
}

pub fn run(id: &str, json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let mount = match descriptor::mount_by_id(id) {
        Some(m) => m,
        None => {
            return Err(format!(
                "{}: unknown mount id \"{id}\" (known: {})",
                descriptor::DRIVER,
                descriptor::MOUNTS
                    .iter()
                    .map(|m| m.id)
                    .collect::<Vec<_>>()
                    .join(", "),
            )
            .into());
        }
    };

    let channels: Vec<DeviceQueryChannel> = mount
        .channels
        .iter()
        .map(|ch| query_channel(mount, ch))
        .collect();

    let device = DeviceQueryDevice {
        id: mount.id.to_string(),
        device_class: descriptor::DEVICE_TYPE.to_string(),
        device_label: "Cora stereo camera".to_string(),
        default_device_name: Some(mount.name.to_string()),
        optional_info: toml::Table::new(),
        channels,
    };
    let response = DeviceQueryResponse {
        driver: descriptor::DRIVER.to_string(),
        devices: vec![device],
    };

    if json {
        println!("{}", serde_json::to_string_pretty(&response)?);
    } else {
        println!(
            "{}: mount id={} name={} class={} channels={}",
            descriptor::DRIVER,
            mount.id,
            mount.name,
            descriptor::DEVICE_TYPE,
            mount.channels.len(),
        );
        for ch in mount.channels {
            println!(
                "  - {} ({}) topic={} record_default={} kind={}",
                ch.channel_type,
                ch.label,
                descriptor::channel_topic(mount, ch),
                ch.default_record,
                kind_str(ch.kind),
            );
        }
    }
    Ok(())
}
