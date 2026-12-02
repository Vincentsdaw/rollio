//! Static 3-mount / 4-channel descriptor for camera-cora. The bridge owns DDS;
//! this table fixes the per-mount topic layout (head + left/right wrist) and
//! the two decode roles (raw `Image`, H.264 Annex-B `CompressedVideo`).
//!
//! Per design C8 the descriptor carries no resolution/fps — those are read at
//! runtime per frame. Per C9 h264 channels record by default, raw do not.

use rollio_bus::cora_discovery::dds_leaf_type;

pub const DEVICE_TYPE: &str = "camera";
pub const DRIVER: &str = "camera-cora";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelKind {
    RawImage,
    H264AnnexB,
}

pub struct ChannelDesc {
    pub channel_type: &'static str,
    pub label: &'static str,
    pub kind: ChannelKind,
    pub topic_suffix: &'static str,
    pub default_record: bool, // C9: h264 on, raw off
}

pub struct MountDesc {
    pub id: &'static str,
    pub name: &'static str,
    pub topic_prefix: &'static str,
    pub channels: &'static [ChannelDesc],
}

pub const CHANNELS: &[ChannelDesc] = &[
    ChannelDesc {
        channel_type: "left_raw",
        label: "Left Eye Raw",
        kind: ChannelKind::RawImage,
        topic_suffix: "/left/image",
        default_record: false,
    },
    ChannelDesc {
        channel_type: "right_raw",
        label: "Right Eye Raw",
        kind: ChannelKind::RawImage,
        topic_suffix: "/right/image",
        default_record: false,
    },
    ChannelDesc {
        channel_type: "left_h264",
        label: "Left Eye H264",
        kind: ChannelKind::H264AnnexB,
        topic_suffix: "/left/video_encoded",
        default_record: true,
    },
    ChannelDesc {
        channel_type: "right_h264",
        label: "Right Eye H264",
        kind: ChannelKind::H264AnnexB,
        topic_suffix: "/right/video_encoded",
        default_record: true,
    },
];

pub const MOUNTS: &[MountDesc] = &[
    MountDesc {
        id: "cora-head",
        name: "coracam_head",
        topic_prefix: "/robot/camera/head",
        channels: CHANNELS,
    },
    MountDesc {
        id: "cora-lefthand",
        name: "coracam_lefthand",
        topic_prefix: "/robot/camera/left_wrist",
        channels: CHANNELS,
    },
    MountDesc {
        id: "cora-righthand",
        name: "coracam_righthand",
        topic_prefix: "/robot/camera/right_wrist",
        channels: CHANNELS,
    },
];

pub fn mount_by_id(id: &str) -> Option<&'static MountDesc> {
    MOUNTS.iter().find(|m| m.id == id)
}

pub fn channel_topic(mount: &MountDesc, ch: &ChannelDesc) -> String {
    format!("{}{}", mount.topic_prefix, ch.topic_suffix)
}

pub fn is_supported_type(dds_type: &str) -> bool {
    matches!(dds_leaf_type(dds_type), "Image" | "CompressedVideo")
}

// Used by `config::CameraChannelExtra::parse` (Task 9 binary path) and tests.
#[allow(dead_code)]
pub fn channel_kind_from_type(channel_type: &str) -> Option<ChannelKind> {
    if channel_type.ends_with("_raw") {
        Some(ChannelKind::RawImage)
    } else if channel_type.ends_with("_h264") {
        Some(ChannelKind::H264AnnexB)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn topics_compose_per_mount() {
        let head = mount_by_id("cora-head").expect("head mount");
        let left_raw = head
            .channels
            .iter()
            .find(|c| c.channel_type == "left_raw")
            .expect("left_raw channel");
        let left_h264 = head
            .channels
            .iter()
            .find(|c| c.channel_type == "left_h264")
            .expect("left_h264 channel");
        assert_eq!(
            channel_topic(head, left_raw),
            "/robot/camera/head/left/image"
        );
        assert_eq!(
            channel_topic(head, left_h264),
            "/robot/camera/head/left/video_encoded"
        );

        let lh = mount_by_id("cora-lefthand").expect("lefthand mount");
        let right_h264 = lh
            .channels
            .iter()
            .find(|c| c.channel_type == "right_h264")
            .expect("right_h264 channel");
        assert_eq!(
            channel_topic(lh, right_h264),
            "/robot/camera/left_wrist/right/video_encoded"
        );
    }

    #[test]
    fn defaults_h264_on_raw_off() {
        for ch in CHANNELS {
            match ch.kind {
                ChannelKind::H264AnnexB => assert!(
                    ch.default_record,
                    "{} (h264) must record by default",
                    ch.channel_type
                ),
                ChannelKind::RawImage => assert!(
                    !ch.default_record,
                    "{} (raw) must not record by default",
                    ch.channel_type
                ),
            }
        }
    }

    #[test]
    fn type_matching() {
        assert!(is_supported_type("sensor_msgs::msg::dds_::Image_"));
        assert!(is_supported_type("Image"));
        assert!(is_supported_type(
            "foxglove_msgs::msg::dds_::CompressedVideo_"
        ));
        assert!(is_supported_type("CompressedVideo"));
        assert!(!is_supported_type("sensor_msgs::msg::dds_::Imu_"));
        assert!(!is_supported_type("Imu"));
    }

    #[test]
    fn channel_kind_from_suffix() {
        assert_eq!(
            channel_kind_from_type("left_raw"),
            Some(ChannelKind::RawImage)
        );
        assert_eq!(
            channel_kind_from_type("right_h264"),
            Some(ChannelKind::H264AnnexB)
        );
        assert_eq!(channel_kind_from_type("bogus"), None);
    }
}
