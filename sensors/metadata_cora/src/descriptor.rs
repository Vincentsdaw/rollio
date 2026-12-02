//! Discovery helpers for metadata-cora. Matches both metadata DDS leaf types
//! (`CameraInfo`, `TFMessage`) so probe lists camera_info + tf_static topics.

use rollio_bus::cora_discovery::dds_leaf_type;

pub const DEVICE_TYPE: &str = "sensor";

pub fn is_supported_type(type_name: &str) -> bool {
    matches!(dds_leaf_type(type_name), "CameraInfo" | "TFMessage")
}

/// Which decode path a topic feeds, derived from the DDS leaf type. `run`
/// calls this against the bridge discovery snapshot to resolve each channel's
/// kind (config may also carry an explicit `channel_kind` override).
pub fn channel_kind_for(dds_type: &str) -> Option<&'static str> {
    match dds_leaf_type(dds_type) {
        "CameraInfo" => Some("camera_info"),
        "TFMessage" => Some("tf_static"),
        _ => None,
    }
}

pub fn id_from_topic(topic: &str) -> String {
    topic.trim_start_matches('/').replace('/', "__")
}

pub fn topic_from_id(id: &str) -> String {
    let mut s = id.replace("__", "/");
    if !s.starts_with('/') {
        s.insert(0, '/');
    }
    s
}

pub fn name_from_topic(topic: &str) -> String {
    let s = topic.trim_start_matches('/');
    let s = s.strip_prefix("robot/").unwrap_or(s);
    s.replace('/', "_")
}

pub fn name_from_id(id: &str) -> String {
    name_from_topic(&topic_from_id(id))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_both_metadata_types() {
        assert!(is_supported_type("sensor_msgs::msg::dds_::CameraInfo_"));
        assert!(is_supported_type("tf2_msgs::msg::dds_::TFMessage_"));
        assert!(!is_supported_type("sensor_msgs::msg::dds_::Imu_"));
        assert_eq!(
            channel_kind_for("sensor_msgs::msg::dds_::CameraInfo_"),
            Some("camera_info")
        );
        assert_eq!(
            channel_kind_for("tf2_msgs::msg::dds_::TFMessage_"),
            Some("tf_static")
        );
        assert_eq!(channel_kind_for("sensor_msgs::msg::dds_::Imu_"), None);
    }
}
