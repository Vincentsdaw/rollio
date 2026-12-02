//! Discovery helpers shared by `probe` and `query` for button-cora. Topics are
//! matched by DDS leaf type (`Bool`), not hard-coded names, so renaming the
//! publisher path doesn't break setup. The id encodes the full topic
//! (`/` → `__`) so `query --json <id>` recovers the wire name.

use rollio_bus::cora_discovery::dds_leaf_type;

pub const DEVICE_TYPE: &str = "sensor";

/// Exact-match against the Fast-DDS leaf type. `std_msgs::msg::dds_::Bool_`
/// reduces to `Bool`.
pub fn is_supported_type(type_name: &str) -> bool {
    dds_leaf_type(type_name) == "Bool"
}

/// id = topic stripped of leading `/`, with `/` replaced by `__`.
pub fn id_from_topic(topic: &str) -> String {
    topic.trim_start_matches('/').replace('/', "__")
}

/// Inverse of `id_from_topic`: `__` → `/`, prepend leading `/`.
pub fn topic_from_id(id: &str) -> String {
    let mut s = id.replace("__", "/");
    if !s.starts_with('/') {
        s.insert(0, '/');
    }
    s
}

/// Human-friendly, role-qualified default device name. Strips `/`, leading
/// `robot/`, and a `button/` segment, then replaces `/` with `_` and appends
/// `_button` (e.g. `/robot/button/left_gripper` → `left_gripper_button`).
///
/// The role suffix is intentional: Cora publishes a gripper JointState on
/// `/robot/left_gripper/joint_state`, whose gripper driver derives the base
/// name `left_gripper`. Without this suffix setup's device-name deduplication
/// assigned a discovery-order-dependent `_2` suffix to either the gripper or
/// the button.
pub fn name_from_topic(topic: &str) -> String {
    let s = topic.trim_start_matches('/');
    let s = s.strip_prefix("robot/").unwrap_or(s);
    let s = s.strip_prefix("button/").unwrap_or(s);
    format!("{}_button", s.replace('/', "_"))
}

pub fn name_from_id(id: &str) -> String {
    name_from_topic(&topic_from_id(id))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_bool_leaf_type_only() {
        assert!(is_supported_type("std_msgs::msg::dds_::Bool_"));
        assert!(!is_supported_type("sensor_msgs::msg::dds_::Imu_"));
    }

    #[test]
    fn id_roundtrips_topic() {
        let t = "/robot/button/left_gripper";
        assert_eq!(topic_from_id(&id_from_topic(t)), t);
        assert_eq!(name_from_topic(t), "left_gripper_button");
    }
}
