//! Shared discovery helpers for Cora SDK drivers (imu/tactile/gripper).
//!
//! Centralises the bits every cora driver got wrong before:
//!
//! - DDS domain id resolution: operator env → Cora robot's
//!   `framework_config.json` → ROS2 convention env → 0 fallback. Reading
//!   the robot's canonical config means a fresh deployment auto-aligns
//!   with whatever domain the rest of the stack is using; no operator
//!   plumbing required.
//! - `dds_leaf_type()`: strip the IDL namespace + trailing `_` so we
//!   compare semantic identity (`Imu` == `Imu`) instead of substring
//!   accidents (`Imu` matches `ImuStamped`, `ImuCalibration`, ...).
//! - PDP cycle timeout: 3 s default. The 800 ms used previously fell
//!   inside the Fast-DDS PDP burst window on busy robots, hiding live
//!   publishers from probe.
//! - Topic `/`-prefix filter: Fast-DDS occasionally surfaces internal
//!   builtin topics without the ROS2 leading slash; skip them.

use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::time::Duration;

/// Default `probe --json` wait window. Covers the Fast-DDS PDP cycle on
/// production cora robots; under-sampling here hides publishers entirely.
pub const DEFAULT_PROBE_DURATION: Duration = Duration::from_millis(3_000);

/// Canonical Cora robot framework config path. Override via
/// `ROLLIO_CORA_FRAMEWORK_CONFIG` for tests / non-standard installs.
pub const FRAMEWORK_CONFIG_PATH: &str = "/opt/robot_app/configs/framework_config.json";

/// Strip the Fast-DDS / ROS2 IDL namespace and the trailing `_` so that
/// `sensor_msgs::msg::dds_::Imu_` reduces to `Imu`. Returns the input
/// unchanged when no namespace separator is present.
pub fn dds_leaf_type(type_name: &str) -> &str {
    type_name
        .rsplit("::")
        .next()
        .unwrap_or(type_name)
        .trim_end_matches('_')
}

/// True when the topic is a regular ROS2 / Fast-DDS topic (leading `/`
/// or `rt/` namespace) rather than an internal builtin that occasionally
/// leaks into the discovery callback.
pub fn is_external_topic(topic: &str) -> bool {
    topic.starts_with('/') || topic.starts_with("rt/")
}

/// Convert a Fast-DDS topic name (`rt/robot/imu/head/data`) to the
/// equivalent ROS2 topic (`/robot/imu/head/data`). Topics that don't
/// carry the `rt/` ROS prefix are returned unchanged.
pub fn dds_topic_to_ros(dds_topic: &str) -> String {
    if let Some(rest) = dds_topic.strip_prefix("rt/") {
        if rest.starts_with('/') {
            rest.to_string()
        } else {
            format!("/{rest}")
        }
    } else {
        dds_topic.to_string()
    }
}

/// Convert a ROS2 topic (`/robot/imu/head/data`) to the Fast-DDS wire
/// name (`rt/robot/imu/head/data`). Input that already carries the
/// `rt/` prefix is returned unchanged, so callers can stage migration
/// without double-prefixing.
pub fn ros_topic_to_dds(ros_topic: &str) -> String {
    if ros_topic.starts_with("rt/") {
        return ros_topic.to_string();
    }
    let body = ros_topic.trim_start_matches('/');
    format!("rt/{body}")
}

/// One discovered cora topic, as carried in the bridge's JSON list response.
/// `reliable` mirrors the publisher's offered QoS (true = RELIABLE,
/// false = BEST_EFFORT). `dds_type` is the leaf type (see `dds_leaf_type`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DiscoveredTopicDto {
    pub topic: String,
    pub dds_type: String,
    pub reliable: bool,
}

/// Serialise a discovery snapshot to a compact JSON array string.
pub fn encode_discovered_topics(topics: &[DiscoveredTopicDto]) -> String {
    serde_json::to_string(topics).unwrap_or_else(|_| "[]".to_string())
}

/// Parse the bridge's JSON array string back into DTOs.
pub fn decode_discovered_topics(json: &str) -> Result<Vec<DiscoveredTopicDto>, serde_json::Error> {
    serde_json::from_str(json)
}

/// Map a ROS topic (`/robot/imu/head/data`) to the iceoryx2 relay service
/// name the bridge publishes its raw CDR bytes on
/// (`cora/relay/robot/imu/head/data`). The leading `/` is stripped so the
/// name is a clean iceoryx2 service path.
pub fn cora_relay_service_name(ros_topic: &str) -> String {
    format!("cora/relay/{}", ros_topic.trim_start_matches('/'))
}

/// Resolve the DDS domain id every cora driver should sit on. Order:
///
/// 1. `ROLLIO_DDS_DOMAIN_ID` — explicit operator / controller override.
/// 2. `/opt/robot_app/configs/framework_config.json::domain_id` — the
///    Cora robot's own deployment config; reading it means a fresh
///    `rollio setup` joins whatever domain the robot stack already uses.
/// 3. `ROS_DOMAIN_ID` — ROS2 ecosystem convention.
/// 4. `0` — Fast-DDS / cora SDK default.
pub fn resolve_dds_domain_id() -> i32 {
    if let Some(domain) = parse_env_i32("ROLLIO_DDS_DOMAIN_ID") {
        return domain;
    }
    if let Some(domain) = read_framework_config_domain_id() {
        return domain;
    }
    if let Some(domain) = parse_env_i32("ROS_DOMAIN_ID") {
        return domain;
    }
    0
}

fn parse_env_i32(name: &str) -> Option<i32> {
    std::env::var(name).ok()?.trim().parse::<i32>().ok()
}

fn read_framework_config_domain_id() -> Option<i32> {
    let path = std::env::var("ROLLIO_CORA_FRAMEWORK_CONFIG")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(FRAMEWORK_CONFIG_PATH));
    let raw = std::fs::read_to_string(&path).ok()?;
    let value: serde_json::Value = serde_json::from_str(&raw).ok()?;
    // The cora robot's framework_config.json nests the id under `dds`
    // (`{ "dds": { "domain_id": 102 } }`); older / hand-rolled variants
    // may expose it at the top level. Accept both.
    let domain = value
        .get("dds")
        .and_then(|v| v.get("domain_id"))
        .or_else(|| value.get("domain_id"))?
        .as_i64()?;
    domain.try_into().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dds_leaf_type_strips_namespace_and_trailing_underscore() {
        assert_eq!(dds_leaf_type("sensor_msgs::msg::dds_::Imu_"), "Imu");
        assert_eq!(dds_leaf_type("sensor_msgs::msg::Imu"), "Imu");
        assert_eq!(dds_leaf_type("Imu"), "Imu");
        // No false positives from substring overlap.
        assert_ne!(dds_leaf_type("sensor_msgs::msg::dds_::ImuStamped_"), "Imu");
    }

    #[test]
    fn is_external_topic_filters_builtin_leakage() {
        assert!(is_external_topic("/imu"));
        assert!(is_external_topic("/cora/left_arm/imu"));
        assert!(is_external_topic("rt/robot/imu/head/data"));
        assert!(!is_external_topic("DCPSParticipant"));
        assert!(!is_external_topic(""));
    }

    #[test]
    fn dds_topic_to_ros_strips_rt_prefix() {
        assert_eq!(
            dds_topic_to_ros("rt/robot/imu/head/data"),
            "/robot/imu/head/data"
        );
        assert_eq!(dds_topic_to_ros("/already/ros"), "/already/ros");
        assert_eq!(dds_topic_to_ros("rt//double/slash"), "/double/slash");
    }

    #[test]
    fn ros_topic_to_dds_adds_rt_prefix() {
        assert_eq!(
            ros_topic_to_dds("/robot/imu/head/data"),
            "rt/robot/imu/head/data"
        );
        assert_eq!(
            ros_topic_to_dds("rt/robot/imu/head/data"),
            "rt/robot/imu/head/data"
        );
        assert_eq!(
            ros_topic_to_dds("robot/imu/head/data"),
            "rt/robot/imu/head/data"
        );
    }

    #[test]
    fn discovered_topic_dto_json_roundtrips_as_array() {
        let topics = vec![
            DiscoveredTopicDto {
                topic: "/imu".to_string(),
                dds_type: "Imu".to_string(),
                reliable: true,
            },
            DiscoveredTopicDto {
                topic: "/button".to_string(),
                dds_type: "Bool".to_string(),
                reliable: false,
            },
        ];
        let json = encode_discovered_topics(&topics);
        let back = decode_discovered_topics(&json).expect("decode");
        assert_eq!(topics, back);
    }

    #[test]
    fn decode_discovered_topics_rejects_garbage() {
        assert!(decode_discovered_topics("not json").is_err());
    }

    #[test]
    fn cora_relay_service_name_strips_leading_slash() {
        assert_eq!(
            cora_relay_service_name("/robot/imu/head/data"),
            "cora/relay/robot/imu/head/data"
        );
        assert_eq!(cora_relay_service_name("robot/imu"), "cora/relay/robot/imu");
    }

    #[test]
    fn resolve_dds_domain_id_prefers_env() {
        // SAFETY: tests in this module are single-threaded; rust runs
        // them serially when they share env mutation.
        // Mock framework_config away so the env path wins regardless of
        // the host's /opt state.
        unsafe {
            std::env::set_var("ROLLIO_CORA_FRAMEWORK_CONFIG", "/nonexistent");
            std::env::set_var("ROLLIO_DDS_DOMAIN_ID", "7");
        }
        assert_eq!(resolve_dds_domain_id(), 7);
        unsafe {
            std::env::remove_var("ROLLIO_DDS_DOMAIN_ID");
            std::env::remove_var("ROLLIO_CORA_FRAMEWORK_CONFIG");
        }
    }
}
