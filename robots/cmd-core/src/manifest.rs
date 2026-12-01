//! Unified manifest describing channels and observation topics.
//!
//! Both cmd drivers compute the same `Manifest` from the device's config.
//! - `rollio-device-cmd` (WebSocket) emits it as the first text frame on
//!   client connect via `to_json()`.
//! - `rollio-device-cmd-native` (iceoryx2) publishes the JSON bytes once on
//!   `{bus_root}/manifest` with `history_size = 1` so late-joining algorithm
//!   clients still receive it.
//!
//! The on-the-wire schema is identical across transports — `rollio-policy-client`
//! parses the same JSON regardless of which transport produced it.

use crate::config::{ObservationSource, TypedStatePayload};
use rollio_types::config::{BinaryDeviceConfig, DeviceType, RobotStateKind, SensorStateKind};
use serde::{Deserialize, Serialize};

pub const MANIFEST_TOPIC_SUFFIX: &str = "manifest";
pub const MANIFEST_SUBSCRIBER_BUFFER: usize = 1;
pub const MANIFEST_HISTORY_SIZE: usize = 1;
pub const MANIFEST_MAX_PUBLISHERS: usize = 16;
pub const MANIFEST_MAX_SUBSCRIBERS: usize = 16;
pub const MANIFEST_MAX_NODES: usize = 16;
pub const MANIFEST_MAX_PAYLOAD: usize = 64 * 1024;

/// Service name for the iceoryx2 manifest publication: `{bus_root}/manifest`.
pub fn manifest_service_name(bus_root: &str) -> String {
    format!("{bus_root}/{MANIFEST_TOPIC_SUFFIX}")
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    pub device_name: String,
    pub bus_root: String,
    pub channels: Vec<ManifestChannel>,
    pub observations: Vec<ManifestObservation>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManifestChannel {
    pub channel_type: String,
    pub name: String,
    pub dof: u32,
    pub publish_states: Vec<ManifestPublishState>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManifestPublishState {
    /// e.g. `"joint_position"`
    pub state_kind: String,
    /// Full iceoryx2 service name the algorithm should publish on.
    pub topic: String,
    /// Logical vector length for this `(state_kind, dof)` pair. The on-wire
    /// payload is always a fixed-size struct (`JointVector15`, `Pose7`,
    /// `ParallelVector2`); `value_len` tells the algorithm how many entries
    /// are meaningful.
    pub value_len: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ManifestObservation {
    Camera {
        device: String,
        channel_type: String,
        /// Resolved iceoryx2 service name (recording-packets stream).
        topic: String,
    },
    RobotState {
        device: String,
        channel_type: String,
        state_kind: String,
        /// Resolved iceoryx2 service name.
        topic: String,
        value_len: u32,
    },
    Sensor {
        device: String,
        channel_type: String,
        sensor_kind: SensorStateKind,
        /// Resolved dynamic sensor-sample service name.
        topic: String,
    },
    TypedState {
        /// Logical key exposed to policy-client snapshots.
        name: String,
        /// Resolved iceoryx2 service name.
        topic: String,
        /// Generic numeric payload family used on the service.
        payload_type: TypedStatePayload,
        /// Optional names for each numeric value in the payload.
        fields: Vec<String>,
    },
}

impl Manifest {
    /// Build a manifest from the device's parsed config + the operator's
    /// observation list. Skips disabled channels and non-robot channels.
    pub fn build(device: &BinaryDeviceConfig, observations: &[ObservationSource]) -> Self {
        let channels = device
            .channels
            .iter()
            .filter(|c| c.enabled && c.kind == DeviceType::Robot)
            .map(|c| {
                let dof = c.dof.unwrap_or(0);
                let publish_states = c
                    .publish_states
                    .iter()
                    .map(|s| ManifestPublishState {
                        state_kind: s.topic_suffix().to_string(),
                        topic: rollio_bus::channel_state_service_name(
                            &device.bus_root,
                            &c.channel_type,
                            s.topic_suffix(),
                        ),
                        value_len: s.value_len(dof),
                    })
                    .collect();
                ManifestChannel {
                    channel_type: c.channel_type.clone(),
                    name: c.name.clone().unwrap_or_else(|| c.channel_type.clone()),
                    dof,
                    publish_states,
                }
            })
            .collect();

        let observations = observations
            .iter()
            .map(|o| {
                let topic = o.service_name();
                match o {
                    ObservationSource::Camera {
                        device,
                        channel_type,
                        ..
                    } => ManifestObservation::Camera {
                        device: device.clone(),
                        channel_type: channel_type.clone(),
                        topic,
                    },
                    ObservationSource::RobotState {
                        device,
                        channel_type,
                        state_kind,
                        ..
                    } => {
                        // Best-effort value_len based on the upstream device's
                        // channel dof — fall back to the kind's natural length
                        // (e.g. 7 for pose) when we can't find a dof.
                        let kind = crate::state_kind::parse_state_kind(state_kind);
                        let value_len = kind.map(|k| k.value_len(0)).unwrap_or(0);
                        ManifestObservation::RobotState {
                            device: device.clone(),
                            channel_type: channel_type.clone(),
                            state_kind: state_kind.clone(),
                            topic,
                            value_len,
                        }
                    }
                    ObservationSource::Sensor {
                        device,
                        channel_type,
                        sensor_kind,
                        ..
                    } => ManifestObservation::Sensor {
                        device: device.clone(),
                        channel_type: channel_type.clone(),
                        sensor_kind: *sensor_kind,
                        topic,
                    },
                    ObservationSource::TypedState {
                        name,
                        topic,
                        payload_type,
                        fields,
                    } => ManifestObservation::TypedState {
                        name: name.clone(),
                        topic: topic.clone(),
                        payload_type: *payload_type,
                        fields: fields.clone(),
                    },
                }
            })
            .collect();

        Self {
            device_name: device.name.clone(),
            bus_root: device.bus_root.clone(),
            channels,
            observations,
        }
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string(self).expect("Manifest is always serializable")
    }

    pub fn from_json(s: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(s)
    }
}

/// Recover the `RobotStateKind` for a manifest publish-state by parsing the
/// state_kind string. Convenience helper for binaries that need to dispatch
/// on the payload type.
pub fn publish_state_kind(state: &ManifestPublishState) -> Option<RobotStateKind> {
    crate::state_kind::parse_state_kind(&state.state_kind)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::ObservationSource;
    use rollio_types::config::{
        BinaryDeviceConfig, DeviceType, RobotMode, RobotStateKind, SensorStateKind,
    };

    fn cartesian_cmd_device() -> BinaryDeviceConfig {
        BinaryDeviceConfig {
            name: "policy_cmd".into(),
            executable: Some("rollio-device-cmd".into()),
            driver: "cmd".into(),
            id: "policy_cmd".into(),
            bus_root: "policy_cmd".into(),
            dds_domain_id: None,
            dds_shm_segment_size: None,
            dds_callback_threads: None,
            channels: vec![rollio_types::config::DeviceChannelConfigV2 {
                channel_type: "joint".into(),
                kind: DeviceType::Robot,
                enabled: true,
                name: Some("policy_cmd".into()),
                channel_label: Some("Policy Cmd Arm".into()),
                mode: Some(RobotMode::CommandFollowing),
                dof: Some(6),
                publish_states: vec![RobotStateKind::EndEffectorPose],
                recorded_states: Some(vec![]),
                control_frequency_hz: Some(30.0),
                profile: None,
                preview_enabled: true,
                record_enabled: false,
                convert_to_bgr8: false,
                passthrough_idr_synthesis: false,
                record: None,
                preview_settings: None,
                command_defaults: Default::default(),
                value_limits: vec![],
                motion_limits: Default::default(),
                direct_joint_compatibility: Default::default(),
                supported_commands: vec![],
                publish_sensors: vec![],
                sample_rate_hz: None,
                sensor_shape_hints: Default::default(),
                extra: Default::default(),
            }],
            extra: Default::default(),
        }
    }

    #[test]
    fn manifest_advertises_end_effector_pose_with_value_len_seven() {
        let device = cartesian_cmd_device();
        let observations = vec![ObservationSource::RobotState {
            device: "airbot_play".into(),
            channel_type: "arm".into(),
            state_kind: "end_effector_pose".into(),
            bus_root: None,
        }];
        let manifest = Manifest::build(&device, &observations);

        assert_eq!(manifest.channels.len(), 1);
        let channel = &manifest.channels[0];
        assert_eq!(channel.channel_type, "joint");
        assert_eq!(channel.name, "policy_cmd");
        assert_eq!(channel.dof, 6);
        assert_eq!(channel.publish_states.len(), 1);

        let publish = &channel.publish_states[0];
        assert_eq!(publish.state_kind, "end_effector_pose");
        assert_eq!(publish.topic, "policy_cmd/joint/states/end_effector_pose");
        assert_eq!(publish.value_len, 7);

        assert_eq!(manifest.observations.len(), 1);
        match &manifest.observations[0] {
            ManifestObservation::RobotState {
                state_kind,
                value_len,
                ..
            } => {
                assert_eq!(state_kind, "end_effector_pose");
                assert_eq!(*value_len, 7);
            }
            other => panic!("expected robot_state observation, got {other:?}"),
        }
    }

    #[test]
    fn manifest_advertises_generic_typed_state_observations() {
        let device = cartesian_cmd_device();
        let observations = vec![ObservationSource::TypedState {
            name: "door".into(),
            topic: "station/devices/door/state".into(),
            payload_type: crate::config::TypedStatePayload::Vector,
            fields: vec!["angle_deg".into(), "lock_position".into()],
        }];

        let manifest = Manifest::build(&device, &observations);

        assert_eq!(manifest.observations.len(), 1);
        match &manifest.observations[0] {
            ManifestObservation::TypedState {
                name,
                topic,
                payload_type,
                fields,
            } => {
                assert_eq!(name, "door");
                assert_eq!(topic, "station/devices/door/state");
                assert_eq!(*payload_type, crate::config::TypedStatePayload::Vector);
                assert_eq!(fields, &["angle_deg", "lock_position"]);
            }
            other => panic!("expected typed_state observation, got {other:?}"),
        }

        let encoded = manifest.to_json();
        assert!(encoded.contains(r#""kind":"typed_state""#));
        assert!(encoded.contains(r#""payload_type":"vector""#));
    }

    #[test]
    fn manifest_advertises_sensor_kind_and_resolved_topic() {
        let device = cartesian_cmd_device();
        let observations = vec![ObservationSource::Sensor {
            device: "paxini".into(),
            channel_type: "tactile_left".into(),
            sensor_kind: SensorStateKind::TactilePointCloud2,
            bus_root: None,
        }];

        let manifest = Manifest::build(&device, &observations);

        assert_eq!(manifest.observations.len(), 1);
        match &manifest.observations[0] {
            ManifestObservation::Sensor {
                device,
                channel_type,
                sensor_kind,
                topic,
            } => {
                assert_eq!(device, "paxini");
                assert_eq!(channel_type, "tactile_left");
                assert_eq!(*sensor_kind, SensorStateKind::TactilePointCloud2);
                assert_eq!(topic, "paxini/tactile_left/samples/tactile_point_cloud2");
            }
            other => panic!("expected sensor observation, got {other:?}"),
        }

        let encoded = manifest.to_json();
        assert!(encoded.contains(r#""kind":"sensor""#));
        assert!(encoded.contains(r#""sensor_kind":"tactile_point_cloud2""#));
    }
}
