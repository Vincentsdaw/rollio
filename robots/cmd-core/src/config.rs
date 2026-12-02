//! Observation-source configuration shared by both cmd drivers.
//!
//! Drivers extract a `Vec<ObservationSource>` from the device-level
//! `[[devices.observations]]` table. Each source resolves to an iceoryx2
//! topic name via `service_name()`, using either the configured `bus_root`
//! override or the source device's name as the topic prefix.

use rollio_types::config::SensorStateKind;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CameraPacketStream {
    /// Episode-gated recording packets. Kept as the default for backward
    /// compatibility with existing cmd configs.
    #[default]
    Recording,
    /// Always-on encoded preview packets. Online policies should normally use
    /// this stream so inference does not depend on an active recording.
    Preview,
}

impl CameraPacketStream {
    /// Preview packets are loss-tolerant and use iceoryx2's safe-overflow
    /// behavior; recording packets use strict backpressure instead. Every
    /// opener of the same service must request the same value.
    pub const fn safe_overflow(self) -> bool {
        matches!(self, Self::Preview)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TypedStatePayload {
    /// One numeric value carried as a length-1 JointVector15 sample.
    #[serde(alias = "f64", alias = "number")]
    Scalar,
    /// Variable-length numeric array carried as JointVector15.
    #[serde(alias = "array", alias = "joint_vector15")]
    Vector,
    /// Variable-length numeric array carried as ParallelVector2.
    #[serde(rename = "parallel_vector", alias = "parallel_vector2")]
    ParallelVector,
    /// Seven-value pose carried as Pose7.
    #[serde(rename = "pose", alias = "pose7")]
    Pose,
    /// UTF-8 string state carried as FixedStringState64.
    #[serde(rename = "fixed_string64", alias = "string", alias = "text")]
    FixedString64,
    /// Packed boolean bitset carried as BitsetState1024.
    #[serde(rename = "bitset1024", alias = "bitset")]
    Bitset1024,
}

impl TypedStatePayload {
    pub fn value_capacity(self) -> usize {
        match self {
            Self::Scalar => 1,
            Self::Vector => rollio_types::messages::MAX_DOF,
            Self::ParallelVector => rollio_types::messages::MAX_PARALLEL,
            Self::Pose => 7,
            Self::FixedString64 => 64,
            Self::Bitset1024 => rollio_types::messages::BITSET_STATE1024_BITS,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", tag = "kind")]
pub enum ObservationSource {
    Camera {
        device: String,
        channel_type: String,
        #[serde(default)]
        bus_root: Option<String>,
        #[serde(default)]
        stream: CameraPacketStream,
    },
    RobotState {
        device: String,
        channel_type: String,
        state_kind: String,
        #[serde(default)]
        bus_root: Option<String>,
    },
    Sensor {
        device: String,
        channel_type: String,
        sensor_kind: SensorStateKind,
        #[serde(default)]
        bus_root: Option<String>,
    },
    TypedState {
        /// Logical key exposed to policy-client snapshots.
        name: String,
        /// Full iceoryx2 service name to subscribe to.
        topic: String,
        /// Generic numeric payload family used on the service.
        payload_type: TypedStatePayload,
        /// Optional names for each numeric value in the payload.
        #[serde(default)]
        fields: Vec<String>,
    },
}

impl ObservationSource {
    pub fn device(&self) -> &str {
        match self {
            ObservationSource::Camera { device, .. } => device,
            ObservationSource::RobotState { device, .. } => device,
            ObservationSource::Sensor { device, .. } => device,
            ObservationSource::TypedState { name, .. } => name,
        }
    }

    pub fn channel_type(&self) -> &str {
        match self {
            ObservationSource::Camera { channel_type, .. } => channel_type,
            ObservationSource::RobotState { channel_type, .. } => channel_type,
            ObservationSource::Sensor { channel_type, .. } => channel_type,
            ObservationSource::TypedState { .. } => "",
        }
    }

    pub fn bus_root_override(&self) -> Option<&str> {
        match self {
            ObservationSource::Camera { bus_root, .. } => bus_root.as_deref(),
            ObservationSource::RobotState { bus_root, .. } => bus_root.as_deref(),
            ObservationSource::Sensor { bus_root, .. } => bus_root.as_deref(),
            ObservationSource::TypedState { .. } => None,
        }
    }

    pub fn camera_packet_stream(&self) -> Option<CameraPacketStream> {
        match self {
            ObservationSource::Camera { stream, .. } => Some(*stream),
            _ => None,
        }
    }

    /// iceoryx2 service name this source publishes on. Camera sources resolve
    /// to the selected encoded packet stream (H.264 with `EncodedPacketHeader`).
    pub fn service_name(&self) -> String {
        let bus_root = self.bus_root_override().unwrap_or_else(|| self.device());
        match self {
            ObservationSource::Camera {
                channel_type,
                stream,
                ..
            } => match stream {
                CameraPacketStream::Recording => {
                    rollio_bus::recording_packet_service_name(bus_root, channel_type)
                }
                CameraPacketStream::Preview => {
                    rollio_bus::preview_packet_service_name(bus_root, channel_type)
                }
            },
            ObservationSource::RobotState {
                channel_type,
                state_kind,
                ..
            } => rollio_bus::channel_state_service_name(bus_root, channel_type, state_kind),
            ObservationSource::Sensor {
                channel_type,
                sensor_kind,
                ..
            } => rollio_bus::channel_sample_service_name(
                bus_root,
                channel_type,
                sensor_kind.topic_suffix(),
            ),
            ObservationSource::TypedState { topic, .. } => topic.clone(),
        }
    }
}

/// Parse `[[devices.observations]]` from the given `extra` table.
/// Returns an empty vec when the key is absent.
pub fn observations_from_extra(
    extra: &toml::Table,
) -> Result<Vec<ObservationSource>, toml::de::Error> {
    match extra.get("observations") {
        Some(v) => v.clone().try_into(),
        None => Ok(Vec::new()),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        observations_from_extra, CameraPacketStream, ObservationSource, TypedStatePayload,
    };

    #[test]
    fn camera_observation_uses_recording_packet_topic() {
        let source = ObservationSource::Camera {
            device: "front_cam".into(),
            channel_type: "color".into(),
            bus_root: None,
            stream: CameraPacketStream::Recording,
        };

        assert_eq!(source.service_name(), "front_cam/color/recording-packets");
    }

    #[test]
    fn camera_observation_can_use_always_on_preview_packets() {
        let source = ObservationSource::Camera {
            device: "front_cam".into(),
            channel_type: "color".into(),
            bus_root: None,
            stream: CameraPacketStream::Preview,
        };

        assert_eq!(source.service_name(), "front_cam/color/preview-packets");
    }

    #[test]
    fn camera_packet_stream_overflow_matches_encoder_contract() {
        assert!(!CameraPacketStream::Recording.safe_overflow());
        assert!(CameraPacketStream::Preview.safe_overflow());
    }

    #[test]
    fn robot_state_observation_stays_on_state_topic() {
        let source = ObservationSource::RobotState {
            device: "arm".into(),
            channel_type: "joint".into(),
            state_kind: "joint_position".into(),
            bus_root: None,
        };

        assert_eq!(source.service_name(), "arm/joint/states/joint_position");
    }

    #[test]
    fn sensor_observation_uses_sample_topic() {
        let extra: toml::Table = toml::from_str(
            r#"
[[observations]]
kind = "sensor"
device = "paxini"
channel_type = "tactile_left"
sensor_kind = "tactile_point_cloud2"
"#,
        )
        .expect("extra table parses");

        let observations = observations_from_extra(&extra).expect("sensor observation parses");

        assert_eq!(observations.len(), 1);
        assert_eq!(
            observations[0].service_name(),
            "paxini/tactile_left/samples/tactile_point_cloud2"
        );
    }

    #[test]
    fn typed_state_observation_uses_explicit_topic_and_fields() {
        let extra: toml::Table = toml::from_str(
            r#"
[[observations]]
kind = "typed_state"
name = "door"
topic = "station/devices/door/state"
payload_type = "vector"
fields = ["angle_deg", "lock_position", "magnet_sign"]
"#,
        )
        .expect("extra table parses");

        let observations = observations_from_extra(&extra).expect("typed state observation parses");

        assert_eq!(observations.len(), 1);
        match &observations[0] {
            ObservationSource::TypedState {
                name,
                topic,
                payload_type,
                fields,
            } => {
                assert_eq!(name, "door");
                assert_eq!(topic, "station/devices/door/state");
                assert_eq!(*payload_type, TypedStatePayload::Vector);
                assert_eq!(fields, &["angle_deg", "lock_position", "magnet_sign"]);
                assert_eq!(observations[0].service_name(), "station/devices/door/state");
            }
            other => panic!("expected typed state observation, got {other:?}"),
        }
    }

    #[test]
    fn typed_state_payload_accepts_existing_wire_type_aliases() {
        let extra: toml::Table = toml::from_str(
            r#"
[[observations]]
kind = "typed_state"
name = "pose"
topic = "station/pose"
payload_type = "pose7"
"#,
        )
        .expect("extra table parses");

        let observations = observations_from_extra(&extra).expect("typed state observation parses");

        match &observations[0] {
            ObservationSource::TypedState { payload_type, .. } => {
                assert_eq!(*payload_type, TypedStatePayload::Pose);
            }
            other => panic!("expected typed state observation, got {other:?}"),
        }
    }
}
