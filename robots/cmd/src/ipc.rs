use crate::config::{CmdConfig, ObservationSource};
use crate::protocol;
use iceoryx2::port::publisher::Publisher;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;
use iceoryx2::service::ipc::Service as IpcService;
use rollio_bus::{
    channel_state_service_name, PREVIEW_PACKET_BUFFER, RECORDING_PACKET_BUFFER, SAMPLE_BUFFER,
    SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS, SAMPLE_MAX_SUBSCRIBERS, STATE_BUFFER, STATE_MAX_NODES,
    STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_device_cmd_core::config::{CameraPacketStream, TypedStatePayload};
use rollio_types::config::{BinaryDeviceConfig, RobotStateKind, SensorStateKind};
use rollio_types::messages::{
    BitsetState1024, EncodedPacketHeader, EncodedPacketKind, FixedStringState64, JointVector15,
    ParallelVector2, Pose7, SensorFrameHeader, SENSOR_FRAME_MAX_DIMS,
};
use std::error::Error;
use std::time::{SystemTime, UNIX_EPOCH};

/// One configured observation source, paired with its iox2 subscriber.
enum ObsSubscriber {
    EncodedCamera {
        name: String,
        sub: Subscriber<IpcService, [u8], EncodedPacketHeader>,
    },
    Joint {
        name: String,
        state_code: u8,
        sub: Subscriber<IpcService, JointVector15, ()>,
    },
    Pose {
        name: String,
        state_code: u8,
        sub: Subscriber<IpcService, Pose7, ()>,
    },
    Parallel {
        name: String,
        state_code: u8,
        sub: Subscriber<IpcService, ParallelVector2, ()>,
    },
    Sensor {
        name: String,
        sensor_kind: SensorStateKind,
        sub: Subscriber<IpcService, [u8], SensorFrameHeader>,
    },
    TypedVector {
        name: String,
        payload_code: u8,
        fields: Vec<String>,
        sub: Subscriber<IpcService, JointVector15, ()>,
    },
    TypedParallel {
        name: String,
        payload_code: u8,
        fields: Vec<String>,
        sub: Subscriber<IpcService, ParallelVector2, ()>,
    },
    TypedPose {
        name: String,
        payload_code: u8,
        fields: Vec<String>,
        sub: Subscriber<IpcService, Pose7, ()>,
    },
    TypedFixedString64 {
        name: String,
        payload_code: u8,
        sub: Subscriber<IpcService, FixedStringState64, ()>,
    },
    TypedBitset1024 {
        name: String,
        payload_code: u8,
        sub: Subscriber<IpcService, BitsetState1024, ()>,
    },
}

/// One iox2 publisher for an action target on the leader-state topic.
enum ActionPublisher {
    Joint {
        channel: String,
        state_kind: String,
        publisher: Publisher<IpcService, JointVector15, ()>,
    },
    Pose {
        channel: String,
        state_kind: String,
        publisher: Publisher<IpcService, Pose7, ()>,
    },
    Parallel {
        channel: String,
        state_kind: String,
        publisher: Publisher<IpcService, ParallelVector2, ()>,
    },
}

pub struct CmdIpc {
    _node: Node<IpcService>,
    observations: Vec<ObsSubscriber>,
    action_publishers: Vec<ActionPublisher>,
    /// Per-camera flag: true once the first keyframe has been forwarded.
    /// PyAV / browser MSE decoders error on the first non-keyframe packet,
    /// so drop pre-keyframe deltas at the source.
    cameras_keyframed: std::cell::RefCell<std::collections::HashSet<String>>,
}

/// Observation event ready to be broadcast to ws clients. Pre-encoded as a
/// binary websocket frame.
pub struct EncodedObservation {
    pub bytes: Vec<u8>,
    pub iox2_ts_us: u64,
    pub recv_ts_us: u64,
}

pub fn now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0)
}

impl CmdIpc {
    pub fn new(device: &BinaryDeviceConfig, cfg: &CmdConfig) -> Result<Self, Box<dyn Error>> {
        let node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<IpcService>()?;

        let observations = build_observation_subscribers(&node, &cfg.observations)?;
        let action_publishers = build_action_publishers(&node, device)?;

        Ok(Self {
            _node: node,
            observations,
            action_publishers,
            cameras_keyframed: std::cell::RefCell::new(std::collections::HashSet::new()),
        })
    }

    /// Drain all observation subscribers. For each fresh sample, encode a
    /// binary websocket frame and append to `out`. The caller broadcasts
    /// these to connected clients.
    pub fn poll_observations(&self, out: &mut Vec<EncodedObservation>) {
        let recv_ts_us = now_us();
        for obs in &self.observations {
            match obs {
                ObsSubscriber::EncodedCamera { name, sub } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let header = sample.user_header();
                        if header.kind != EncodedPacketKind::Packet {
                            if header.kind == EncodedPacketKind::EndOfStream {
                                self.cameras_keyframed.borrow_mut().remove(name);
                            }
                            continue;
                        }
                        // Skip pre-keyframe deltas so downstream decoders
                        // (PyAV, browser MSE, ffmpeg) don't error on the
                        // first non-IDR packet they see.
                        let mut keyframed = self.cameras_keyframed.borrow_mut();
                        if !keyframed.contains(name) {
                            if !header.is_keyframe() {
                                continue;
                            }
                            keyframed.insert(name.clone());
                        }
                        drop(keyframed);
                        let payload = sample.payload();
                        let flags = if header.is_keyframe() {
                            protocol::CAMERA_FLAG_KEYFRAME
                        } else {
                            0
                        };
                        let bytes = protocol::encode_camera_frame(
                            name,
                            header.pixel_format as u8,
                            flags,
                            header.width,
                            header.height,
                            header.source_timestamp_us,
                            recv_ts_us,
                            payload,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: header.source_timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::Joint {
                    name,
                    state_code,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let values = &v.values[..v.len as usize];
                        let bytes = protocol::encode_robot_state(
                            name,
                            *state_code,
                            v.timestamp_us,
                            recv_ts_us,
                            values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::Pose {
                    name,
                    state_code,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let bytes = protocol::encode_robot_state(
                            name,
                            *state_code,
                            v.timestamp_us,
                            recv_ts_us,
                            &v.values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::Parallel {
                    name,
                    state_code,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let values = &v.values[..v.len as usize];
                        let bytes = protocol::encode_robot_state(
                            name,
                            *state_code,
                            v.timestamp_us,
                            recv_ts_us,
                            values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::Sensor {
                    name,
                    sensor_kind,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let header = sample.user_header();
                        if header.sensor_kind != *sensor_kind as u32
                            || header.ndim == 0
                            || header.ndim as usize > SENSOR_FRAME_MAX_DIMS
                        {
                            log::warn!(
                                "dropping malformed sensor frame from {name}: kind={} ndim={}",
                                header.sensor_kind,
                                header.ndim
                            );
                            continue;
                        }
                        let payload = sample.payload();
                        let payload_size = header.payload_size();
                        if payload_size > payload.len() {
                            log::warn!(
                                "dropping short sensor frame from {name}: expected={payload_size} actual={}",
                                payload.len()
                            );
                            continue;
                        }
                        let bytes = protocol::encode_sensor_frame(
                            name,
                            header.sensor_kind,
                            header.dtype as u8,
                            header.ndim,
                            &header.shape,
                            header.timestamp_us,
                            recv_ts_us,
                            header.sample_index,
                            &payload[..payload_size],
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: header.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::TypedVector {
                    name,
                    payload_code,
                    fields,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let len = if *payload_code == protocol::TYPED_STATE_SCALAR {
                            1.min(v.len as usize)
                        } else {
                            v.len as usize
                        };
                        let values = &v.values[..len.min(v.values.len())];
                        let bytes = protocol::encode_typed_state(
                            name,
                            *payload_code,
                            v.timestamp_us,
                            recv_ts_us,
                            fields,
                            values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::TypedParallel {
                    name,
                    payload_code,
                    fields,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let values = &v.values[..(v.len as usize).min(v.values.len())];
                        let bytes = protocol::encode_typed_state(
                            name,
                            *payload_code,
                            v.timestamp_us,
                            recv_ts_us,
                            fields,
                            values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::TypedPose {
                    name,
                    payload_code,
                    fields,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let bytes = protocol::encode_typed_state(
                            name,
                            *payload_code,
                            v.timestamp_us,
                            recv_ts_us,
                            fields,
                            &v.values,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::TypedFixedString64 {
                    name,
                    payload_code,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let len = (v.len as usize).min(v.data.len());
                        let value = std::str::from_utf8(&v.data[..len]).unwrap_or("");
                        let bytes = protocol::encode_typed_string_state(
                            name,
                            *payload_code,
                            v.timestamp_us,
                            recv_ts_us,
                            value,
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
                ObsSubscriber::TypedBitset1024 {
                    name,
                    payload_code,
                    sub,
                } => {
                    while let Ok(Some(sample)) = sub.receive() {
                        let v = sample.payload();
                        let byte_len = (v.count as usize).min(v.bits.len() * 8).div_ceil(8);
                        let bytes = protocol::encode_typed_bitset_state(
                            name,
                            *payload_code,
                            v.timestamp_us,
                            recv_ts_us,
                            v.ok,
                            v.start_address,
                            v.count,
                            &v.bits[..byte_len],
                        );
                        out.push(EncodedObservation {
                            bytes,
                            iox2_ts_us: v.timestamp_us,
                            recv_ts_us,
                        });
                    }
                }
            }
        }
    }

    /// Publish an action received from the algorithm client as iox2 leader state.
    /// Returns the publish timestamp in microseconds since epoch.
    pub fn publish_action(
        &self,
        channel: &str,
        state_kind: &str,
        values: &[f64],
    ) -> Result<u64, Box<dyn Error>> {
        let ts = now_us();
        for ap in &self.action_publishers {
            match ap {
                ActionPublisher::Joint {
                    channel: ch,
                    state_kind: sk,
                    publisher,
                } if ch == channel && sk == state_kind => {
                    let mut payload = JointVector15 {
                        timestamp_us: ts,
                        len: values.len().min(15) as u32,
                        values: [0.0; 15],
                    };
                    for (i, v) in values.iter().take(15).enumerate() {
                        payload.values[i] = *v;
                    }
                    publisher.send_copy(payload)?;
                    return Ok(ts);
                }
                ActionPublisher::Pose {
                    channel: ch,
                    state_kind: sk,
                    publisher,
                } if ch == channel && sk == state_kind => {
                    if values.len() != 7 {
                        return Err(
                            format!("pose action requires 7 values, got {}", values.len()).into(),
                        );
                    }
                    let mut payload = Pose7 {
                        timestamp_us: ts,
                        values: [0.0; 7],
                    };
                    payload.values.copy_from_slice(values);
                    publisher.send_copy(payload)?;
                    return Ok(ts);
                }
                ActionPublisher::Parallel {
                    channel: ch,
                    state_kind: sk,
                    publisher,
                } if ch == channel && sk == state_kind => {
                    let mut payload = ParallelVector2 {
                        timestamp_us: ts,
                        len: values.len().min(2) as u32,
                        values: [0.0; 2],
                    };
                    for (i, v) in values.iter().take(2).enumerate() {
                        payload.values[i] = *v;
                    }
                    publisher.send_copy(payload)?;
                    return Ok(ts);
                }
                _ => {}
            }
        }
        Err(format!("no publisher registered for channel={channel} state_kind={state_kind}").into())
    }

    pub fn wait(&self, duration: std::time::Duration) -> bool {
        self._node.wait(duration).is_ok()
    }
}

fn typed_state_code(payload_type: TypedStatePayload) -> u8 {
    match payload_type {
        TypedStatePayload::Scalar => protocol::TYPED_STATE_SCALAR,
        TypedStatePayload::Vector => protocol::TYPED_STATE_VECTOR,
        TypedStatePayload::ParallelVector => protocol::TYPED_STATE_PARALLEL_VECTOR,
        TypedStatePayload::Pose => protocol::TYPED_STATE_POSE,
        TypedStatePayload::FixedString64 => protocol::TYPED_STATE_FIXED_STRING64,
        TypedStatePayload::Bitset1024 => protocol::TYPED_STATE_BITSET1024,
    }
}

fn parse_state_kind(s: &str) -> Option<RobotStateKind> {
    Some(match s {
        "joint_position" => RobotStateKind::JointPosition,
        "joint_velocity" => RobotStateKind::JointVelocity,
        "joint_effort" => RobotStateKind::JointEffort,
        "end_effector_pose" => RobotStateKind::EndEffectorPose,
        "end_effector_twist" => RobotStateKind::EndEffectorTwist,
        "end_effector_wrench" => RobotStateKind::EndEffectorWrench,
        "parallel_position" => RobotStateKind::ParallelPosition,
        "parallel_velocity" => RobotStateKind::ParallelVelocity,
        "parallel_effort" => RobotStateKind::ParallelEffort,
        _ => return None,
    })
}

fn build_observation_subscribers(
    node: &Node<IpcService>,
    sources: &[ObservationSource],
) -> Result<Vec<ObsSubscriber>, Box<dyn Error>> {
    let mut out = Vec::with_capacity(sources.len());
    for source in sources {
        let topic = source.service_name();
        let service_name: ServiceName = topic.as_str().try_into()?;
        // human-readable channel name = "device/channel_type"
        let display = format!("{}/{}", source.device(), source.channel_type());
        match source {
            ObservationSource::Camera { .. } => {
                // Both recording- and preview-packets carry encoded H.264 (or
                // another codec) with EncodedPacketHeader; their queue sizes
                // and overflow behavior differ and must match the producer's
                // service definition.
                let stream = source.camera_packet_stream().unwrap_or_default();
                let packet_buffer = match stream {
                    CameraPacketStream::Preview => PREVIEW_PACKET_BUFFER,
                    CameraPacketStream::Recording => RECORDING_PACKET_BUFFER,
                };
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<[u8]>()
                    .user_header::<EncodedPacketHeader>()
                    .enable_safe_overflow(stream.safe_overflow())
                    .subscriber_max_buffer_size(packet_buffer)
                    .max_publishers(16)
                    .max_subscribers(16)
                    .max_nodes(16)
                    .open_or_create()?;
                let sub = service.subscriber_builder().create()?;
                out.push(ObsSubscriber::EncodedCamera { name: display, sub });
            }
            ObservationSource::RobotState { state_kind, .. } => {
                let parsed = parse_state_kind(state_kind)
                    .ok_or_else(|| format!("unknown state_kind: {state_kind}"))?;
                let code = protocol::state_kind_code(state_kind)
                    .ok_or_else(|| format!("unknown state_kind: {state_kind}"))?;
                match parsed {
                    RobotStateKind::JointPosition
                    | RobotStateKind::JointVelocity
                    | RobotStateKind::JointEffort => {
                        let service = node
                            .service_builder(&service_name)
                            .publish_subscribe::<JointVector15>()
                            .subscriber_max_buffer_size(STATE_BUFFER)
                            .history_size(STATE_BUFFER)
                            .max_publishers(STATE_MAX_PUBLISHERS)
                            .max_subscribers(STATE_MAX_SUBSCRIBERS)
                            .max_nodes(STATE_MAX_NODES)
                            .open_or_create()?;
                        let sub = service.subscriber_builder().create()?;
                        out.push(ObsSubscriber::Joint {
                            name: display,
                            state_code: code,
                            sub,
                        });
                    }
                    RobotStateKind::EndEffectorPose
                    | RobotStateKind::EndEffectorTwist
                    | RobotStateKind::EndEffectorWrench => {
                        let service = node
                            .service_builder(&service_name)
                            .publish_subscribe::<Pose7>()
                            .subscriber_max_buffer_size(STATE_BUFFER)
                            .history_size(STATE_BUFFER)
                            .max_publishers(STATE_MAX_PUBLISHERS)
                            .max_subscribers(STATE_MAX_SUBSCRIBERS)
                            .max_nodes(STATE_MAX_NODES)
                            .open_or_create()?;
                        let sub = service.subscriber_builder().create()?;
                        out.push(ObsSubscriber::Pose {
                            name: display,
                            state_code: code,
                            sub,
                        });
                    }
                    RobotStateKind::ParallelPosition
                    | RobotStateKind::ParallelVelocity
                    | RobotStateKind::ParallelEffort => {
                        let service = node
                            .service_builder(&service_name)
                            .publish_subscribe::<ParallelVector2>()
                            .subscriber_max_buffer_size(STATE_BUFFER)
                            .history_size(STATE_BUFFER)
                            .max_publishers(STATE_MAX_PUBLISHERS)
                            .max_subscribers(STATE_MAX_SUBSCRIBERS)
                            .max_nodes(STATE_MAX_NODES)
                            .open_or_create()?;
                        let sub = service.subscriber_builder().create()?;
                        out.push(ObsSubscriber::Parallel {
                            name: display,
                            state_code: code,
                            sub,
                        });
                    }
                    _ => {
                        return Err(
                            format!("unsupported cmd observation state_kind: {state_kind}").into(),
                        )
                    }
                }
            }
            ObservationSource::Sensor { sensor_kind, .. } => {
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<[u8]>()
                    .user_header::<SensorFrameHeader>()
                    .subscriber_max_buffer_size(SAMPLE_BUFFER)
                    .history_size(SAMPLE_BUFFER)
                    .max_publishers(SAMPLE_MAX_PUBLISHERS)
                    .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
                    .max_nodes(SAMPLE_MAX_NODES)
                    .open_or_create()?;
                let sub = service.subscriber_builder().create()?;
                out.push(ObsSubscriber::Sensor {
                    name: display,
                    sensor_kind: *sensor_kind,
                    sub,
                });
            }
            ObservationSource::TypedState {
                name,
                payload_type,
                fields,
                ..
            } => match payload_type {
                TypedStatePayload::Scalar | TypedStatePayload::Vector => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<JointVector15>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let sub = service.subscriber_builder().create()?;
                    out.push(ObsSubscriber::TypedVector {
                        name: name.clone(),
                        payload_code: typed_state_code(*payload_type),
                        fields: fields.clone(),
                        sub,
                    });
                }
                TypedStatePayload::ParallelVector => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<ParallelVector2>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let sub = service.subscriber_builder().create()?;
                    out.push(ObsSubscriber::TypedParallel {
                        name: name.clone(),
                        payload_code: typed_state_code(*payload_type),
                        fields: fields.clone(),
                        sub,
                    });
                }
                TypedStatePayload::Pose => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<Pose7>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let sub = service.subscriber_builder().create()?;
                    out.push(ObsSubscriber::TypedPose {
                        name: name.clone(),
                        payload_code: typed_state_code(*payload_type),
                        fields: fields.clone(),
                        sub,
                    });
                }
                TypedStatePayload::FixedString64 => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<FixedStringState64>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let sub = service.subscriber_builder().create()?;
                    out.push(ObsSubscriber::TypedFixedString64 {
                        name: name.clone(),
                        payload_code: typed_state_code(*payload_type),
                        sub,
                    });
                }
                TypedStatePayload::Bitset1024 => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<BitsetState1024>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let sub = service.subscriber_builder().create()?;
                    out.push(ObsSubscriber::TypedBitset1024 {
                        name: name.clone(),
                        payload_code: typed_state_code(*payload_type),
                        sub,
                    });
                }
            },
        }
    }
    Ok(out)
}

fn build_action_publishers(
    node: &Node<IpcService>,
    device: &BinaryDeviceConfig,
) -> Result<Vec<ActionPublisher>, Box<dyn Error>> {
    let mut out = Vec::new();
    for channel in &device.channels {
        if !channel.enabled {
            continue;
        }
        for state in &channel.publish_states {
            let kind_str = state.topic_suffix();
            let topic =
                channel_state_service_name(&device.bus_root, &channel.channel_type, kind_str);
            let service_name: ServiceName = topic.as_str().try_into()?;
            match state {
                RobotStateKind::JointPosition
                | RobotStateKind::JointVelocity
                | RobotStateKind::JointEffort => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<JointVector15>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let publisher = service.publisher_builder().create()?;
                    out.push(ActionPublisher::Joint {
                        channel: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        publisher,
                    });
                }
                RobotStateKind::EndEffectorPose
                | RobotStateKind::EndEffectorTwist
                | RobotStateKind::EndEffectorWrench => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<Pose7>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let publisher = service.publisher_builder().create()?;
                    out.push(ActionPublisher::Pose {
                        channel: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        publisher,
                    });
                }
                RobotStateKind::ParallelPosition
                | RobotStateKind::ParallelVelocity
                | RobotStateKind::ParallelEffort => {
                    let service = node
                        .service_builder(&service_name)
                        .publish_subscribe::<ParallelVector2>()
                        .subscriber_max_buffer_size(STATE_BUFFER)
                        .history_size(STATE_BUFFER)
                        .max_publishers(STATE_MAX_PUBLISHERS)
                        .max_subscribers(STATE_MAX_SUBSCRIBERS)
                        .max_nodes(STATE_MAX_NODES)
                        .open_or_create()?;
                    let publisher = service.publisher_builder().create()?;
                    out.push(ActionPublisher::Parallel {
                        channel: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        publisher,
                    });
                }
                _ => return Err(format!("unsupported cmd action state_kind: {kind_str}").into()),
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::CmdConfig;
    use rollio_device_cmd_core::config::CameraPacketStream;

    fn pose_cmd_device(bus_root: &str) -> BinaryDeviceConfig {
        format!(
            r#"
name = "test_cmd"
driver = "cmd"
id = "test"
bus_root = "{bus_root}"

[[channels]]
channel_type = "joint"
kind = "robot"
enabled = true
mode = "command-following"
dof = 6
publish_states = ["end_effector_pose"]
"#
        )
        .parse()
        .expect("test device config")
    }

    #[test]
    fn publish_action_accepts_seven_value_pose() {
        let device = pose_cmd_device("test_cmd_pose_ok");
        let cfg = CmdConfig::default();
        let ipc = CmdIpc::new(&device, &cfg).expect("ipc");
        let values = [0.3, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0];
        ipc.publish_action("joint", "end_effector_pose", &values)
            .expect("seven-value pose should publish");
    }

    #[test]
    fn publish_action_rejects_non_seven_value_pose() {
        let device = pose_cmd_device("test_cmd_pose_err");
        let cfg = CmdConfig::default();
        let ipc = CmdIpc::new(&device, &cfg).expect("ipc");
        let err = ipc
            .publish_action("joint", "end_effector_pose", &[0.0; 6])
            .expect_err("six-value pose should fail");
        assert!(err.to_string().contains("requires 7 values"));
    }

    #[test]
    fn preview_observation_matches_encoder_safe_overflow() {
        let device = format!("test_cmd_preview_{}_{}", std::process::id(), now_us());
        let source = ObservationSource::Camera {
            device,
            channel_type: "color".into(),
            bus_root: None,
            stream: CameraPacketStream::Preview,
        };
        let topic: ServiceName = source
            .service_name()
            .as_str()
            .try_into()
            .expect("service name");

        // Match IpcPreviewPacketSink: preview is loss-tolerant and uses the
        // iceoryx2 default safe-overflow behavior.
        let producer_node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<IpcService>()
            .expect("producer node");
        let _producer_service = producer_node
            .service_builder(&topic)
            .publish_subscribe::<[u8]>()
            .user_header::<EncodedPacketHeader>()
            .enable_safe_overflow(true)
            .subscriber_max_buffer_size(PREVIEW_PACKET_BUFFER)
            .max_publishers(16)
            .max_subscribers(16)
            .max_nodes(16)
            .open_or_create()
            .expect("encoder-compatible preview service");

        let consumer_node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<IpcService>()
            .expect("consumer node");
        let subscribers = build_observation_subscribers(&consumer_node, &[source])
            .expect("device-policy should open the existing preview service");

        assert_eq!(subscribers.len(), 1);
    }
}
