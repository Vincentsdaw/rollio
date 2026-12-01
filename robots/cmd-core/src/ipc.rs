//! iceoryx2 service-factory builders shared by both cmd drivers.
//!
//! These open services with the project's standard `STATE_*` /
//! `PREVIEW_PACKET_*` params so subsequent `open_or_create` calls from the
//! algorithm (and from the rollio fleet) match.

use crate::config::{CameraPacketStream, ObservationSource, TypedStatePayload};
use crate::state_kind::parse_state_kind;
use iceoryx2::prelude::*;
use iceoryx2::service::ipc::Service as IpcService;
use iceoryx2::service::port_factory::publish_subscribe::PortFactory;
use rollio_bus::{
    channel_state_service_name, PREVIEW_PACKET_BUFFER, RECORDING_PACKET_BUFFER, SAMPLE_BUFFER,
    SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS, SAMPLE_MAX_SUBSCRIBERS, STATE_BUFFER, STATE_MAX_NODES,
    STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{BinaryDeviceConfig, RobotStateKind, SensorStateKind};
use rollio_types::messages::{
    BitsetState1024, EncodedPacketHeader, FixedStringState64, JointVector15, ParallelVector2,
    Pose7, SensorFrameHeader,
};
use std::error::Error;

/// One opened observation service, ready for the binary to attach a subscriber to.
pub enum ObservationService {
    EncodedCamera {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, [u8], EncodedPacketHeader>,
    },
    Joint {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, JointVector15, ()>,
    },
    Pose {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, Pose7, ()>,
    },
    Parallel {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, ParallelVector2, ()>,
    },
    Sensor {
        display_name: String,
        source: ObservationSource,
        sensor_kind: SensorStateKind,
        factory: PortFactory<IpcService, [u8], SensorFrameHeader>,
    },
    TypedVector {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, JointVector15, ()>,
    },
    TypedParallel {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, ParallelVector2, ()>,
    },
    TypedPose {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, Pose7, ()>,
    },
    TypedFixedString64 {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, FixedStringState64, ()>,
    },
    TypedBitset1024 {
        display_name: String,
        source: ObservationSource,
        factory: PortFactory<IpcService, BitsetState1024, ()>,
    },
}

/// One opened action service. Holds the factory so the service stays open with
/// the right params for the algorithm to discover via `open_or_create`.
pub enum ActionService {
    Joint {
        channel_type: String,
        state_kind: String,
        factory: PortFactory<IpcService, JointVector15, ()>,
    },
    Pose {
        channel_type: String,
        state_kind: String,
        factory: PortFactory<IpcService, Pose7, ()>,
    },
    Parallel {
        channel_type: String,
        state_kind: String,
        factory: PortFactory<IpcService, ParallelVector2, ()>,
    },
}

/// Open every observation service listed in the config. The caller is
/// responsible for creating subscribers from the returned factories (or for
/// just holding them open, in cmd-native's case).
pub fn open_observation_services(
    node: &Node<IpcService>,
    sources: &[ObservationSource],
) -> Result<Vec<ObservationService>, Box<dyn Error>> {
    let mut out = Vec::with_capacity(sources.len());
    for source in sources {
        let topic = source.service_name();
        let service_name: ServiceName = topic.as_str().try_into()?;
        let display = format!("{}/{}", source.device(), source.channel_type());
        match source {
            ObservationSource::Camera { .. } => {
                let stream = source.camera_packet_stream().unwrap_or_default();
                let packet_buffer = match stream {
                    CameraPacketStream::Preview => PREVIEW_PACKET_BUFFER,
                    CameraPacketStream::Recording => RECORDING_PACKET_BUFFER,
                };
                let factory = node
                    .service_builder(&service_name)
                    .publish_subscribe::<[u8]>()
                    .user_header::<EncodedPacketHeader>()
                    .enable_safe_overflow(stream.safe_overflow())
                    .subscriber_max_buffer_size(packet_buffer)
                    .max_publishers(16)
                    .max_subscribers(16)
                    .max_nodes(16)
                    .open_or_create()?;
                out.push(ObservationService::EncodedCamera {
                    display_name: display,
                    source: source.clone(),
                    factory,
                });
            }
            ObservationSource::RobotState { state_kind, .. } => {
                let parsed = parse_state_kind(state_kind)
                    .ok_or_else(|| format!("unknown state_kind: {state_kind}"))?;
                match parsed {
                    RobotStateKind::JointPosition
                    | RobotStateKind::JointVelocity
                    | RobotStateKind::JointEffort => {
                        let factory = state_service_builder::<JointVector15>(node, &service_name)?;
                        out.push(ObservationService::Joint {
                            display_name: display,
                            source: source.clone(),
                            factory,
                        });
                    }
                    RobotStateKind::EndEffectorPose
                    | RobotStateKind::EndEffectorTwist
                    | RobotStateKind::EndEffectorWrench => {
                        let factory = state_service_builder::<Pose7>(node, &service_name)?;
                        out.push(ObservationService::Pose {
                            display_name: display,
                            source: source.clone(),
                            factory,
                        });
                    }
                    RobotStateKind::ParallelPosition
                    | RobotStateKind::ParallelVelocity
                    | RobotStateKind::ParallelEffort => {
                        let factory =
                            state_service_builder::<ParallelVector2>(node, &service_name)?;
                        out.push(ObservationService::Parallel {
                            display_name: display,
                            source: source.clone(),
                            factory,
                        });
                    }
                    _ => {
                        return Err(format!(
                            "unsupported cmd observation state_kind: {state_kind}"
                        )
                        .into());
                    }
                }
            }
            ObservationSource::Sensor { sensor_kind, .. } => {
                let factory = node
                    .service_builder(&service_name)
                    .publish_subscribe::<[u8]>()
                    .user_header::<SensorFrameHeader>()
                    .subscriber_max_buffer_size(SAMPLE_BUFFER)
                    .history_size(SAMPLE_BUFFER)
                    .max_publishers(SAMPLE_MAX_PUBLISHERS)
                    .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
                    .max_nodes(SAMPLE_MAX_NODES)
                    .open_or_create()?;
                out.push(ObservationService::Sensor {
                    display_name: display,
                    source: source.clone(),
                    sensor_kind: *sensor_kind,
                    factory,
                });
            }
            ObservationSource::TypedState {
                name, payload_type, ..
            } => match payload_type {
                TypedStatePayload::Scalar | TypedStatePayload::Vector => {
                    let factory = state_service_builder::<JointVector15>(node, &service_name)?;
                    out.push(ObservationService::TypedVector {
                        display_name: name.clone(),
                        source: source.clone(),
                        factory,
                    });
                }
                TypedStatePayload::ParallelVector => {
                    let factory = state_service_builder::<ParallelVector2>(node, &service_name)?;
                    out.push(ObservationService::TypedParallel {
                        display_name: name.clone(),
                        source: source.clone(),
                        factory,
                    });
                }
                TypedStatePayload::Pose => {
                    let factory = state_service_builder::<Pose7>(node, &service_name)?;
                    out.push(ObservationService::TypedPose {
                        display_name: name.clone(),
                        source: source.clone(),
                        factory,
                    });
                }
                TypedStatePayload::FixedString64 => {
                    let factory = state_service_builder::<FixedStringState64>(node, &service_name)?;
                    out.push(ObservationService::TypedFixedString64 {
                        display_name: name.clone(),
                        source: source.clone(),
                        factory,
                    });
                }
                TypedStatePayload::Bitset1024 => {
                    let factory = state_service_builder::<BitsetState1024>(node, &service_name)?;
                    out.push(ObservationService::TypedBitset1024 {
                        display_name: name.clone(),
                        source: source.clone(),
                        factory,
                    });
                }
            },
        }
    }
    Ok(out)
}

/// Open every action (leader-state) service implied by the device's
/// configured channels × `publish_states`. cmd will create publishers from
/// these; cmd-native just holds them open so the algorithm's
/// `open_or_create` matches.
pub fn open_action_services(
    node: &Node<IpcService>,
    device: &BinaryDeviceConfig,
) -> Result<Vec<ActionService>, Box<dyn Error>> {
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
                    let factory = state_service_builder::<JointVector15>(node, &service_name)?;
                    out.push(ActionService::Joint {
                        channel_type: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        factory,
                    });
                }
                RobotStateKind::EndEffectorPose
                | RobotStateKind::EndEffectorTwist
                | RobotStateKind::EndEffectorWrench => {
                    let factory = state_service_builder::<Pose7>(node, &service_name)?;
                    out.push(ActionService::Pose {
                        channel_type: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        factory,
                    });
                }
                RobotStateKind::ParallelPosition
                | RobotStateKind::ParallelVelocity
                | RobotStateKind::ParallelEffort => {
                    let factory = state_service_builder::<ParallelVector2>(node, &service_name)?;
                    out.push(ActionService::Parallel {
                        channel_type: channel.channel_type.clone(),
                        state_kind: kind_str.to_string(),
                        factory,
                    });
                }
                _ => {
                    return Err(format!("unsupported cmd action state_kind: {kind_str}").into());
                }
            }
        }
    }
    Ok(out)
}

fn state_service_builder<T: std::fmt::Debug + ZeroCopySend + 'static>(
    node: &Node<IpcService>,
    service_name: &ServiceName,
) -> Result<PortFactory<IpcService, T, ()>, Box<dyn Error>> {
    Ok(node
        .service_builder(service_name)
        .publish_subscribe::<T>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?)
}
