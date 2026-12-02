//! Shared client for the rollio cora bridge (`rollio-cora-bridge`).
//!
//! Every cora device (imu / tactile / gripper / button / metadata) talks to
//! the single bridge process through this crate instead of touching DDS:
//!
//! * [`CoraBridgeClient`] wraps the two iceoryx2 request-response services the
//!   bridge serves — `cora/bridge/list` (discovery snapshot) and
//!   `cora/bridge/relay` (reference-counted relay subscribe / unsubscribe).
//! * [`RelaySubscriber`] subscribes to one `cora/relay/<topic>` pub/sub stream
//!   and yields each raw-CDR frame (`[u8]` payload + [`RelayHeader`] ts) for the
//!   device to decode locally.
//!
//! The bridge owns the DDS domain, QoS and participant; devices only name a ROS
//! topic. A device's lifecycle is: `connect` → `relay_subscribe(topic)` → open
//! a [`RelaySubscriber`] → poll + decode → `relay_unsubscribe(topic)` on exit.

use std::time::{Duration, Instant};

use iceoryx2::port::client::Client;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;

use rollio_bus::cora_discovery::{
    cora_relay_service_name, decode_discovered_topics, DiscoveredTopicDto,
};
use rollio_bus::{
    CORA_BRIDGE_IDR_SERVICE, CORA_BRIDGE_LIST_SERVICE, CORA_BRIDGE_MAX_CLIENTS,
    CORA_BRIDGE_MAX_NODES, CORA_BRIDGE_MAX_SERVERS, CORA_BRIDGE_RELAY_SERVICE,
    CORA_RELAY_MAX_NODES, CORA_RELAY_MAX_PUBLISHERS, CORA_RELAY_MAX_SUBSCRIBERS,
};
use rollio_types::messages::{
    CoraIdrRequest, CoraIdrResponse, CoraListTopicsRequest, CoraListTopicsResponse, CoraRelayOp,
    CoraRelayRequest, CoraRelayResponse, RelayHeader,
};
use thiserror::Error;

/// Default round-trip deadline for a single bridge RPC.
pub const DEFAULT_RPC_TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Debug, Error)]
pub enum ClientError {
    #[error("iceoryx2 node/service setup failed: {0}")]
    Setup(String),
    /// No bridge is currently serving the RPC (its server has no connection).
    /// Callers like `probe` treat this as "no cora topics" rather than a crash.
    #[error("cora bridge is not running (no server connection on {0})")]
    BridgeUnavailable(&'static str),
    #[error("bridge RPC send failed on {service}: {detail}")]
    Send {
        service: &'static str,
        detail: String,
    },
    #[error("bridge RPC receive failed on {service}: {detail}")]
    Receive {
        service: &'static str,
        detail: String,
    },
    #[error("timed out after {0:?} waiting for a bridge response")]
    Timeout(Duration),
    #[error("bridge rejected relay {op:?} for \"{topic}\" (status {status})")]
    RelayRejected {
        op: CoraRelayOp,
        topic: String,
        status: i32,
    },
    #[error("bridge rejected IDR request for target \"{target}\" (status {status})")]
    IdrRejected { target: String, status: i32 },
    #[error("bridge returned an undecodable discovery snapshot: {0}")]
    BadSnapshot(String),
}

pub type Result<T> = std::result::Result<T, ClientError>;

type ListClient = Client<ipc::Service, CoraListTopicsRequest, (), CoraListTopicsResponse, ()>;
type RelayClient = Client<ipc::Service, CoraRelayRequest, (), CoraRelayResponse, ()>;
type IdrClient = Client<ipc::Service, CoraIdrRequest, (), CoraIdrResponse, ()>;

/// One raw-CDR relay frame handed to the device's decode callback. `bytes`
/// borrows the iceoryx2 sample for the duration of the callback — decode
/// inline; do not stash the slice.
pub struct RelayFrame<'a> {
    /// Bridge DDS-reader receive timestamp (µs since UNIX epoch).
    pub ts_us: u64,
    /// Full CDR payload, including the 4-byte encapsulation header.
    pub bytes: &'a [u8],
}

/// Client over the bridge's two control RPC services. Owns its own iceoryx2
/// node; [`RelaySubscriber`]s are opened from the same node so a device process
/// runs a single iceoryx2 participant.
pub struct CoraBridgeClient {
    node: Node<ipc::Service>,
    list: ListClient,
    relay: RelayClient,
    idr: IdrClient,
}

impl CoraBridgeClient {
    /// Open the node and both RPC clients. Signal handling is disabled on the
    /// node so it never competes with a device's own `signal-hook` handlers.
    pub fn connect() -> Result<Self> {
        let node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()
            .map_err(|e| ClientError::Setup(format!("NodeBuilder: {e}")))?;

        let list = open_list_client(&node)?;
        let relay = open_relay_client(&node)?;
        let idr = open_idr_client(&node)?;
        Ok(Self {
            node,
            list,
            relay,
            idr,
        })
    }

    /// Ask the bridge to force the next H.264 frame to be an IDR keyframe.
    /// `target` selects the camera (`""` = all). Returns
    /// [`ClientError::BridgeUnavailable`] when no bridge is connected.
    pub fn request_idr(&self, target: &str, timeout: Duration) -> Result<()> {
        let pending = self
            .idr
            .send_copy(CoraIdrRequest::new(target))
            .map_err(|e| ClientError::Send {
                service: CORA_BRIDGE_IDR_SERVICE,
                detail: e.to_string(),
            })?;
        if pending.number_of_server_connections() == 0 {
            return Err(ClientError::BridgeUnavailable(CORA_BRIDGE_IDR_SERVICE));
        }
        let started = Instant::now();
        loop {
            match pending.receive().map_err(|e| ClientError::Receive {
                service: CORA_BRIDGE_IDR_SERVICE,
                detail: e.to_string(),
            })? {
                Some(resp) => {
                    let resp: CoraIdrResponse = *resp;
                    return if resp.is_ok() {
                        Ok(())
                    } else {
                        Err(ClientError::IdrRejected {
                            target: target.to_string(),
                            status: resp.status,
                        })
                    };
                }
                None => self.tick(started, timeout)?,
            }
        }
    }

    /// The underlying node, so callers can `node.wait(..)` between polls.
    pub fn node(&self) -> &Node<ipc::Service> {
        &self.node
    }

    /// Fetch the bridge's current discovery snapshot. Returns
    /// [`ClientError::BridgeUnavailable`] when no bridge is connected so the
    /// caller (`probe`) can degrade to an empty list per design §7.
    pub fn list_topics(&self, timeout: Duration) -> Result<Vec<DiscoveredTopicDto>> {
        let pending = self
            .list
            .send_copy(CoraListTopicsRequest::new())
            .map_err(|e| ClientError::Send {
                service: CORA_BRIDGE_LIST_SERVICE,
                detail: e.to_string(),
            })?;
        if pending.number_of_server_connections() == 0 {
            return Err(ClientError::BridgeUnavailable(CORA_BRIDGE_LIST_SERVICE));
        }

        let started = Instant::now();
        loop {
            match pending.receive().map_err(|e| ClientError::Receive {
                service: CORA_BRIDGE_LIST_SERVICE,
                detail: e.to_string(),
            })? {
                Some(resp) => {
                    return decode_discovered_topics(resp.as_str())
                        .map_err(|e| ClientError::BadSnapshot(e.to_string()));
                }
                None => self.tick(started, timeout)?,
            }
        }
    }

    /// Reference-counted relay subscribe: ask the bridge to start (or bump the
    /// refcount on) a raw-CDR reader for `ros_topic`.
    pub fn relay_subscribe(&self, ros_topic: &str, timeout: Duration) -> Result<()> {
        self.relay_op(ros_topic, CoraRelayOp::Subscribe, timeout)
    }

    /// Reference-counted relay unsubscribe; the bridge tears the reader down on
    /// the last unsubscribe.
    pub fn relay_unsubscribe(&self, ros_topic: &str, timeout: Duration) -> Result<()> {
        self.relay_op(ros_topic, CoraRelayOp::Unsubscribe, timeout)
    }

    fn relay_op(&self, ros_topic: &str, op: CoraRelayOp, timeout: Duration) -> Result<()> {
        let pending = self
            .relay
            .send_copy(CoraRelayRequest::new(ros_topic, op))
            .map_err(|e| ClientError::Send {
                service: CORA_BRIDGE_RELAY_SERVICE,
                detail: e.to_string(),
            })?;
        if pending.number_of_server_connections() == 0 {
            return Err(ClientError::BridgeUnavailable(CORA_BRIDGE_RELAY_SERVICE));
        }

        let started = Instant::now();
        loop {
            match pending.receive().map_err(|e| ClientError::Receive {
                service: CORA_BRIDGE_RELAY_SERVICE,
                detail: e.to_string(),
            })? {
                Some(resp) => {
                    let resp: CoraRelayResponse = *resp;
                    return if resp.is_ok() {
                        Ok(())
                    } else {
                        Err(ClientError::RelayRejected {
                            op,
                            topic: ros_topic.to_string(),
                            status: resp.status,
                        })
                    };
                }
                None => self.tick(started, timeout)?,
            }
        }
    }

    /// One wait step of an RPC poll loop: enforce the deadline, then park the
    /// node briefly so we are not a busy spin.
    fn tick(&self, started: Instant, timeout: Duration) -> Result<()> {
        if started.elapsed() > timeout {
            return Err(ClientError::Timeout(timeout));
        }
        // Interrupt / termination just ends the wait early; the deadline check
        // above is what actually bounds the loop.
        let _ = self.node.wait(Duration::from_millis(2));
        Ok(())
    }
}

/// Subscriber over one `cora/relay/<topic>` raw-CDR stream. Opened from a
/// [`CoraBridgeClient`]'s node; its service attributes must match the bridge's
/// relay publisher exactly (`[u8]` + [`RelayHeader`] + `CORA_RELAY_*` caps).
pub struct RelaySubscriber {
    subscriber: Subscriber<ipc::Service, [u8], RelayHeader>,
    ros_topic: String,
}

impl RelaySubscriber {
    /// Open a relay subscriber using the sensor-default capacity profile.
    pub fn open(node: &Node<ipc::Service>, ros_topic: &str) -> Result<Self> {
        Self::open_with_profile(node, ros_topic, rollio_bus::relay_profile_for(""))
    }

    /// Open a relay subscriber with an explicit capacity `profile`. The
    /// `subscriber_buffer` must match the bridge publisher's profile for this
    /// topic (see [`rollio_bus::relay_profile_for`]).
    pub fn open_with_profile(
        node: &Node<ipc::Service>,
        ros_topic: &str,
        profile: rollio_bus::RelayProfile,
    ) -> Result<Self> {
        let service_name = cora_relay_service_name(ros_topic);
        let name: ServiceName = service_name.as_str().try_into().map_err(|e| {
            ClientError::Setup(format!("bad relay service \"{service_name}\": {e}"))
        })?;
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .user_header::<RelayHeader>()
            .subscriber_max_buffer_size(profile.subscriber_buffer)
            .history_size(profile.subscriber_buffer)
            .max_publishers(CORA_RELAY_MAX_PUBLISHERS)
            .max_subscribers(CORA_RELAY_MAX_SUBSCRIBERS)
            .max_nodes(CORA_RELAY_MAX_NODES)
            .open_or_create()
            .map_err(|e| {
                ClientError::Setup(format!(
                    "open_or_create relay service \"{service_name}\": {e}"
                ))
            })?;
        let subscriber = service
            .subscriber_builder()
            .create()
            .map_err(|e| ClientError::Setup(format!("relay subscriber_builder: {e}")))?;
        Ok(Self {
            subscriber,
            ros_topic: ros_topic.to_string(),
        })
    }

    pub fn ros_topic(&self) -> &str {
        &self.ros_topic
    }

    /// Drain every queued relay frame, invoking `f` with a borrowed view of
    /// each. Returns the number of frames delivered, or a receive error.
    pub fn poll(&self, mut f: impl FnMut(RelayFrame<'_>)) -> Result<usize> {
        let mut n = 0;
        while let Some(sample) = self
            .subscriber
            .receive()
            .map_err(|e| ClientError::Receive {
                service: "cora/relay",
                detail: e.to_string(),
            })?
        {
            f(RelayFrame {
                ts_us: sample.user_header().ts_us,
                bytes: sample.payload(),
            });
            n += 1;
        }
        Ok(n)
    }
}

fn open_list_client(node: &Node<ipc::Service>) -> Result<ListClient> {
    let name: ServiceName = CORA_BRIDGE_LIST_SERVICE
        .try_into()
        .map_err(|e| ClientError::Setup(format!("bad list service name: {e}")))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraListTopicsRequest, CoraListTopicsResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| ClientError::Setup(format!("open_or_create list service: {e}")))?;
    service
        .client_builder()
        .create()
        .map_err(|e| ClientError::Setup(format!("list client_builder: {e}")))
}

fn open_relay_client(node: &Node<ipc::Service>) -> Result<RelayClient> {
    let name: ServiceName = CORA_BRIDGE_RELAY_SERVICE
        .try_into()
        .map_err(|e| ClientError::Setup(format!("bad relay service name: {e}")))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraRelayRequest, CoraRelayResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| ClientError::Setup(format!("open_or_create relay service: {e}")))?;
    service
        .client_builder()
        .create()
        .map_err(|e| ClientError::Setup(format!("relay client_builder: {e}")))
}

fn open_idr_client(node: &Node<ipc::Service>) -> Result<IdrClient> {
    let name: ServiceName = CORA_BRIDGE_IDR_SERVICE
        .try_into()
        .map_err(|e| ClientError::Setup(format!("bad idr service name: {e}")))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraIdrRequest, CoraIdrResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| ClientError::Setup(format!("open_or_create idr service: {e}")))?;
    service
        .client_builder()
        .create()
        .map_err(|e| ClientError::Setup(format!("idr client_builder: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_bus::cora_discovery::{decode_discovered_topics, DiscoveredTopicDto};

    #[test]
    fn camera_profile_roundtrips_a_large_frame() {
        use iceoryx2::prelude::*;
        use rollio_bus::cora_discovery::cora_relay_service_name;
        use rollio_bus::relay_profile_for;
        use rollio_types::messages::RelayHeader;

        let topic = "/test/camera/roundtrip/left/image";
        let profile = relay_profile_for("Image");
        let node = NodeBuilder::new()
            .signal_handling_mode(SignalHandlingMode::Disabled)
            .create::<ipc::Service>()
            .unwrap();

        let name: ServiceName = cora_relay_service_name(topic).as_str().try_into().unwrap();
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .user_header::<RelayHeader>()
            .subscriber_max_buffer_size(profile.subscriber_buffer)
            .history_size(profile.subscriber_buffer)
            .max_publishers(rollio_bus::CORA_RELAY_MAX_PUBLISHERS)
            .max_subscribers(rollio_bus::CORA_RELAY_MAX_SUBSCRIBERS)
            .max_nodes(rollio_bus::CORA_RELAY_MAX_NODES)
            .open_or_create()
            .unwrap();
        let publisher = service
            .publisher_builder()
            .initial_max_slice_len(profile.initial_max_slice_len)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .unwrap();

        let sub = RelaySubscriber::open_with_profile(&node, topic, profile).unwrap();

        let frame = vec![0xABu8; 460_800];
        let loaned = publisher.loan_slice_uninit(frame.len()).unwrap();
        let mut loaned = loaned;
        *loaned.user_header_mut() = RelayHeader::new(42);
        loaned.write_from_slice(&frame).send().unwrap();

        let mut got = 0usize;
        let mut seen_len = 0usize;
        let n = sub
            .poll(|f| {
                got += 1;
                seen_len = f.bytes.len();
                assert_eq!(f.ts_us, 42);
            })
            .unwrap();
        assert_eq!(n, 1);
        assert_eq!(got, 1);
        assert_eq!(seen_len, 460_800);
    }

    #[test]
    fn decodes_known_snapshot_json() {
        let json = r#"[{"topic":"/robot/imu/head/data","dds_type":"Imu","reliable":true}]"#;
        let topics = decode_discovered_topics(json).expect("decode");
        assert_eq!(
            topics,
            vec![DiscoveredTopicDto {
                topic: "/robot/imu/head/data".to_string(),
                dds_type: "Imu".to_string(),
                reliable: true,
            }]
        );
    }
}
