//! Per-topic relay publisher registry + the DDS→main-thread sample queue.
//!
//! For every ROS topic the bridge relays, we open one iceoryx2
//! `publish_subscribe::<[u8]>()` service named `cora/relay/<topic>` (see
//! [`cora_relay_service_name`]) carrying a [`RelayHeader`] user header. Raw CDR
//! bytes are loaned, header-stamped, and sent zero-copy to whichever P3 device
//! subscribers have attached.
//!
//! ## Threading
//!
//! The iceoryx2 `ipc` `Publisher` is built on a single-threaded `Rc` arc
//! policy, so it is **neither `Send` nor `Sync`** — it must stay on the thread
//! that created it. The cora SDK delivers relay samples on its own reader
//! threads, which cannot touch the publisher. So:
//!
//! * [`RelayPublishers`] (node + publisher map) lives entirely on the bridge's
//!   main loop thread; `ensure`/`publish`/`remove` are only ever called there.
//! * The relay closure handed to `Bridge::relay_subscribe` runs on a DDS reader
//!   thread and only copies the sample into a [`RelaySample`] and pushes it
//!   through a `crossbeam_channel::Sender` (which *is* `Send + Sync`). The main
//!   loop drains the receiver and publishes.

use std::collections::HashMap;

use crossbeam_channel::{Receiver, Sender};
use iceoryx2::prelude::*;
use rollio_bus::cora_discovery::cora_relay_service_name;
use rollio_bus::{
    RelayProfile, CORA_RELAY_MAX_NODES, CORA_RELAY_MAX_PUBLISHERS, CORA_RELAY_MAX_SUBSCRIBERS,
};
use rollio_types::messages::RelayHeader;

/// iceoryx2 publisher for one relay topic: dynamic `[u8]` payload + a
/// [`RelayHeader`] user header.
type RelayPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, [u8], RelayHeader>;

/// Bound on the in-flight relay queue. Generous: the main loop drains every
/// couple of milliseconds, but bursty topics (point clouds) can momentarily
/// back up. A full channel drops the *newest* sample (the one being enqueued)
/// with a warning — see [`RelaySender::publish`].
///
/// Worst case to keep this above: a first-subscribe of an undiscovered topic
/// stalls the main loop for up to `RELAY_DISCOVER_MS` (3s, see main.rs) while
/// `bridge.relay_subscribe` waits for discovery, during which nothing drains.
/// An already-subscribed topic producing >`RELAY_QUEUE_CAP` samples in that
/// window loses the overflow. 1024 covers ~3s of a 100 Hz IMU (~300); a dense
/// point-cloud burst is the case to watch if this is ever tuned down.
const RELAY_QUEUE_CAP: usize = 1024;

/// One relayed sample, owned (copied off the DDS reader thread's borrowed
/// buffer) so it can cross the channel.
pub struct RelaySample {
    pub ros_topic: String,
    pub ts_us: u64,
    pub bytes: Vec<u8>,
}

/// `Send + Sync` handle the relay closure (running on a DDS reader thread)
/// uses to enqueue samples for the main loop to publish.
#[derive(Clone)]
pub struct RelaySender {
    tx: Sender<RelaySample>,
}

impl RelaySender {
    /// Copy a borrowed DDS sample into the queue. Called from a DDS reader
    /// thread. Never blocks: on a full queue the sample is dropped with a
    /// warning (back-pressure must not stall the reader thread).
    pub fn publish(&self, ros_topic: &str, ts_us: u64, bytes: &[u8]) {
        let sample = RelaySample {
            ros_topic: ros_topic.to_string(),
            ts_us,
            bytes: bytes.to_vec(),
        };
        if let Err(crossbeam_channel::TrySendError::Full(s)) = self.tx.try_send(sample) {
            tracing::warn!(topic = %s.ros_topic, "relay queue full — dropping sample");
        }
    }
}

/// Registry of relay publishers keyed by ROS topic, plus the receiving end of
/// the DDS→main sample queue. Single-threaded: all methods run on the bridge
/// main loop thread.
pub struct RelayPublishers {
    node: Node<ipc::Service>,
    publishers: HashMap<String, RelayPublisher>,
    rx: Receiver<RelaySample>,
    tx: Sender<RelaySample>,
}

impl RelayPublishers {
    pub fn new(node: Node<ipc::Service>) -> Self {
        let (tx, rx) = crossbeam_channel::bounded(RELAY_QUEUE_CAP);
        Self {
            node,
            publishers: HashMap::new(),
            rx,
            tx,
        }
    }

    /// A cloneable, `Send + Sync` sender for the relay closure.
    pub fn sender(&self) -> RelaySender {
        RelaySender {
            tx: self.tx.clone(),
        }
    }

    /// Ensure a relay publisher exists for `ros_topic`. Idempotent: a second
    /// call for an already-registered topic is a no-op. On the first call it
    /// opens (or creates) the `cora/relay/<topic>` service and its publisher,
    /// sized by `profile` (camera topics use the big-frame profile so the
    /// service buffer/history match the device subscriber side).
    pub fn ensure(&mut self, ros_topic: &str, profile: RelayProfile) -> anyhow::Result<()> {
        if self.publishers.contains_key(ros_topic) {
            return Ok(());
        }

        let service_name = cora_relay_service_name(ros_topic);
        let name: ServiceName = service_name
            .as_str()
            .try_into()
            .map_err(|e| anyhow::anyhow!("bad relay service name \"{service_name}\": {e}"))?;

        let service = self
            .node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .user_header::<RelayHeader>()
            .subscriber_max_buffer_size(profile.subscriber_buffer)
            .history_size(profile.subscriber_buffer)
            .max_publishers(CORA_RELAY_MAX_PUBLISHERS)
            .max_subscribers(CORA_RELAY_MAX_SUBSCRIBERS)
            .max_nodes(CORA_RELAY_MAX_NODES)
            .open_or_create()
            .map_err(|e| anyhow::anyhow!("open_or_create relay service \"{service_name}\": {e}"))?;

        let publisher = service
            .publisher_builder()
            .initial_max_slice_len(profile.initial_max_slice_len)
            .allocation_strategy(AllocationStrategy::PowerOfTwo)
            .create()
            .map_err(|e| anyhow::anyhow!("relay publisher_builder \"{service_name}\": {e}"))?;

        self.publishers.insert(ros_topic.to_string(), publisher);
        tracing::info!(topic = ros_topic, service = %service_name, "relay publisher ready");
        Ok(())
    }

    /// Drain every queued sample and publish it on its topic's publisher.
    /// Called from the main loop. All publish errors are logged and swallowed;
    /// samples for a topic with no publisher (e.g. unsubscribed mid-flight)
    /// are dropped.
    pub fn drain(&mut self) {
        while let Ok(sample) = self.rx.try_recv() {
            self.publish_one(&sample);
        }
    }

    fn publish_one(&self, sample: &RelaySample) {
        let Some(publisher) = self.publishers.get(&sample.ros_topic) else {
            // Topic was unsubscribed after the sample was queued — drop quietly.
            return;
        };
        let loaned = match publisher.loan_slice_uninit(sample.bytes.len()) {
            Ok(loaned) => loaned,
            Err(e) => {
                tracing::warn!(topic = %sample.ros_topic, error = %e, "relay loan_slice_uninit failed");
                return;
            }
        };
        let mut loaned = loaned;
        *loaned.user_header_mut() = RelayHeader::new(sample.ts_us);
        let loaned = loaned.write_from_slice(&sample.bytes);
        if let Err(e) = loaned.send() {
            tracing::warn!(topic = %sample.ros_topic, error = %e, "relay send failed");
        }
    }

    /// Drop the relay publisher for `ros_topic`. Unknown topics are a no-op.
    pub fn remove(&mut self, ros_topic: &str) {
        if self.publishers.remove(ros_topic).is_some() {
            tracing::info!(topic = ros_topic, "relay publisher removed");
        }
    }
}

#[cfg(test)]
mod tests {
    use rollio_bus::{relay_profile_for, CORA_RELAY_BUFFER, CORA_RELAY_CAMERA_BUFFER};
    #[test]
    fn camera_leaf_selects_camera_buffer() {
        assert_eq!(
            relay_profile_for("Image").subscriber_buffer,
            CORA_RELAY_CAMERA_BUFFER
        );
        assert_eq!(
            relay_profile_for("Imu").subscriber_buffer,
            CORA_RELAY_BUFFER
        );
    }
}
