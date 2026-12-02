//! rollio-cora-bridge: a single cora SDK DDS participant that mirrors the whole
//! DDS discovery graph onto iceoryx2 and relays raw-CDR samples for any ROS
//! topic a P3 device subscribes to.
//!
//! Two iceoryx2 request-response services drive it:
//!
//! * `cora/bridge/list` — returns the current discovery snapshot as a JSON
//!   array of `DiscoveredTopicDto`.
//! * `cora/bridge/relay` — subscribe / unsubscribe a ROS topic for relaying.
//!   On subscribe the bridge opens a `cora/relay/<topic>` publisher and starts
//!   a raw-CDR DDS reader whose samples are forwarded to it.
//!
//! The `run` loop is single-threaded: it drains both RPC servers and sleeps a
//! couple of milliseconds. Relay sample delivery happens on the cora SDK reader
//! threads via the closure handed to `Bridge::relay_subscribe`.

mod bridge;
mod ffi;
mod relay;

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

use clap::{Args, Parser, Subcommand};
use iceoryx2::port::server::Server;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::*;

use rollio_bus::cora_discovery::{encode_discovered_topics, resolve_dds_domain_id};
use rollio_bus::{
    CORA_BRIDGE_IDR_SERVICE, CORA_BRIDGE_LIST_SERVICE, CORA_BRIDGE_MAX_CLIENTS,
    CORA_BRIDGE_MAX_NODES, CORA_BRIDGE_MAX_SERVERS, CORA_BRIDGE_RELAY_SERVICE,
    EPISODE_STATUS_MAX_NODES, EPISODE_STATUS_MAX_PUBLISHERS, EPISODE_STATUS_MAX_SUBSCRIBERS,
    EPISODE_STATUS_SERVICE,
};
use rollio_types::messages::{
    CoraIdrRequest, CoraIdrResponse, CoraListTopicsRequest, CoraListTopicsResponse, CoraRelayOp,
    CoraRelayRequest, CoraRelayResponse, EpisodeState, EpisodeStatus,
};

use crate::bridge::Bridge;
use crate::relay::RelayPublishers;

/// How long the DDS side waits for a topic to be discovered on the first
/// subscribe before giving up. Long enough to tolerate startup-order races.
const RELAY_DISCOVER_MS: u32 = 3000;
/// How long an IDR request waits for the cora RPC server to match + respond.
/// Blocks the main loop for at most this long; the RPCClient stays matched
/// after the first request, so steady-state IDRs return fast.
const IDR_REQUEST_TIMEOUT_MS: u32 = 2000;

type ListServer = Server<ipc::Service, CoraListTopicsRequest, (), CoraListTopicsResponse, ()>;
type RelayServer = Server<ipc::Service, CoraRelayRequest, (), CoraRelayResponse, ()>;
type IdrServer = Server<ipc::Service, CoraIdrRequest, (), CoraIdrResponse, ()>;
type EpisodeStatusSubscriber = Subscriber<ipc::Service, EpisodeStatus, ()>;

#[derive(Debug, Parser)]
#[command(name = "rollio-cora-bridge")]
#[command(about = "rollio single-participant cora bridge: DDS discovery + raw-CDR relay")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Run the bridge: serve list/relay RPC and relay subscribed topics.
    Run(RunArgs),
    /// P2b acceptance harness: in-process discovery + raw-CDR relay smoke test
    /// against the live robot, bypassing iceoryx2 (talks straight to `Bridge`).
    Selftest(SelftestArgs),
}

#[derive(Debug, Clone, Args)]
struct RunArgs {
    /// DDS domain id. Defaults to the resolved rollio domain (env / framework
    /// config / ROS_DOMAIN_ID, else 0).
    #[arg(long)]
    domain_id: Option<i32>,
    /// cora SDK participant name.
    #[arg(long, default_value = "rollio_cora_bridge")]
    participant_name: String,
    /// Mirror the controller's `control/episode-status` onto the Cora DDS topic
    /// `rt/web_recorder/states` (std_msgs/String). Enabled by the controller
    /// when `[cora-bridge] publish-episode-state = true`.
    #[arg(long)]
    publish_recorder_state: bool,
}

/// Arguments for the `selftest` P2b acceptance harness.
#[derive(Debug, Clone, Args)]
struct SelftestArgs {
    /// DDS domain id. Defaults to the resolved rollio domain (env / framework
    /// config / ROS_DOMAIN_ID, else 0). The target robot runs domain 0, so
    /// pass `--domain-id 0` there.
    #[arg(long)]
    domain_id: Option<i32>,
    /// cora SDK participant name.
    #[arg(long, default_value = "rollio_cora_bridge_selftest")]
    participant_name: String,
    /// Seconds to wait for DDS discovery before listing topics.
    #[arg(long, default_value_t = 6)]
    discover_secs: u64,
    /// ROS topic to relay-test.
    #[arg(long, default_value = "/robot/imu/head/data")]
    topic: String,
    /// Seconds to count relay samples for.
    #[arg(long, default_value_t = 3)]
    relay_secs: u64,
}

fn main() -> anyhow::Result<()> {
    init_tracing();
    let cli = Cli::parse();
    match cli.command {
        Command::Run(args) => run(args),
        Command::Selftest(args) => selftest(args),
    }
}

fn init_tracing() {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();
}

fn run(args: RunArgs) -> anyhow::Result<()> {
    let domain_id = args.domain_id.unwrap_or_else(resolve_dds_domain_id);
    let participant_name = args.participant_name;

    let bridge = Bridge::new(domain_id, &participant_name)?;

    let node = NodeBuilder::new()
        .create::<ipc::Service>()
        .map_err(|e| anyhow::anyhow!("NodeBuilder failed: {e}"))?;

    // Build both RPC servers from the node BEFORE the node is moved into the
    // relay registry. The servers retain their own (shared) node handle, so
    // they keep working after `node` is moved.
    let list_server = open_list_server(&node)?;
    let relay_server = open_relay_server(&node)?;
    let idr_server = open_idr_server(&node)?;

    // Reverse direction (optional): subscribe to the controller's
    // `control/episode-status` so the main loop can mirror the collection state
    // onto Cora DDS `rt/web_recorder/states`. Built from `&node` BEFORE the node
    // is moved into the relay registry, like the RPC servers above.
    let status_subscriber = if args.publish_recorder_state {
        Some(open_episode_status_subscriber(&node)?)
    } else {
        None
    };
    let mut last_state: Option<EpisodeState> = None;

    // The relay registry owns the node so it can open per-topic publishers on
    // demand from the same participant. It is single-threaded (publishers are
    // not `Send`); the DDS reader threads feed it through its sender.
    let mut relay = RelayPublishers::new(node);

    // `flag::register` sets the flag to TRUE on signal, so this is a "stop"
    // flag: SIGINT/SIGTERM flip it true and the loop exits.
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))
        .map_err(|e| anyhow::anyhow!("register SIGINT: {e}"))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))
        .map_err(|e| anyhow::anyhow!("register SIGTERM: {e}"))?;

    tracing::info!(
        domain_id,
        participant = %participant_name,
        list_service = CORA_BRIDGE_LIST_SERVICE,
        relay_service = CORA_BRIDGE_RELAY_SERVICE,
        "cora bridge running"
    );

    while !stop.load(Ordering::Acquire) {
        drain_list(&list_server, &bridge)?;
        drain_relay(&relay_server, &bridge, &mut relay)?;
        drain_idr(&idr_server, &bridge)?;
        // Mirror the latest episode-collection state onto Cora DDS. The
        // controller keeps republishing status while recording (to refresh
        // elapsed_ms), so dedupe on `state` and only write on a transition.
        if let Some(sub) = &status_subscriber {
            drain_episode_status(sub, &bridge, &mut last_state)?;
        }
        // Publish everything the DDS reader threads queued since last tick.
        relay.drain();
        // 5ms tick (~200Hz) — well above the max ~100Hz source rate, so relay
        // latency stays sub-frame while the idle-wake spin halves vs 2ms. The
        // relay queue (RELAY_QUEUE_CAP) absorbs any burst between ticks.
        std::thread::sleep(Duration::from_millis(5));
    }

    tracing::info!("cora bridge shutting down");
    // Dropping the bridge destroys the participant (C side tears down readers
    // first) so no further samples can be queued; then drop the relay registry
    // (and its publishers).
    drop(bridge);
    drop(relay);
    Ok(())
}

/// P2b live acceptance harness. Talks straight to the [`Bridge`] safe wrapper
/// (no iceoryx2): waits for DDS discovery, dumps the full discovery snapshot,
/// then relay-subscribes one topic and counts raw-CDR samples. Exits non-zero
/// unless discovery found topics AND the relay received samples.
fn selftest(args: SelftestArgs) -> anyhow::Result<()> {
    let domain_id = args.domain_id.unwrap_or_else(resolve_dds_domain_id);
    let participant_name = args.participant_name;

    let bridge = Bridge::new(domain_id, &participant_name)?;

    tracing::info!(
        domain_id,
        participant = %participant_name,
        discover_secs = args.discover_secs,
        "selftest: waiting for DDS discovery"
    );
    std::thread::sleep(Duration::from_secs(args.discover_secs));

    let topics = bridge.list_topics();
    tracing::info!(count = topics.len(), "discovered {} topics", topics.len());
    for t in &topics {
        tracing::info!(topic = %t.topic, dds_type = %t.dds_type, reliable = t.reliable, "discovered");
    }

    // Relay test: count samples and bytes delivered on the cora reader thread.
    let counter = Arc::new(AtomicU64::new(0));
    let bytes = Arc::new(AtomicU64::new(0));
    let cb: bridge::SampleCb = Arc::new({
        let n = counter.clone();
        let b = bytes.clone();
        move |_t: &str, _ts: u64, data: &[u8]| {
            n.fetch_add(1, Ordering::Relaxed);
            b.fetch_add(data.len() as u64, Ordering::Relaxed);
        }
    });

    let relay_err = match bridge.relay_subscribe(&args.topic, RELAY_DISCOVER_MS, cb) {
        Ok(()) => {
            tracing::info!(topic = %args.topic, "selftest: relay subscribed");
            std::thread::sleep(Duration::from_secs(args.relay_secs));
            None
        }
        Err(e) => {
            // The discovery half is independently valuable: report it (already
            // logged above) but remember the failure for the exit code.
            tracing::error!(topic = %args.topic, error = %e, "selftest: relay subscribe failed");
            Some(e)
        }
    };

    let samples = counter.load(Ordering::Relaxed);
    let total_bytes = bytes.load(Ordering::Relaxed);
    let avg = total_bytes.checked_div(samples).unwrap_or(0);
    tracing::info!(
        topic = %args.topic,
        samples,
        bytes = total_bytes,
        avg_bytes = avg,
        secs = args.relay_secs,
        "relay topic={} received {} samples, {} bytes in {}s (avg {} bytes/sample)",
        args.topic,
        samples,
        total_bytes,
        args.relay_secs,
        avg
    );

    bridge.relay_unsubscribe(&args.topic).ok();

    if let Some(e) = relay_err {
        return Err(anyhow::anyhow!("selftest relay subscribe failed: {e}"));
    }

    if !topics.is_empty() && samples > 0 {
        tracing::info!("SELFTEST PASS");
        Ok(())
    } else {
        tracing::warn!(
            discovered = topics.len(),
            samples,
            "SELFTEST INCOMPLETE: discovered={} samples={}",
            topics.len(),
            samples
        );
        Err(anyhow::anyhow!(
            "SELFTEST INCOMPLETE: discovered={} samples={}",
            topics.len(),
            samples
        ))
    }
}

fn open_list_server(node: &Node<ipc::Service>) -> anyhow::Result<ListServer> {
    let name: ServiceName = CORA_BRIDGE_LIST_SERVICE
        .try_into()
        .map_err(|e| anyhow::anyhow!("bad list service name: {e}"))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraListTopicsRequest, CoraListTopicsResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| anyhow::anyhow!("open_or_create list service: {e}"))?;
    service
        .server_builder()
        .create()
        .map_err(|e| anyhow::anyhow!("list server_builder: {e}"))
}

fn open_relay_server(node: &Node<ipc::Service>) -> anyhow::Result<RelayServer> {
    let name: ServiceName = CORA_BRIDGE_RELAY_SERVICE
        .try_into()
        .map_err(|e| anyhow::anyhow!("bad relay service name: {e}"))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraRelayRequest, CoraRelayResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| anyhow::anyhow!("open_or_create relay service: {e}"))?;
    service
        .server_builder()
        .create()
        .map_err(|e| anyhow::anyhow!("relay server_builder: {e}"))
}

fn open_idr_server(node: &Node<ipc::Service>) -> anyhow::Result<IdrServer> {
    let name: ServiceName = CORA_BRIDGE_IDR_SERVICE
        .try_into()
        .map_err(|e| anyhow::anyhow!("bad idr service name: {e}"))?;
    let service = node
        .service_builder(&name)
        .request_response::<CoraIdrRequest, CoraIdrResponse>()
        .max_clients(CORA_BRIDGE_MAX_CLIENTS)
        .max_servers(CORA_BRIDGE_MAX_SERVERS)
        .max_nodes(CORA_BRIDGE_MAX_NODES)
        .max_active_requests_per_client(1)
        .max_response_buffer_size(1)
        .open_or_create()
        .map_err(|e| anyhow::anyhow!("open_or_create idr service: {e}"))?;
    service
        .server_builder()
        .create()
        .map_err(|e| anyhow::anyhow!("idr server_builder: {e}"))
}

/// Open the controller's `control/episode-status` pub/sub as a subscriber. Caps
/// mirror the controller's `ControllerIpc::new` (which always creates this
/// service first), so this call opens the existing service rather than creating
/// an incompatible one.
fn open_episode_status_subscriber(
    node: &Node<ipc::Service>,
) -> anyhow::Result<EpisodeStatusSubscriber> {
    let name: ServiceName = EPISODE_STATUS_SERVICE
        .try_into()
        .map_err(|e| anyhow::anyhow!("bad episode-status service name: {e}"))?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<EpisodeStatus>()
        .max_publishers(EPISODE_STATUS_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_STATUS_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_STATUS_MAX_NODES)
        .open_or_create()
        .map_err(|e| anyhow::anyhow!("open_or_create episode-status service: {e}"))?;
    service
        .subscriber_builder()
        .create()
        .map_err(|e| anyhow::anyhow!("episode-status subscriber_builder: {e}"))
}

/// Drain pending episode-status samples and, on a state transition, mirror the
/// new state string onto Cora DDS. Dedupes on `state`: the controller keeps
/// republishing during recording to refresh `elapsed_ms`, which we ignore.
fn drain_episode_status(
    subscriber: &EpisodeStatusSubscriber,
    bridge: &Bridge,
    last_state: &mut Option<EpisodeState>,
) -> anyhow::Result<()> {
    while let Some(sample) = subscriber
        .receive()
        .map_err(|e| anyhow::anyhow!("episode-status receive: {e}"))?
    {
        let state = sample.payload().state;
        if *last_state == Some(state) {
            continue;
        }
        match bridge.publish_recorder_state(state.as_str()) {
            Ok(()) => {
                tracing::info!(
                    state = state.as_str(),
                    "published recorder state to Cora DDS"
                );
                *last_state = Some(state);
            }
            Err(e) => {
                // Keep `last_state` unchanged so the next tick retries.
                tracing::warn!(state = state.as_str(), error = %e, "publish recorder state failed");
            }
        }
    }
    Ok(())
}

/// Drain pending IDR requests, forwarding each to the cora `camera/idr/request`
/// RPC via the bridge participant.
fn drain_idr(server: &IdrServer, bridge: &Bridge) -> anyhow::Result<()> {
    while let Some(active) = server
        .receive()
        .map_err(|e| anyhow::anyhow!("idr server receive: {e}"))?
    {
        let target = active.payload().target_str().to_string();
        let status = bridge.request_idr(&target, IDR_REQUEST_TIMEOUT_MS);
        if status == 0 {
            tracing::info!(target = %target, "idr requested");
        } else {
            tracing::warn!(target = %target, status, "idr request failed");
        }
        let response = if status == 0 {
            CoraIdrResponse::ok()
        } else {
            CoraIdrResponse::err(status)
        };
        active
            .loan_uninit()
            .map_err(|e| anyhow::anyhow!("idr loan_uninit: {e}"))?
            .write_payload(response)
            .send()
            .map_err(|e| anyhow::anyhow!("idr send: {e}"))?;
    }
    Ok(())
}

/// Drain all pending list requests, answering each with the current discovery
/// snapshot encoded as JSON.
fn drain_list(server: &ListServer, bridge: &Bridge) -> anyhow::Result<()> {
    while let Some(active) = server
        .receive()
        .map_err(|e| anyhow::anyhow!("list server receive: {e}"))?
    {
        let topics = bridge.list_topics();
        let json = encode_discovered_topics(&topics);
        if json.len() > CoraListTopicsResponse::MAX_LEN {
            tracing::warn!(
                len = json.len(),
                max = CoraListTopicsResponse::MAX_LEN,
                "discovery snapshot exceeds response capacity — will be truncated"
            );
        }
        let response = CoraListTopicsResponse::new(&json);
        active
            .loan_uninit()
            .map_err(|e| anyhow::anyhow!("list loan_uninit: {e}"))?
            .write_payload(response)
            .send()
            .map_err(|e| anyhow::anyhow!("list send: {e}"))?;
    }
    Ok(())
}

/// Drain all pending relay control requests, applying each subscribe /
/// unsubscribe and answering with an ok/err status.
fn drain_relay(
    server: &RelayServer,
    bridge: &Bridge,
    relay: &mut RelayPublishers,
) -> anyhow::Result<()> {
    while let Some(active) = server
        .receive()
        .map_err(|e| anyhow::anyhow!("relay server receive: {e}"))?
    {
        let request = *active.payload();
        let topic = request.topic_str().to_string();
        let response = match request.op() {
            CoraRelayOp::Subscribe => handle_subscribe(&topic, bridge, relay),
            CoraRelayOp::Unsubscribe => handle_unsubscribe(&topic, bridge, relay),
        };
        active
            .loan_uninit()
            .map_err(|e| anyhow::anyhow!("relay loan_uninit: {e}"))?
            .write_payload(response)
            .send()
            .map_err(|e| anyhow::anyhow!("relay send: {e}"))?;
    }
    Ok(())
}

fn handle_subscribe(
    topic: &str,
    bridge: &Bridge,
    relay: &mut RelayPublishers,
) -> CoraRelayResponse {
    // Open the relay publisher first so the DDS callback always has somewhere
    // to publish. If this fails we never start the reader. Size the service by
    // the topic's discovered leaf type so camera topics open with the big-frame
    // profile (matching the device subscriber side).
    let leaf = bridge
        .list_topics()
        .into_iter()
        .find(|t| t.topic == topic)
        .map(|t| t.dds_type)
        .unwrap_or_default();
    let profile = rollio_bus::relay_profile_for(&leaf);
    if let Err(e) = relay.ensure(topic, profile) {
        tracing::warn!(topic, error = %e, "relay ensure failed");
        return CoraRelayResponse::err(-1);
    }

    // The DDS reader thread can only enqueue through a `Send + Sync` sender;
    // capture a clone of it (not `relay`, which is single-threaded).
    let sender = relay.sender();
    let relay_cb = Arc::new(move |t: &str, ts: u64, bytes: &[u8]| sender.publish(t, ts, bytes))
        as bridge::SampleCb;

    match bridge.relay_subscribe(topic, RELAY_DISCOVER_MS, relay_cb) {
        Ok(()) => {
            tracing::info!(topic, "relay subscribed");
            CoraRelayResponse::ok()
        }
        Err(e) => {
            tracing::warn!(topic, error = %e, "relay subscribe failed");
            // Roll back the publisher we just opened so a retry starts clean.
            relay.remove(topic);
            CoraRelayResponse::err(-1)
        }
    }
}

fn handle_unsubscribe(
    topic: &str,
    bridge: &Bridge,
    relay: &mut RelayPublishers,
) -> CoraRelayResponse {
    if let Err(e) = bridge.relay_unsubscribe(topic) {
        tracing::warn!(topic, error = %e, "relay unsubscribe failed");
        return CoraRelayResponse::err(-1);
    }
    relay.remove(topic);
    tracing::info!(topic, "relay unsubscribed");
    CoraRelayResponse::ok()
}
