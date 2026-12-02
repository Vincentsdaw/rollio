//! Runtime: for each enabled metadata channel, ask the cora bridge to relay its
//! ROS topic, then run a worker thread that subscribes to `cora/relay/<topic>`,
//! decodes each raw-CDR `CameraInfo` or `TFMessage` frame locally (no DDS
//! participant) and folds it into the shared [`MetadataState`] aggregator.
//!
//! The main thread opens the latched `RECORDING_METADATA_SERVICE` publisher and
//! re-publishes a [`RecordingMetadata`] snapshot every 100 ms whenever the
//! state revision changes — same wire format the old singleton writer used so
//! the assembler/MCAP downstream is unchanged.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::cora_discovery::DiscoveredTopicDto;
use rollio_bus::{
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, RECORDING_METADATA_MAX_NODES, RECORDING_METADATA_MAX_PUBLISHERS,
    RECORDING_METADATA_MAX_SUBSCRIBERS, RECORDING_METADATA_SERVICE,
};
use rollio_types::config::BinaryDeviceConfig;
use rollio_types::messages::{ControlEvent, RecordingMetadata};

use crate::config::{MetadataChannelExtra, MetadataKind};
use crate::decode::{decode_camera_info, decode_tf_message};
use crate::driver_name;
use crate::state::MetadataState;

/// Relay subscribe round-trip deadline (> the bridge's 3s discovery wait).
const RELAY_SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(6);

pub struct RunArgs {
    pub config: Option<PathBuf>,
    pub config_inline: Option<String>,
    pub dry_run: bool,
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device(&args)?;
    if args.dry_run {
        return Ok(());
    }
    run_device(device)
}

fn load_device(args: &RunArgs) -> Result<BinaryDeviceConfig, Box<dyn Error>> {
    let device = if let Some(path) = &args.config {
        BinaryDeviceConfig::from_file(path)?
    } else if let Some(inline) = &args.config_inline {
        inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    if device.driver != driver_name() {
        return Err(format!(
            "device \"{}\" uses driver \"{}\", expected {}",
            device.name,
            device.driver,
            driver_name()
        )
        .into());
    }
    Ok(device)
}

type MetadataPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, RecordingMetadata, ()>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;

/// Resolve a channel's decode kind: the config-authored value when present,
/// otherwise derived from the bridge discovery snapshot (cora_topic →
/// dds_type → kind). Errors only when neither source yields a kind — i.e. the
/// topic is absent from the snapshot or carries an unsupported dds_type.
fn resolve_channel_kind(
    channel_extra: &MetadataChannelExtra,
    topics: &[DiscoveredTopicDto],
) -> Result<MetadataKind, Box<dyn Error>> {
    if let Some(kind) = channel_extra.channel_kind {
        return Ok(kind);
    }
    let topic = &channel_extra.cora_topic;
    let dto = topics.iter().find(|t| &t.topic == topic).ok_or_else(|| {
        format!(
            "{}: cora topic \"{topic}\" not in bridge discovery snapshot; \
             cannot derive channel_kind (set [channels.extra].channel_kind to override)",
            driver_name()
        )
    })?;
    crate::descriptor::channel_kind_for(&dto.dds_type)
        .and_then(MetadataKind::from_extra_str)
        .ok_or_else(|| {
            format!(
                "{}: cora topic \"{topic}\" has unsupported dds_type \"{}\" (not CameraInfo/TFMessage)",
                driver_name(),
                dto.dds_type
            )
            .into()
        })
}

/// Fetch the bridge discovery snapshot, retrying through the collect-startup
/// burst. The bridge is single-threaded, so a 2s list can time out while it is
/// busy servicing the simultaneous relay_subscribe calls from every other cora
/// device; retry up to ~12s. Aborts early if a shutdown signal arrives.
fn list_topics_with_retry(
    client: &CoraBridgeClient,
    stop: &Arc<AtomicBool>,
) -> Result<Vec<DiscoveredTopicDto>, Box<dyn Error>> {
    const ATTEMPTS: u32 = 6;
    let mut last_err: Option<Box<dyn Error>> = None;
    for attempt in 1..=ATTEMPTS {
        if stop.load(Ordering::Relaxed) {
            return Err("shutdown requested before bridge list succeeded".into());
        }
        match client.list_topics(DEFAULT_RPC_TIMEOUT) {
            Ok(topics) => return Ok(topics),
            Err(e) => {
                tracing::warn!(
                    "{}: bridge list attempt {attempt}/{ATTEMPTS} failed: {e}",
                    driver_name()
                );
                last_err = Some(e.into());
            }
        }
    }
    Err(last_err.unwrap_or_else(|| "bridge list failed".into()))
}

fn run_device(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("{}: cannot reach cora bridge: {e}", driver_name()))?;

    // Discovery snapshot used to derive channel_kind for any channel whose
    // config omits it (the bridge is the authority on each topic's dds_type).
    // Retry: at collect startup the single-threaded bridge fields a burst of
    // relay_subscribe calls from every cora device at once, so one 2s list can
    // time out even though the bridge is healthy. Retry up to ~12s before
    // failing (relay_subscribe already tolerates 6s for the same reason).
    let topics = list_topics_with_retry(&client, &stop)
        .map_err(|e| format!("{}: cora bridge list failed: {e}", driver_name()))?;

    let state = Arc::new(MetadataState::new());
    let mut handles = Vec::new();
    let mut subscribed_topics = Vec::new();

    for channel in device.channels.iter().filter(|c| c.enabled).cloned() {
        let channel_extra = MetadataChannelExtra::parse(&device, &channel)?;
        let channel_kind = resolve_channel_kind(&channel_extra, &topics)?;
        client
            .relay_subscribe(&channel_extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
            .map_err(|e| {
                format!(
                    "{}: relay_subscribe(\"{}\") failed: {e}",
                    driver_name(),
                    channel_extra.cora_topic
                )
            })?;
        subscribed_topics.push(channel_extra.cora_topic.clone());
        tracing::info!(
            "{}: relaying channel \"{}\" <- cora topic \"{}\" kind={}",
            driver_name(),
            channel.channel_type,
            channel_extra.cora_topic,
            channel_kind.as_str(),
        );

        let cora_topic = channel_extra.cora_topic.clone();
        let kind = channel_kind;
        let stop_flag = Arc::clone(&stop);
        let state_clone = Arc::clone(&state);
        let channel_type = channel.channel_type.clone();
        let thread = std::thread::Builder::new()
            .name(format!("metadata-cora-{channel_type}"))
            .spawn(move || run_channel(state_clone, kind, cora_topic, stop_flag))?;
        handles.push(thread);
    }

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let publisher = open_metadata_publisher(&node)?;
    let shutdown = open_shutdown_subscriber(&node)?;

    let mut last_revision = u64::MAX;
    while !stop.load(Ordering::Relaxed) {
        if drain_shutdown_events(&shutdown)? {
            stop.store(true, Ordering::Relaxed);
            break;
        }
        let rev = state.revision();
        if rev != last_revision {
            let json = state.to_json();
            match RecordingMetadata::try_new(&json) {
                Ok(payload) => {
                    if let Err(e) = publisher.send_copy(payload) {
                        tracing::warn!("{}: publish failed: {e}", driver_name());
                    } else {
                        last_revision = rev;
                        tracing::debug!(
                            "{}: published snapshot rev={rev} ({} bytes)",
                            driver_name(),
                            json.len()
                        );
                    }
                }
                Err(e) => {
                    tracing::error!("{}: snapshot too large, dropping: {e}", driver_name());
                    last_revision = rev;
                }
            }
        }
        std::thread::sleep(Duration::from_millis(100));
    }

    tracing::info!("{}: stop signal received; tearing down", driver_name());
    for h in handles {
        match h.join() {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                tracing::error!(error = %e, "metadata-cora: worker thread exited with error")
            }
            Err(_) => tracing::error!("metadata-cora: worker thread panicked"),
        }
    }
    for topic in &subscribed_topics {
        if let Err(e) = client.relay_unsubscribe(topic, DEFAULT_RPC_TIMEOUT) {
            tracing::warn!(topic, error = %e, "metadata-cora: relay_unsubscribe failed");
        }
    }
    Ok(())
}

/// Per-channel worker: relay subscriber → decode → fold into shared state.
fn run_channel(
    state: Arc<MetadataState>,
    kind: MetadataKind,
    cora_topic: String,
    stop: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("metadata-cora: NodeBuilder failed: {e}").into()
        })?;

    let relay =
        RelaySubscriber::open(&node, &cora_topic).map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("metadata-cora: relay subscriber open failed for \"{cora_topic}\": {e}").into()
        })?;

    let mut decode_failures: u64 = 0;
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(());
        }
        let count = relay
            .poll(|frame| match kind {
                MetadataKind::CameraInfo => match decode_camera_info(frame.bytes) {
                    Ok(mut s) => {
                        if s.ts_us == 0 {
                            s.ts_us = frame.ts_us;
                        }
                        state.update_camera_info(&cora_topic, &s);
                    }
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %cora_topic,
                                failures = decode_failures,
                                error = %e,
                                "metadata-cora: CameraInfo CDR decode failed (frame skipped)"
                            );
                        }
                    }
                },
                MetadataKind::TfStatic => match decode_tf_message(frame.bytes) {
                    Ok(mut s) => {
                        if s.ts_us == 0 {
                            s.ts_us = frame.ts_us;
                        }
                        state.update_tf(&s);
                    }
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %cora_topic,
                                failures = decode_failures,
                                error = %e,
                                "metadata-cora: TFMessage CDR decode failed (frame skipped)"
                            );
                        }
                    }
                },
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("metadata-cora: relay poll failed: {e}").into()
            })?;
        if count == 0 {
            // Idle backoff only (data path stays tight). 5ms (~200Hz) is ample
            // for low-rate camera_info/tf at half the 2ms wake CPU.
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

fn open_metadata_publisher(node: &Node<ipc::Service>) -> Result<MetadataPublisher, Box<dyn Error>> {
    let service_name: ServiceName = RECORDING_METADATA_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<RecordingMetadata>()
        .history_size(1)
        .subscriber_max_buffer_size(1)
        .max_publishers(RECORDING_METADATA_MAX_PUBLISHERS)
        .max_subscribers(RECORDING_METADATA_MAX_SUBSCRIBERS)
        .max_nodes(RECORDING_METADATA_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error>> {
    let service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn drain_shutdown_events(subscriber: &ShutdownSubscriber) -> Result<bool, Box<dyn Error>> {
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            None => return Ok(false),
        }
    }
}
