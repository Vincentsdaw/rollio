//! Runtime: relay-subscribe the configured Bool button topic, decode each
//! raw-CDR frame locally (no DDS participant), and drive the double-click/edge
//! FSM, publishing `EpisodeCommand` on `control/episode-command`. One process =
//! one topic (design Q6); the FSM `topic_id` is always 0.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, EPISODE_COMMAND_MAX_NODES, EPISODE_COMMAND_MAX_PUBLISHERS,
    EPISODE_COMMAND_MAX_SUBSCRIBERS, EPISODE_COMMAND_SERVICE,
};
use rollio_types::config::BinaryDeviceConfig;
use rollio_types::messages::{ControlEvent, EpisodeCommand};

use crate::config::ButtonChannelExtra;
use crate::decode::decode_bool;
use crate::driver_name;
use crate::state::{ClapperEvent, ClapperState, EdgeDetector};

/// Relay subscribe round-trip deadline (must exceed the bridge's 3s discover).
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

fn run_device(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let channel = device
        .channels
        .iter()
        .find(|c| c.enabled)
        .cloned()
        .ok_or("button-cora: no enabled channel in device config")?;
    let extra = ButtonChannelExtra::parse(&device, &channel)?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("button-cora: cannot reach cora bridge: {e}"))?;
    client
        .relay_subscribe(&extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
        .map_err(|e| {
            format!(
                "button-cora: relay_subscribe(\"{}\") failed: {e}",
                extra.cora_topic
            )
        })?;
    tracing::info!(
        "button-cora: relaying topic \"{}\" (double_click_window_ms={}) -> {}",
        extra.cora_topic,
        extra.double_click_window_ms,
        EPISODE_COMMAND_SERVICE
    );

    let result = drive(&extra, &stop);

    if let Err(e) = client.relay_unsubscribe(&extra.cora_topic, DEFAULT_RPC_TIMEOUT) {
        tracing::warn!(topic = %extra.cora_topic, error = %e, "button-cora: relay_unsubscribe failed");
    }
    result
}

type EpisodeCommandPublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeCommand, ()>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;

fn drive(extra: &ButtonChannelExtra, stop: &Arc<AtomicBool>) -> Result<(), Box<dyn Error>> {
    // button-cora emits EpisodeCommand, not samples, so it publishes no info/mode signal
    // (unlike sample-channel devices such as imu-cora).
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let relay = RelaySubscriber::open(&node, &extra.cora_topic)
        .map_err(|e| format!("button-cora: relay subscriber open failed: {e}"))?;
    let cmd_pub = open_episode_command_publisher(&node)?;
    let shutdown = open_shutdown_subscriber(&node)?;

    let mut detector = EdgeDetector::default();
    let mut state = ClapperState::new(Duration::from_millis(extra.double_click_window_ms));
    let mut decode_failures: u64 = 0;

    while !stop.load(Ordering::Relaxed) {
        if drain_shutdown_events(&shutdown)? {
            stop.store(true, Ordering::Relaxed);
            break;
        }

        let mut emits: Vec<EpisodeCommand> = Vec::new();
        let n = relay
            .poll(|frame| {
                match decode_bool(frame.bytes) {
                    Ok(raw) => {
                        if let Some(pressed) = detector.update(raw) {
                            tracing::info!(
                                "button-cora: edge pressed={pressed} ts_us={}",
                                frame.ts_us
                            );
                            match state.on_edge(0, pressed, Instant::now()) {
                                Some(ClapperEvent::Emit(cmd)) => emits.push(cmd),
                                // First release just arms the topic; the per-loop tick() over
                                // armed_topics() emits the Trigger once the double-click window expires.
                                Some(ClapperEvent::ScheduleTimer) => {}
                                None => {}
                            }
                        }
                    }
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %extra.cora_topic, failures = decode_failures, error = %e,
                                "button-cora: Bool decode failed (frame skipped)"
                            );
                        }
                    }
                }
            })
            .map_err(|e| format!("button-cora: relay poll failed: {e}"))?;

        // Drain batch-produced emits in order before tick-driven triggers.
        for cmd in emits.drain(..) {
            publish(&cmd_pub, cmd)?;
        }

        // Tick armed timers for expired double-click windows.
        let now = Instant::now();
        let armed: Vec<u32> = state.armed_topics().collect();
        for topic_id in armed {
            if let Some(cmd) = state.tick(topic_id, now) {
                publish(&cmd_pub, cmd)?;
            }
        }

        if n == 0 {
            // Idle backoff only (data path stays tight). 5ms (~200Hz) keeps
            // button-edge latency low at half the 2ms wake CPU.
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    tracing::info!("button-cora: stop signal received; tearing down");
    Ok(())
}

fn publish(cmd_pub: &EpisodeCommandPublisher, cmd: EpisodeCommand) -> Result<(), Box<dyn Error>> {
    tracing::info!("button-cora: publishing EpisodeCommand::{}", cmd.as_str());
    cmd_pub.send_copy(cmd)?;
    Ok(())
}

fn open_episode_command_publisher(
    node: &Node<ipc::Service>,
) -> Result<EpisodeCommandPublisher, Box<dyn Error>> {
    let service_name: ServiceName = EPISODE_COMMAND_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<EpisodeCommand>()
        .max_publishers(EPISODE_COMMAND_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_COMMAND_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_COMMAND_MAX_NODES)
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
        match subscriber.receive() {
            Ok(Some(sample)) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            Ok(None) => return Ok(false),
            Err(e) => return Err(format!("button-cora: shutdown receive failed: {e}").into()),
        }
    }
}
