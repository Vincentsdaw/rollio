//! Runtime: for each enabled IMU channel, ask the cora bridge to relay its ROS
//! topic, then run a worker thread that subscribes to `cora/relay/<topic>`,
//! decodes each raw-CDR frame locally (no DDS participant), and republishes a
//! 6×f32 `SensorStateKind::ImuAccelGyro` sample on the rollio iceoryx2 bus.
//!
//! Each worker owns its own iceoryx2 node (publishers/subscribers are not
//! `Send`), opens the sample publisher + `control/events` shutdown subscriber +
//! `info/mode` publisher exactly as before, and loops: poll relay → decode →
//! publish. The main thread holds the bridge RPC client, issues
//! `relay_subscribe` before spawning and `relay_unsubscribe` after the workers
//! stop, and waits for SIGINT/SIGTERM.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_mode_info_service_name, channel_sample_service_name, CONTROL_EVENTS_MAX_NODES,
    CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE,
    SAMPLE_BUFFER, SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS, SAMPLE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    BinaryDeviceConfig, DeviceChannelConfigV2, DeviceType, SensorStateKind,
};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, SensorDType, SensorFrameHeader, SENSOR_FRAME_MAX_DIMS,
};

use crate::config::ImuChannelExtra;
use crate::decode::decode_imu;
use crate::driver_name;

/// Relay subscribe round-trip deadline. The bridge waits up to its own
/// `RELAY_DISCOVER_MS` (3s) for the topic to be discovered before answering, so
/// the client deadline must comfortably exceed that.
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

    // One RPC client for the whole process: it asks the bridge to start/stop
    // relaying each topic. Relay data itself flows over per-worker subscribers.
    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("imu-cora: cannot reach cora bridge: {e}"))?;

    let mut handles = Vec::new();
    let mut subscribed_topics = Vec::new();

    for channel in device.channels.iter().filter(|c| c.enabled).cloned() {
        validate_channel(&device, &channel)?;
        let channel_extra = ImuChannelExtra::parse(&device, &channel)?;
        let (bus_root, rollio_channel_type) = channel_bus_binding(&device, &channel);

        // Tell the bridge to relay this topic before we start consuming it.
        client
            .relay_subscribe(&channel_extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
            .map_err(|e| {
                format!(
                    "imu-cora: relay_subscribe(\"{}\") failed: {e}",
                    channel_extra.cora_topic
                )
            })?;
        subscribed_topics.push(channel_extra.cora_topic.clone());
        tracing::info!(
            "imu-cora: relaying channel \"{}\" <- cora topic \"{}\", iceoryx2 service \"{}\"",
            channel.channel_type,
            channel_extra.cora_topic,
            channel_sample_service_name(&bus_root, &rollio_channel_type, "imu_accel_gyro"),
        );

        let cora_topic = channel_extra.cora_topic.clone();
        let stop_flag = Arc::clone(&stop);
        let thread = std::thread::Builder::new()
            .name(format!("imu-cora-{rollio_channel_type}"))
            .spawn(move || run_channel(bus_root, rollio_channel_type, cora_topic, stop_flag))?;
        handles.push(thread);
    }

    // Main thread: wait for SIGINT/SIGTERM; workers do all the I/O.
    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }
    tracing::info!("imu-cora: stop signal received; tearing down");

    for h in handles {
        let _ = h.join();
    }
    // Workers are stopped; release the bridge relays (refcount -1 each).
    for topic in &subscribed_topics {
        if let Err(e) = client.relay_unsubscribe(topic, DEFAULT_RPC_TIMEOUT) {
            tracing::warn!(topic, error = %e, "imu-cora: relay_unsubscribe failed");
        }
    }
    Ok(())
}

fn channel_bus_binding(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
) -> (String, String) {
    let bus_root = channel
        .extra
        .get("rollio_bus_root")
        .and_then(toml::Value::as_str)
        .unwrap_or(&device.bus_root)
        .to_owned();
    let channel_type = channel
        .extra
        .get("rollio_channel_type")
        .and_then(toml::Value::as_str)
        .unwrap_or(&channel.channel_type)
        .to_owned();
    (bus_root, channel_type)
}

fn validate_channel(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
) -> Result<(), Box<dyn Error>> {
    if channel.kind != DeviceType::Sensor {
        return Err(format!(
            "device \"{}\" channel \"{}\": imu-cora requires kind=sensor (got {:?})",
            device.name, channel.channel_type, channel.kind
        )
        .into());
    }
    if !channel
        .publish_sensors
        .contains(&SensorStateKind::ImuAccelGyro)
    {
        return Err(format!(
            "device \"{}\" channel \"{}\": publish_sensors must contain \"imu_accel_gyro\"",
            device.name, channel.channel_type
        )
        .into());
    }
    Ok(())
}

type SamplePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, [u8], SensorFrameHeader>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ChannelModePublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;

const PAYLOAD_BYTES: usize = 6 * 4;

/// Per-channel worker: relay subscriber → decode → sample publisher, on its own
/// iceoryx2 node, until the stop flag flips or a `Shutdown` control event lands.
fn run_channel(
    bus_root: String,
    rollio_channel_type: String,
    cora_topic: String,
    stop: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: NodeBuilder failed: {e}").into()
        })?;

    let relay =
        RelaySubscriber::open(&node, &cora_topic).map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: relay subscriber open failed: {e}").into()
        })?;
    let publisher = open_sample_publisher(&node, &bus_root, &rollio_channel_type)?;
    let shutdown = open_shutdown_subscriber(&node)?;
    let mode_info = open_mode_info_publisher(&node, &bus_root, &rollio_channel_type)?;
    let _ = mode_info.send_copy(DeviceChannelMode::Enabled);

    let mut shape = [0u32; SENSOR_FRAME_MAX_DIMS];
    shape[0] = 6;
    let mut sample_index: u64 = 0;
    let mut decode_failures: u64 = 0;

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown)? {
            stop.store(true, Ordering::Relaxed);
            let _ = mode_info.send_copy(DeviceChannelMode::Disabled);
            return Ok(());
        }

        let mut publish_err: Option<Box<dyn Error + Send + Sync>> = None;
        let n = relay
            .poll(|frame| {
                if publish_err.is_some() {
                    return;
                }
                match decode_imu(frame.bytes) {
                    Ok(sample) => {
                        let ts_us = if sample.ts_us != 0 {
                            sample.ts_us
                        } else {
                            frame.ts_us
                        };
                        if let Err(e) = publish_sample(
                            &publisher,
                            ts_us,
                            &sample.accel,
                            &sample.gyro,
                            &shape,
                            sample_index,
                        ) {
                            publish_err = Some(e);
                            return;
                        }
                        sample_index = sample_index.saturating_add(1);
                    }
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %cora_topic,
                                failures = decode_failures,
                                error = %e,
                                "imu-cora: CDR decode failed (frame skipped)"
                            );
                        }
                    }
                }
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("imu-cora: relay poll failed: {e}").into()
            })?;

        if let Some(e) = publish_err {
            return Err(e);
        }
        if n == 0 {
            // Idle backoff only (data path stays tight). 5ms (~200Hz) keeps
            // sub-frame latency above the ~100Hz source at half the 2ms wake CPU.
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

fn publish_sample(
    publisher: &SamplePublisher,
    ts_us: u64,
    accel: &[f64; 3],
    gyro: &[f64; 3],
    shape: &[u32; SENSOR_FRAME_MAX_DIMS],
    sample_index: u64,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let header = SensorFrameHeader {
        timestamp_us: ts_us,
        sample_index,
        sensor_kind: SensorStateKind::ImuAccelGyro as u32,
        dtype: SensorDType::F32,
        ndim: 1,
        _pad: [0; 2],
        shape: *shape,
    };
    let payload: [f32; 6] = [
        accel[0] as f32,
        accel[1] as f32,
        accel[2] as f32,
        gyro[0] as f32,
        gyro[1] as f32,
        gyro[2] as f32,
    ];
    let mut payload_bytes = [0u8; PAYLOAD_BYTES];
    for (i, f) in payload.iter().enumerate() {
        payload_bytes[i * 4..(i + 1) * 4].copy_from_slice(&f.to_le_bytes());
    }
    let sample = publisher.loan_slice_uninit(PAYLOAD_BYTES).map_err(
        |e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: loan_slice_uninit failed: {e}").into()
        },
    )?;
    let mut sample = sample;
    *sample.user_header_mut() = header;
    let sample = sample.write_from_slice(&payload_bytes);
    sample.send().map_err(|e| -> Box<dyn Error + Send + Sync> {
        format!("imu-cora: publisher.send failed: {e}").into()
    })?;
    Ok(())
}

fn open_sample_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<SamplePublisher, Box<dyn Error + Send + Sync>> {
    let topic = channel_sample_service_name(
        bus_root,
        channel_type,
        SensorStateKind::ImuAccelGyro.topic_suffix(),
    );
    let service_name: ServiceName =
        topic
            .as_str()
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad service name \"{topic}\": {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<[u8]>()
        .user_header::<SensorFrameHeader>()
        .subscriber_max_buffer_size(SAMPLE_BUFFER)
        .history_size(SAMPLE_BUFFER)
        .max_publishers(SAMPLE_MAX_PUBLISHERS)
        .max_subscribers(SAMPLE_MAX_SUBSCRIBERS)
        .max_nodes(SAMPLE_MAX_NODES)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: open_or_create sample service \"{topic}\": {e}").into()
        })?;
    let publisher = service
        .publisher_builder()
        .initial_max_slice_len(6 * SensorDType::F32.byte_size())
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: publisher_builder failed: {e}").into()
        })?;
    Ok(publisher)
}

fn open_shutdown_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ShutdownSubscriber, Box<dyn Error + Send + Sync>> {
    let service_name: ServiceName =
        CONTROL_EVENTS_SERVICE
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad CONTROL_EVENTS_SERVICE name: {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: open_or_create control/events: {e}").into()
        })?;
    let subscriber =
        service
            .subscriber_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("imu-cora: subscriber_builder failed: {e}").into()
            })?;
    Ok(subscriber)
}

fn open_mode_info_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
) -> Result<ChannelModePublisher, Box<dyn Error + Send + Sync>> {
    let topic = channel_mode_info_service_name(bus_root, channel_type);
    let service_name: ServiceName =
        topic
            .as_str()
            .try_into()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("bad mode service \"{topic}\": {e}").into()
            })?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("imu-cora: open_or_create mode/info: {e}").into()
        })?;
    let publisher =
        service
            .publisher_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("imu-cora: mode publisher_builder failed: {e}").into()
            })?;
    Ok(publisher)
}

fn drain_shutdown_events(
    subscriber: &ShutdownSubscriber,
) -> Result<bool, Box<dyn Error + Send + Sync>> {
    loop {
        match subscriber.receive() {
            Ok(Some(sample)) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            Ok(None) => return Ok(false),
            Err(e) => {
                return Err(format!("imu-cora: shutdown receive failed: {e}").into());
            }
        }
    }
}
