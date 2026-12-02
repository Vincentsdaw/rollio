//! Runtime: one serial reader owns the board and publishes one sample topic per
//! enabled S1610 module.  The channels are intentionally polled sequentially
//! because both sensors share the same USB serial transport.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use iceoryx2::prelude::*;
use rollio_bus::{
    channel_mode_info_service_name, channel_sample_service_name, CONTROL_EVENTS_MAX_NODES,
    CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS, CONTROL_EVENTS_SERVICE,
    SAMPLE_BUFFER, SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS, SAMPLE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{BinaryDeviceConfig, SensorStateKind};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode as MessageDeviceChannelMode, SensorDType, SensorFrameHeader,
    SENSOR_FRAME_MAX_DIMS,
};

use crate::config::{load_device, PaxiniChannelConfig, PaxiniDeviceConfig};
use crate::protocol::{decode_s1610_points, encode_points, S1610_PAYLOAD_BYTES, S1610_POINT_COUNT};
use crate::transport::HighSpeedTransport;

const MAX_CONSECUTIVE_ERRORS: u32 = 10;
const IDLE_SLEEP: Duration = Duration::from_millis(5);
const CALIBRATION_WARMUP: Duration = Duration::from_secs(10);
const STARTUP_WAIT_POLL: Duration = Duration::from_millis(100);

pub struct RunArgs {
    pub config: Option<PathBuf>,
    pub config_inline: Option<String>,
    pub dry_run: bool,
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device(args.config.as_deref(), args.config_inline.as_deref())?;
    let runtime_config = PaxiniDeviceConfig::parse(&device)?;
    if args.dry_run {
        tracing::info!(
            driver = crate::config::DRIVER_NAME,
            device = %device.id,
            channels = runtime_config.channels.len(),
            "dry-run configuration accepted"
        );
        return Ok(());
    }
    run_device(device, runtime_config)
}

fn run_device(
    device: BinaryDeviceConfig,
    runtime_config: PaxiniDeviceConfig,
) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let mut board = HighSpeedTransport::open(&runtime_config.id)?;
    let module_ids = runtime_config
        .channels
        .iter()
        .map(|channel| channel.module_id)
        .collect::<Vec<_>>();
    let info = board.initialize(&module_ids)?;
    for module_id in &module_ids {
        if !info.connected_modules.contains(module_id) {
            return Err(format!(
                "paxini-high-speed: configured module {module_id} is not connected; board reports {:?}",
                info.connected_modules
            )
            .into());
        }
    }
    tracing::info!(
        driver = crate::config::DRIVER_NAME,
        seconds = CALIBRATION_WARMUP.as_secs(),
        "PaXini modules connected; keep sensors unloaded during calibration warmup"
    );
    if !wait_interruptibly(&stop, CALIBRATION_WARMUP) {
        tracing::info!("paxini-high-speed: shutdown received during calibration warmup");
        return Ok(());
    }
    tracing::info!(
        driver = crate::config::DRIVER_NAME,
        "PaXini calibration warmup complete; starting blocking no-load calibration"
    );
    board.calibrate_no_load()?;
    tracing::info!(
        driver = crate::config::DRIVER_NAME,
        "PaXini blocking no-load calibration completed successfully"
    );
    tracing::info!(
        driver = crate::config::DRIVER_NAME,
        device = %device.name,
        serial = %runtime_config.id,
        version = %format_version(&info.version),
        connected_modules = ?info.connected_modules,
        point_counts = ?info.point_counts,
        "PaXini high-speed board initialized in request/response mode"
    );

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let shutdown = open_shutdown_subscriber(&node)?;
    let mut channels = Vec::with_capacity(runtime_config.channels.len());
    for channel in runtime_config.channels {
        let publisher = open_sample_publisher(&node, &channel)?;
        let mode_info = open_mode_info_publisher(&node, &channel)?;
        mode_info.send_copy(MessageDeviceChannelMode::Enabled)?;
        tracing::info!(
            driver = crate::config::DRIVER_NAME,
            channel = %channel.channel_type,
            module_id = channel.module_id,
            rate_hz = channel.sample_rate_hz,
            topic = %channel_sample_service_name(
                &channel.bus_root,
                &channel.channel_type,
                SensorStateKind::TactilePointCloud2.topic_suffix()
            ),
            "publishing S1610 tactile cloud"
        );
        channels.push(ChannelRuntime {
            config: channel,
            publisher,
            mode_info,
            next_due: Instant::now(),
            sample_index: 0,
            consecutive_errors: 0,
        });
    }

    let result = run_loop(&mut board, &shutdown, &stop, &mut channels);
    for channel in &channels {
        let _ = channel
            .mode_info
            .send_copy(MessageDeviceChannelMode::Disabled);
    }
    result
}

fn wait_interruptibly(stop: &AtomicBool, duration: Duration) -> bool {
    let deadline = Instant::now() + duration;
    loop {
        if stop.load(Ordering::Relaxed) {
            return false;
        }
        let now = Instant::now();
        if now >= deadline {
            return true;
        }
        std::thread::sleep(
            deadline
                .saturating_duration_since(now)
                .min(STARTUP_WAIT_POLL),
        );
    }
}

type SamplePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, [u8], SensorFrameHeader>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ChannelModePublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, MessageDeviceChannelMode, ()>;

struct ChannelRuntime {
    config: PaxiniChannelConfig,
    publisher: SamplePublisher,
    mode_info: ChannelModePublisher,
    next_due: Instant,
    sample_index: u64,
    consecutive_errors: u32,
}

fn run_loop(
    board: &mut HighSpeedTransport,
    shutdown: &ShutdownSubscriber,
    stop: &AtomicBool,
    channels: &mut [ChannelRuntime],
) -> Result<(), Box<dyn Error>> {
    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(shutdown)? {
            tracing::info!("paxini-high-speed: shutdown received");
            return Ok(());
        }

        let now = Instant::now();
        let due = channels
            .iter()
            .enumerate()
            .filter_map(|(index, channel)| (now >= channel.next_due).then_some(index))
            .collect::<Vec<_>>();
        if due.is_empty() {
            let until_next = channels
                .iter()
                .map(|channel| channel.next_due.saturating_duration_since(now))
                .min()
                .unwrap_or(IDLE_SLEEP);
            std::thread::sleep(until_next.min(IDLE_SLEEP));
            continue;
        }

        for index in due {
            let channel = &mut channels[index];
            let period = Duration::from_secs_f64(1.0 / channel.config.sample_rate_hz);
            let result = board.read_s1610(channel.config.module_id);
            match result {
                Ok(payload) => {
                    let points = decode_s1610_points(&payload);
                    let encoded = encode_points(&points);
                    publish_sample(channel, &encoded)?;
                    channel.sample_index = channel.sample_index.saturating_add(1);
                    channel.consecutive_errors = 0;
                }
                Err(error) => {
                    channel.consecutive_errors = channel.consecutive_errors.saturating_add(1);
                    if channel.consecutive_errors == 1
                        || channel.consecutive_errors.is_multiple_of(5)
                    {
                        tracing::warn!(
                            channel = %channel.config.channel_type,
                            module_id = channel.config.module_id,
                            failures = channel.consecutive_errors,
                            error = %error,
                            "paxini-high-speed: dropping failed tactile sample"
                        );
                    }
                    if channel.consecutive_errors >= MAX_CONSECUTIVE_ERRORS {
                        return Err(format!(
                            "paxini-high-speed: channel \"{}\" exceeded {MAX_CONSECUTIVE_ERRORS} consecutive read failures",
                            channel.config.channel_type
                        )
                        .into());
                    }
                }
            }
            advance_deadline(&mut channel.next_due, period, Instant::now());
        }
    }
}

fn advance_deadline(deadline: &mut Instant, period: Duration, now: Instant) {
    loop {
        *deadline += period;
        if *deadline > now {
            break;
        }
    }
}

fn publish_sample(
    channel: &ChannelRuntime,
    payload: &[u8; S1610_PAYLOAD_BYTES],
) -> Result<(), Box<dyn Error>> {
    let mut shape = [0u32; SENSOR_FRAME_MAX_DIMS];
    shape[0] = S1610_POINT_COUNT as u32;
    shape[1] = 6;
    let header = SensorFrameHeader {
        timestamp_us: unix_timestamp_us()?,
        sample_index: channel.sample_index,
        sensor_kind: SensorStateKind::TactilePointCloud2 as u32,
        dtype: SensorDType::F32,
        ndim: 2,
        _pad: [0; 2],
        shape,
    };
    let sample = channel.publisher.loan_slice_uninit(payload.len())?;
    let mut sample = sample;
    *sample.user_header_mut() = header;
    sample.write_from_slice(payload).send()?;
    Ok(())
}

fn unix_timestamp_us() -> Result<u64, Box<dyn Error>> {
    Ok(SystemTime::now()
        .duration_since(UNIX_EPOCH)?
        .as_micros()
        .try_into()?)
}

fn format_version(payload: &[u8]) -> String {
    let trimmed = payload
        .iter()
        .copied()
        .take_while(|byte| *byte != 0)
        .collect::<Vec<_>>();
    if trimmed
        .iter()
        .all(|byte| byte.is_ascii_graphic() || *byte == b' ')
    {
        String::from_utf8_lossy(&trimmed).into_owned()
    } else {
        hex_bytes(payload)
    }
}

fn hex_bytes(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|byte| format!("{byte:02X}"))
        .collect::<Vec<_>>()
        .join("")
}

fn open_sample_publisher(
    node: &Node<ipc::Service>,
    channel: &PaxiniChannelConfig,
) -> Result<SamplePublisher, Box<dyn Error>> {
    let topic = channel_sample_service_name(
        &channel.bus_root,
        &channel.channel_type,
        SensorStateKind::TactilePointCloud2.topic_suffix(),
    );
    let service_name: ServiceName = topic.as_str().try_into()?;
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
    Ok(service
        .publisher_builder()
        .initial_max_slice_len(S1610_PAYLOAD_BYTES)
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()?)
}

fn open_mode_info_publisher(
    node: &Node<ipc::Service>,
    channel: &PaxiniChannelConfig,
) -> Result<ChannelModePublisher, Box<dyn Error>> {
    let topic = channel_mode_info_service_name(&channel.bus_root, &channel.channel_type);
    let service_name: ServiceName = topic.as_str().try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<MessageDeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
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
            Err(error) => {
                return Err(format!("paxini-high-speed: shutdown receive failed: {error}").into())
            }
        }
    }
}
