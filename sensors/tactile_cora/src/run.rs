//! Runtime: for each enabled tactile channel, ask the cora bridge to relay its
//! ROS topic, then run a worker thread that subscribes to `cora/relay/<topic>`,
//! decodes each raw-CDR `PointCloud2` frame locally (no DDS participant),
//! projects six float32 slots per point and republishes a
//! `SensorStateKind::TactilePointCloud2` sample (`ndim=2`, shape `[N, 6]`).
//!
//! Phase 1 layout is FIXED at the 5×5 / 25-point heatmap with field map
//! `[x, y, z, fx, fy, fz]` (see [`TACTILE_POINT_COUNT`] / [`TACTILE_FIELD_MAP`]),
//! so there is no per-channel point-count or field-map config. Each worker owns
//! its own iceoryx2 node; the main thread holds the bridge RPC client and issues
//! relay_subscribe/unsubscribe.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::{
    channel_mode_info_service_name, channel_sample_service_name, DeviceClockOffset,
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, SAMPLE_BUFFER, SAMPLE_MAX_NODES, SAMPLE_MAX_PUBLISHERS,
    SAMPLE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    BinaryDeviceConfig, DeviceChannelConfigV2, DeviceType, SensorStateKind,
};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, SensorDType, SensorFrameHeader, SENSOR_FRAME_MAX_DIMS,
};

use crate::config::TactileChannelExtra;
use crate::decode::{decode_point_cloud2, PointCloud2Sample};
use crate::driver_name;

/// `sensor_msgs::msg::PointField::FLOAT32`.
const POINTFIELD_FLOAT32: u8 = 7;

/// Fixed Phase 1 tactile layout: 5×5 heatmap = 25 points.
const TACTILE_POINT_COUNT: u32 = 25;
/// Fixed projection of PointCloud2 fields into the six output slots.
const TACTILE_FIELD_MAP: [&str; 6] = ["x", "y", "z", "fx", "fy", "fz"];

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

fn run_device(device: BinaryDeviceConfig) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("tactile-cora: cannot reach cora bridge: {e}"))?;

    let mut handles = Vec::new();
    let mut subscribed_topics = Vec::new();

    for channel in device.channels.iter().filter(|c| c.enabled).cloned() {
        validate_channel(&device, &channel)?;
        let channel_extra = TactileChannelExtra::parse(&device, &channel)?;
        let (bus_root, rollio_channel_type) = channel_bus_binding(&device, &channel);

        client
            .relay_subscribe(&channel_extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
            .map_err(|e| {
                format!(
                    "tactile-cora: relay_subscribe(\"{}\") failed: {e}",
                    channel_extra.cora_topic
                )
            })?;
        subscribed_topics.push(channel_extra.cora_topic.clone());
        tracing::info!(
            "tactile-cora: relaying channel \"{}\" <- cora topic \"{}\", iceoryx2 service \"{}\", N={}",
            channel.channel_type,
            channel_extra.cora_topic,
            channel_sample_service_name(&bus_root, &rollio_channel_type, "tactile_point_cloud2"),
            TACTILE_POINT_COUNT,
        );

        let cora_topic = channel_extra.cora_topic.clone();
        let stop_flag = Arc::clone(&stop);
        let thread = std::thread::Builder::new()
            .name(format!("tactile-cora-{rollio_channel_type}"))
            .spawn(move || run_channel(bus_root, rollio_channel_type, cora_topic, stop_flag))?;
        handles.push(thread);
    }

    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }
    tracing::info!("tactile-cora: stop signal received; tearing down");

    for h in handles {
        let _ = h.join();
    }
    for topic in &subscribed_topics {
        if let Err(e) = client.relay_unsubscribe(topic, DEFAULT_RPC_TIMEOUT) {
            tracing::warn!(topic, error = %e, "tactile-cora: relay_unsubscribe failed");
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
            "device \"{}\" channel \"{}\": tactile-cora requires kind=sensor (got {:?})",
            device.name, channel.channel_type, channel.kind
        )
        .into());
    }
    if !channel
        .publish_sensors
        .contains(&SensorStateKind::TactilePointCloud2)
    {
        return Err(format!(
            "device \"{}\" channel \"{}\": publish_sensors must contain \"tactile_point_cloud2\"",
            device.name, channel.channel_type
        )
        .into());
    }
    Ok(())
}

struct TactilePublish {
    ts_us: u64,
    /// Flat [N*6 * 4] byte vector, little-endian f32 per slot.
    payload: Vec<u8>,
}

struct TactileConverter {
    expected_n: u32,
    field_map: [String; 6],
    channel_type: String,
    topic: String,
    layout: Option<TactileLayout>,
    warn_bigendian: bool,
    warn_count_mismatch: bool,
    warn_datatype: bool,
    warn_missing_field: bool,
    warn_short_payload: bool,
}

#[derive(Clone)]
struct TactileLayout {
    point_step: u32,
    fields: Vec<FieldSignature>,
    slot_offsets: [Option<u32>; 6],
}

#[derive(Clone, PartialEq, Eq)]
struct FieldSignature {
    name: String,
    offset: u32,
    datatype: u8,
    count: u32,
}

impl TactileConverter {
    fn new(expected_n: u32, field_map: [String; 6], channel_type: String, topic: String) -> Self {
        Self {
            expected_n,
            field_map,
            channel_type,
            topic,
            layout: None,
            warn_bigendian: false,
            warn_count_mismatch: false,
            warn_datatype: false,
            warn_missing_field: false,
            warn_short_payload: false,
        }
    }

    fn convert(&mut self, sample: &PointCloud2Sample) -> Result<TactilePublish, ()> {
        if sample.is_bigendian {
            if !self.warn_bigendian {
                self.warn_bigendian = true;
                tracing::warn!(
                    "tactile-cora[{}]: dropping is_bigendian=true PointCloud2 from {} \
                     (Phase 1 supports little-endian only)",
                    self.channel_type,
                    self.topic
                );
            }
            return Err(());
        }

        let n_message = sample.width.saturating_mul(sample.height);
        if n_message != self.expected_n {
            if !self.warn_count_mismatch {
                self.warn_count_mismatch = true;
                tracing::warn!(
                    "tactile-cora[{}]: dropping PointCloud2 ({} x {} = {} points) \
                     mismatching fixed tactile_point_count={} on {}",
                    self.channel_type,
                    sample.width,
                    sample.height,
                    n_message,
                    self.expected_n,
                    self.topic,
                );
            }
            return Err(());
        }

        let n = self.expected_n as usize;
        let point_step = sample.point_step as usize;
        let required_bytes = point_step.saturating_mul(n);
        if sample.data.len() < required_bytes {
            if !self.warn_short_payload {
                self.warn_short_payload = true;
                tracing::warn!(
                    "tactile-cora[{}]: dropping PointCloud2 on {}: data.len={} \
                     < required={} (point_step={} * N={})",
                    self.channel_type,
                    self.topic,
                    sample.data.len(),
                    required_bytes,
                    sample.point_step,
                    n,
                );
            }
            return Err(());
        }

        let slot_offsets = self.ensure_layout(sample)?;
        let mut payload: Vec<u8> = vec![0u8; 6 * 4 * n];
        for i in 0..n {
            let row_off = i * point_step;
            let row = &sample.data[row_off..row_off + point_step];
            for (slot, off_opt) in slot_offsets.iter().enumerate() {
                let value: f32 = match off_opt {
                    Some(off) => {
                        let s = *off as usize;
                        if s + 4 > row.len() {
                            0.0
                        } else {
                            let bytes = [row[s], row[s + 1], row[s + 2], row[s + 3]];
                            f32::from_le_bytes(bytes)
                        }
                    }
                    None => 0.0,
                };
                let out_off = (i * 6 + slot) * 4;
                payload[out_off..out_off + 4].copy_from_slice(&value.to_le_bytes());
            }
        }

        Ok(TactilePublish {
            ts_us: sample.ts_us,
            payload,
        })
    }

    fn ensure_layout(&mut self, sample: &PointCloud2Sample) -> Result<[Option<u32>; 6], ()> {
        if let Some(layout) = &self.layout {
            if layout.matches(sample) {
                return Ok(layout.slot_offsets);
            }
        }

        let signature = field_signature(sample);
        let mut slot_offsets: [Option<u32>; 6] = [None; 6];
        for (slot, name) in self.field_map.iter().enumerate() {
            if name.is_empty() {
                continue;
            }
            match sample.fields.iter().find(|f| f.name == *name) {
                Some(f) if f.datatype != POINTFIELD_FLOAT32 => {
                    if !self.warn_datatype {
                        self.warn_datatype = true;
                        tracing::warn!(
                            "tactile-cora[{}]: dropping PointCloud2 on {}: field \"{}\" \
                             has datatype={} (Phase 1 requires FLOAT32={})",
                            self.channel_type,
                            self.topic,
                            name,
                            f.datatype,
                            POINTFIELD_FLOAT32,
                        );
                    }
                    return Err(());
                }
                Some(f) => slot_offsets[slot] = Some(f.offset),
                None => {
                    if !self.warn_missing_field {
                        self.warn_missing_field = true;
                        tracing::warn!(
                            "tactile-cora[{}]: dropping PointCloud2 on {}: field \"{}\" \
                             not present (available={:?})",
                            self.channel_type,
                            self.topic,
                            name,
                            sample.fields.iter().map(|f| &f.name).collect::<Vec<_>>(),
                        );
                    }
                    return Err(());
                }
            }
        }

        let layout = TactileLayout {
            point_step: sample.point_step,
            fields: signature,
            slot_offsets,
        };
        self.layout = Some(layout);
        Ok(slot_offsets)
    }
}

impl TactileLayout {
    fn matches(&self, sample: &PointCloud2Sample) -> bool {
        self.point_step == sample.point_step
            && self.fields.len() == sample.fields.len()
            && self.fields.iter().zip(&sample.fields).all(|(a, b)| {
                a.name == b.name
                    && a.offset == b.offset
                    && a.datatype == b.datatype
                    && a.count == b.count
            })
    }
}

fn field_signature(sample: &PointCloud2Sample) -> Vec<FieldSignature> {
    sample
        .fields
        .iter()
        .map(|f| FieldSignature {
            name: f.name.clone(),
            offset: f.offset,
            datatype: f.datatype,
            count: f.count,
        })
        .collect()
}

type SamplePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, [u8], SensorFrameHeader>;
type ShutdownSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type ChannelModePublisher =
    iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;

/// Per-channel worker: relay subscriber → decode → project → sample publisher,
/// on its own iceoryx2 node, until the stop flag flips or a `Shutdown` lands.
fn run_channel(
    bus_root: String,
    rollio_channel_type: String,
    cora_topic: String,
    stop: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let n = TACTILE_POINT_COUNT as usize;
    let field_map: [String; 6] = TACTILE_FIELD_MAP.map(String::from);

    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("tactile-cora: NodeBuilder failed: {e}").into()
        })?;

    let relay =
        RelaySubscriber::open(&node, &cora_topic).map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("tactile-cora: relay subscriber open failed: {e}").into()
        })?;
    let publisher = open_sample_publisher(&node, &bus_root, &rollio_channel_type, n)?;
    let shutdown = open_shutdown_subscriber(&node)?;
    let mode_info = open_mode_info_publisher(&node, &bus_root, &rollio_channel_type)?;
    let _ = mode_info.send_copy(DeviceChannelMode::Enabled);

    let payload_bytes = 6 * 4 * n;
    let mut shape_arr = [0u32; SENSOR_FRAME_MAX_DIMS];
    shape_arr[0] = n as u32;
    shape_arr[1] = 6;
    let mut sample_index: u64 = 0;
    let mut decode_failures: u64 = 0;

    // The Cora producer stamps point-cloud samples against its own clock — NOT
    // this host's CLOCK_MONOTONIC — so anchor against the device's own
    // timestamps (offset fixed at the first sample) to align the stream to its
    // host receipt time while preserving intra-stream deltas.
    let mut clock_offset = DeviceClockOffset::new();
    let mut converter =
        TactileConverter::new(n as u32, field_map, rollio_channel_type, cora_topic.clone());

    loop {
        if stop.load(Ordering::Relaxed) || drain_shutdown_events(&shutdown)? {
            stop.store(true, Ordering::Relaxed);
            let _ = mode_info.send_copy(DeviceChannelMode::Disabled);
            return Ok(());
        }

        let mut publish_err: Option<Box<dyn Error + Send + Sync>> = None;
        let count = relay
            .poll(|frame| {
                if publish_err.is_some() {
                    return;
                }
                let mut sample = match decode_point_cloud2(frame.bytes) {
                    Ok(s) => s,
                    Err(e) => {
                        decode_failures += 1;
                        if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                            tracing::warn!(
                                topic = %cora_topic,
                                failures = decode_failures,
                                error = %e,
                                "tactile-cora: CDR decode failed (frame skipped)"
                            );
                        }
                        return;
                    }
                };
                // Header stamp unset → fall back to the bridge relay timestamp.
                if sample.ts_us == 0 {
                    sample.ts_us = frame.ts_us;
                }
                let Ok(item) = converter.convert(&sample) else {
                    return;
                };
                if !clock_offset.observe(item.ts_us) {
                    // Host wall clock not yet NTP-synced; these pre-recording
                    // samples would freeze a decades-wrong offset. Drop them.
                    return;
                }
                if item.payload.len() != payload_bytes {
                    tracing::error!(
                        "tactile-cora: payload size mismatch (got {}, expected {}); dropping",
                        item.payload.len(),
                        payload_bytes
                    );
                    return;
                }
                if let Err(e) = publish_sample(
                    &publisher,
                    clock_offset.to_unix_us(item.ts_us),
                    &item.payload,
                    &shape_arr,
                    sample_index,
                ) {
                    publish_err = Some(e);
                    return;
                }
                sample_index = sample_index.saturating_add(1);
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("tactile-cora: relay poll failed: {e}").into()
            })?;

        if let Some(e) = publish_err {
            return Err(e);
        }
        if count == 0 {
            // Idle backoff only (data path stays tight). 5ms (~200Hz) keeps
            // sub-frame latency above the ~83Hz source at half the 2ms wake CPU.
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

fn publish_sample(
    publisher: &SamplePublisher,
    ts_us: u64,
    payload: &[u8],
    shape: &[u32; SENSOR_FRAME_MAX_DIMS],
    sample_index: u64,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let header = SensorFrameHeader {
        timestamp_us: ts_us,
        sample_index,
        sensor_kind: SensorStateKind::TactilePointCloud2 as u32,
        dtype: SensorDType::F32,
        ndim: 2,
        _pad: [0; 2],
        shape: *shape,
    };
    let sample = publisher.loan_slice_uninit(payload.len()).map_err(
        |e| -> Box<dyn Error + Send + Sync> {
            format!("tactile-cora: loan_slice_uninit failed: {e}").into()
        },
    )?;
    let mut sample = sample;
    *sample.user_header_mut() = header;
    let sample = sample.write_from_slice(payload);
    sample.send().map_err(|e| -> Box<dyn Error + Send + Sync> {
        format!("tactile-cora: publisher.send failed: {e}").into()
    })?;
    Ok(())
}

fn open_sample_publisher(
    node: &Node<ipc::Service>,
    bus_root: &str,
    channel_type: &str,
    n: usize,
) -> Result<SamplePublisher, Box<dyn Error + Send + Sync>> {
    let topic = channel_sample_service_name(
        bus_root,
        channel_type,
        SensorStateKind::TactilePointCloud2.topic_suffix(),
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
            format!("tactile-cora: open_or_create sample service \"{topic}\": {e}").into()
        })?;
    let publisher = service
        .publisher_builder()
        .initial_max_slice_len(n * 6 * SensorDType::F32.byte_size())
        .allocation_strategy(AllocationStrategy::PowerOfTwo)
        .create()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("tactile-cora: publisher_builder failed: {e}").into()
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
            format!("tactile-cora: open_or_create control/events: {e}").into()
        })?;
    let subscriber =
        service
            .subscriber_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("tactile-cora: subscriber_builder failed: {e}").into()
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
            format!("tactile-cora: open_or_create mode/info: {e}").into()
        })?;
    let publisher =
        service
            .publisher_builder()
            .create()
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("tactile-cora: mode publisher_builder failed: {e}").into()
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
                return Err(format!("tactile-cora: shutdown receive failed: {e}").into());
            }
        }
    }
}
