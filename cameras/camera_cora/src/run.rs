//! Runtime data plane: for each enabled camera channel, ask the cora bridge to
//! relay its ROS topic, then run a worker thread that subscribes to
//! `cora/relay/<topic>`, decodes each raw-CDR `Image` / `CompressedVideo` frame
//! locally (no DDS participant) and republishes a `CameraFrameHeader` frame on
//! the channel's `channel_frames_service_name(..)` iceoryx2 service — the same
//! wire format every other Rollio camera driver uses.
//!
//! H.264 channels MUST reassemble the cora SDK's one-NAL-per-sample stream into
//! whole Annex-B access units via [`EagerCoraSdkNalAssembler`] before
//! publishing; raw channels carry their dims per-frame from the CDR.

use std::error::Error;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber, DEFAULT_RPC_TIMEOUT};
use iceoryx2::prelude::*;
use rollio_bus::{channel_frames_service_name, relay_profile_for, CORA_RELAY_CAMERA_INITIAL_SLICE};
use rollio_types::config::BinaryDeviceConfig;
use rollio_types::messages::{CameraFrameHeader, PixelFormat};

use crate::config::{AnnexBValidation, CameraChannelExtra};
use crate::decode::{decode_compressed_video, decode_image};
use crate::descriptor::{ChannelKind, DRIVER};
use crate::frames::{nv12_to_bgr24, FramesPublisher};
use crate::h264_annexb::{has_annexb_start_code, scan_sps_pps, EagerCoraSdkNalAssembler};

/// Relay subscribe round-trip deadline (> the bridge's 3s discovery wait).
const RELAY_SUBSCRIBE_TIMEOUT: Duration = Duration::from_secs(6);
/// How long to wait for a channel's ROS topic to appear in the bridge's
/// discovery snapshot before giving up. A freshly controller-spawned bridge
/// discovers the reliable `CompressedVideo` (h264) writers ~15-20s after start —
/// much slower than the raw `Image` topics — so we poll the snapshot first
/// rather than letting a single 3s `relay_subscribe` window fail the device.
const TOPIC_DISCOVERY_DEADLINE: Duration = Duration::from_secs(45);
/// Initial publisher slot for h264 AUs (PowerOfTwo grows it if needed).
const H264_INITIAL_SLICE: usize = 64 * 1024;
/// Relay leaf type used to select the camera capacity profile — must match the
/// bridge's publisher profile for the topic.
const RAW_LEAF: &str = "Image";
const H264_LEAF: &str = "CompressedVideo";

pub struct RunArgs {
    pub config: Option<PathBuf>,
    pub config_inline: Option<String>,
    pub dry_run: bool,
}

/// Pick the publish timestamp: prefer the decoded message stamp, fall back to
/// the relay frame's bridge-side stamp when the message carried none.
fn pick_ts(msg_ts: u64, frame_ts: u64) -> u64 {
    if msg_ts != 0 {
        msg_ts
    } else {
        frame_ts
    }
}

pub fn run(args: RunArgs) -> Result<(), Box<dyn Error>> {
    let device = load_device(&args)?;
    let plan = resolve_plan(&device)?;
    if args.dry_run {
        print_plan(&device, &plan);
        return Ok(());
    }
    run_device(device, plan)
}

fn load_device(args: &RunArgs) -> Result<BinaryDeviceConfig, Box<dyn Error>> {
    let device = if let Some(path) = &args.config {
        BinaryDeviceConfig::from_file(path)?
    } else if let Some(inline) = &args.config_inline {
        inline.parse::<BinaryDeviceConfig>()?
    } else {
        return Err("run requires either --config or --config-inline".into());
    };
    if device.driver != DRIVER {
        return Err(format!(
            "device \"{}\" uses driver \"{}\", expected {}",
            device.name, device.driver, DRIVER
        )
        .into());
    }
    Ok(device)
}

/// One resolved worker plan entry: the channel type plus its parsed extras.
struct ChannelPlan {
    channel_type: String,
    extra: CameraChannelExtra,
}

fn resolve_plan(device: &BinaryDeviceConfig) -> Result<Vec<ChannelPlan>, Box<dyn Error>> {
    let mut plan = Vec::new();
    for channel in device.channels.iter().filter(|c| c.enabled) {
        let extra = CameraChannelExtra::parse(device, channel)?;
        plan.push(ChannelPlan {
            channel_type: channel.channel_type.clone(),
            extra,
        });
    }
    Ok(plan)
}

fn print_plan(device: &BinaryDeviceConfig, plan: &[ChannelPlan]) {
    println!(
        "{DRIVER}: dry-run plan for device \"{}\" (bus_root={}) — {} enabled channel(s)",
        device.name,
        device.bus_root,
        plan.len()
    );
    for p in plan {
        let frames = channel_frames_service_name(&device.bus_root, &p.channel_type);
        let kind = match p.extra.kind {
            ChannelKind::RawImage => "raw_image",
            ChannelKind::H264AnnexB => "h264",
        };
        println!(
            "  channel={} kind={} cora_topic={} pixel_format={:?} convert_to_bgr8={} frames_service={}",
            p.channel_type, kind, p.extra.cora_topic, p.extra.pixel_format, p.extra.convert_to_bgr8, frames
        );
    }
}

/// Poll the bridge discovery snapshot until `topic` appears, the `stop` flag is
/// set, or [`TOPIC_DISCOVERY_DEADLINE`] elapses. Returns true when discovered.
fn wait_for_topic_discovered(client: &CoraBridgeClient, topic: &str, stop: &AtomicBool) -> bool {
    let deadline = Instant::now() + TOPIC_DISCOVERY_DEADLINE;
    let mut logged_wait = false;
    loop {
        if stop.load(Ordering::Relaxed) {
            return false;
        }
        match client.list_topics(DEFAULT_RPC_TIMEOUT) {
            Ok(topics) if topics.iter().any(|t| t.topic == topic) => return true,
            Ok(_) => {
                if !logged_wait {
                    tracing::info!(topic, "{DRIVER}: waiting for cora topic discovery");
                    logged_wait = true;
                }
            }
            Err(e) => {
                tracing::warn!(topic, error = %e, "{DRIVER}: list_topics during discovery wait failed");
            }
        }
        if Instant::now() >= deadline {
            return false;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

fn run_device(device: BinaryDeviceConfig, plan: Vec<ChannelPlan>) -> Result<(), Box<dyn Error>> {
    let stop = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&stop))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, Arc::clone(&stop))?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("{DRIVER}: cannot reach cora bridge: {e}"))?;

    let bus_root = device.bus_root.clone();
    let mut handles = Vec::new();
    let mut subscribed_topics = Vec::new();

    for p in plan {
        // Wait for the topic to be discovered before subscribing: the bridge's
        // own relay_subscribe only waits 3s for discovery, and a fresh bridge
        // discovers h264 (CompressedVideo) writers well after that — so without
        // this the camera device would crash-loop until discovery happened to
        // land inside a 3s window.
        if !wait_for_topic_discovered(&client, &p.extra.cora_topic, &stop) {
            if stop.load(Ordering::Relaxed) {
                return Ok(());
            }
            return Err(format!(
                "{DRIVER}: cora topic \"{}\" not discovered by the bridge within {:?}",
                p.extra.cora_topic, TOPIC_DISCOVERY_DEADLINE
            )
            .into());
        }
        client
            .relay_subscribe(&p.extra.cora_topic, RELAY_SUBSCRIBE_TIMEOUT)
            .map_err(|e| {
                format!(
                    "{DRIVER}: relay_subscribe(\"{}\") failed: {e}",
                    p.extra.cora_topic
                )
            })?;
        subscribed_topics.push(p.extra.cora_topic.clone());
        tracing::info!(
            "{DRIVER}: relaying channel \"{}\" <- cora topic \"{}\" kind={:?}",
            p.channel_type,
            p.extra.cora_topic,
            p.extra.kind,
        );

        let frames_service = channel_frames_service_name(&bus_root, &p.channel_type);
        let stop_flag = Arc::clone(&stop);
        let channel_type = p.channel_type.clone();
        let thread = std::thread::Builder::new()
            .name(format!("camera-cora-{channel_type}"))
            .spawn(move || run_channel(p.extra, frames_service, stop_flag))?;
        handles.push(thread);
    }

    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }

    tracing::info!("{DRIVER}: stop signal received; tearing down");
    for h in handles {
        match h.join() {
            Ok(Ok(())) => {}
            Ok(Err(e)) => tracing::error!(error = %e, "{DRIVER}: worker thread exited with error"),
            Err(_) => tracing::error!("{DRIVER}: worker thread panicked"),
        }
    }
    for topic in &subscribed_topics {
        if let Err(e) = client.relay_unsubscribe(topic, DEFAULT_RPC_TIMEOUT) {
            tracing::warn!(topic, error = %e, "{DRIVER}: relay_unsubscribe failed");
        }
    }
    Ok(())
}

/// Per-channel worker: relay subscriber → decode → republish CameraFrameHeader.
/// Owns its own iceoryx2 node + subscriber + publisher (the iceoryx2 publisher
/// is `!Send`, so it must stay on this thread).
fn run_channel(
    extra: CameraChannelExtra,
    frames_service: String,
    stop: Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()
        .map_err(|e| -> Box<dyn Error + Send + Sync> {
            format!("{DRIVER}: NodeBuilder failed: {e}").into()
        })?;

    let (leaf, initial_slice) = match extra.kind {
        ChannelKind::RawImage => (RAW_LEAF, CORA_RELAY_CAMERA_INITIAL_SLICE),
        ChannelKind::H264AnnexB => (H264_LEAF, H264_INITIAL_SLICE),
    };
    let relay =
        RelaySubscriber::open_with_profile(&node, &extra.cora_topic, relay_profile_for(leaf))
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!(
                    "{DRIVER}: relay subscriber open failed for \"{}\": {e}",
                    extra.cora_topic
                )
                .into()
            })?;
    let publisher = FramesPublisher::open(&node, &frames_service, initial_slice).map_err(
        |e| -> Box<dyn Error + Send + Sync> {
            format!("{DRIVER}: frames publisher open failed for \"{frames_service}\": {e}").into()
        },
    )?;

    match extra.kind {
        ChannelKind::RawImage => run_raw_channel(&extra, &relay, &publisher, &stop),
        ChannelKind::H264AnnexB => run_h264_channel(&extra, &relay, &publisher, &stop),
    }
}

fn run_raw_channel(
    extra: &CameraChannelExtra,
    relay: &RelaySubscriber,
    publisher: &FramesPublisher,
    stop: &Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let mut frame_index: u64 = 0;
    let mut decode_failures: u64 = 0;
    let mut convert_failures: u64 = 0;
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(());
        }
        let count = relay
            .poll(|frame| match decode_image(frame.bytes) {
                Ok(img) => {
                    let ts = pick_ts(img.ts_us, frame.ts_us);
                    let (payload, pixel_format): (Vec<u8>, PixelFormat) = if extra.convert_to_bgr8 {
                        match nv12_to_bgr24(&img.data, img.width, img.height, img.step) {
                            Some(bgr) => (bgr, PixelFormat::Bgr24),
                            None => {
                                convert_failures += 1;
                                if convert_failures == 1 || convert_failures.is_multiple_of(100) {
                                    tracing::warn!(
                                        topic = %extra.cora_topic,
                                        failures = convert_failures,
                                        width = img.width,
                                        height = img.height,
                                        step = img.step,
                                        "{DRIVER}: NV12->BGR24 convert failed (frame skipped)"
                                    );
                                }
                                return;
                            }
                        }
                    } else {
                        (img.data, PixelFormat::Nv12)
                    };
                    let hdr = CameraFrameHeader {
                        timestamp_us: ts,
                        width: img.width,
                        height: img.height,
                        pixel_format,
                        frame_index,
                    };
                    if let Err(e) = publisher.publish(hdr, &payload) {
                        tracing::warn!(topic = %extra.cora_topic, error = %e, "{DRIVER}: frame publish failed");
                    } else {
                        frame_index += 1;
                    }
                }
                Err(e) => {
                    decode_failures += 1;
                    if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                        tracing::warn!(
                            topic = %extra.cora_topic,
                            failures = decode_failures,
                            error = %e,
                            "{DRIVER}: Image CDR decode failed (frame skipped)"
                        );
                    }
                }
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("{DRIVER}: relay poll failed: {e}").into()
            })?;
        if count == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

fn run_h264_channel(
    extra: &CameraChannelExtra,
    relay: &RelaySubscriber,
    publisher: &FramesPublisher,
    stop: &Arc<AtomicBool>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let mut assembler = EagerCoraSdkNalAssembler::new();
    let mut frame_index: u64 = 0;
    let mut decode_failures: u64 = 0;

    loop {
        if stop.load(Ordering::Relaxed) {
            break;
        }
        let count = relay
            .poll(|frame| match decode_compressed_video(frame.bytes) {
                Ok(pkt) => {
                    let ts = pick_ts(pkt.ts_us, frame.ts_us);
                    assembler.feed(&pkt.data, ts);
                    while assembler.is_ready() {
                        if let Some((au, au_ts)) = assembler.take() {
                            publish_au(extra, publisher, &au, au_ts, &mut frame_index);
                        }
                    }
                }
                Err(e) => {
                    decode_failures += 1;
                    if decode_failures == 1 || decode_failures.is_multiple_of(100) {
                        tracing::warn!(
                            topic = %extra.cora_topic,
                            failures = decode_failures,
                            error = %e,
                            "{DRIVER}: CompressedVideo CDR decode failed (frame skipped)"
                        );
                    }
                }
            })
            .map_err(|e| -> Box<dyn Error + Send + Sync> {
                format!("{DRIVER}: relay poll failed: {e}").into()
            })?;
        if count == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    // Shutdown: flush any in-flight AU and drain.
    assembler.flush();
    while assembler.is_ready() {
        if let Some((au, au_ts)) = assembler.take() {
            publish_au(extra, publisher, &au, au_ts, &mut frame_index);
        }
    }
    Ok(())
}

/// Validate (per `annexb_validation`) and publish one assembled Annex-B AU.
fn publish_au(
    extra: &CameraChannelExtra,
    publisher: &FramesPublisher,
    au: &[u8],
    ts: u64,
    frame_index: &mut u64,
) {
    // Scan mode requires a leading start code; Auto/Metadata publish regardless
    // (the assembler only ever emits start-code-prefixed AUs anyway).
    if matches!(extra.annexb_validation, AnnexBValidation::Scan) && !has_annexb_start_code(au) {
        tracing::warn!(
            topic = %extra.cora_topic,
            "{DRIVER}: assembled AU lacks Annex-B start code (scan mode); dropped"
        );
        return;
    }
    // Keyframe detection is informational here (the downstream consumer scans
    // the stream itself); compute it so the log line is useful.
    let (_sps, _pps, _idr) = scan_sps_pps(au);
    let hdr = CameraFrameHeader {
        timestamp_us: ts,
        width: extra.width,
        height: extra.height,
        pixel_format: PixelFormat::H264AnnexB,
        frame_index: *frame_index,
    };
    if let Err(e) = publisher.publish(hdr, au) {
        tracing::warn!(topic = %extra.cora_topic, error = %e, "{DRIVER}: AU publish failed");
    } else {
        *frame_index += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pick_ts_prefers_message_stamp() {
        assert_eq!(pick_ts(42, 99), 42);
    }

    #[test]
    fn pick_ts_falls_back_to_frame_stamp() {
        assert_eq!(pick_ts(0, 99), 99);
    }
}
