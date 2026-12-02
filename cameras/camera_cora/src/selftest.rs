//! `selftest` — live acceptance harness for camera-cora.
//!
//! Talks straight to the bridge (no config, no frames publisher): for a named
//! mount, relay-subscribe each of its channels' cora topics, open their
//! `cora/relay/<topic>` subscribers, decode each raw-CDR `Image` /
//! `CompressedVideo` frame locally and count. For h264 a "decoded" frame is an
//! Annex-B access unit emitted by [`EagerCoraSdkNalAssembler`] — single relay
//! NALs that are still mid-assembly are not counted.
//!
//! PASS = every subscribed channel decoded > 0 && failed == 0.

use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber};
use rollio_bus::relay_profile_for;

use crate::decode::{decode_compressed_video, decode_image};
use crate::descriptor::{self, ChannelKind};
use crate::h264_annexb::{scan_sps_pps, EagerCoraSdkNalAssembler};

pub struct SelftestArgs {
    pub mount: String,
    pub secs: u64,
}

/// Per-channel result. `last` is a short human summary of the final decoded
/// sample (raw: `WxH encoding`; h264: `N bytes keyframe?`).
struct ChannelResult {
    channel_type: &'static str,
    topic: String,
    decoded: u64,
    failed: u64,
    last: Option<String>,
}

pub fn run(args: SelftestArgs) -> Result<(), Box<dyn std::error::Error>> {
    let mount = descriptor::mount_by_id(&args.mount).ok_or_else(|| {
        format!(
            "{}: unknown mount \"{}\" (known: {})",
            descriptor::DRIVER,
            args.mount,
            descriptor::MOUNTS
                .iter()
                .map(|m| m.id)
                .collect::<Vec<_>>()
                .join(", ")
        )
    })?;

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("{}: cannot reach cora bridge: {e}", descriptor::DRIVER))?;

    let mut results: Vec<ChannelResult> = Vec::new();
    for ch in mount.channels {
        let topic = descriptor::channel_topic(mount, ch);
        let result = match ch.kind {
            ChannelKind::RawImage => run_raw(&client, ch.channel_type, &topic, args.secs)?,
            ChannelKind::H264AnnexB => run_h264(&client, ch.channel_type, &topic, args.secs)?,
        };
        println!(
            "{}: selftest channel={} topic={} decoded={} failed={} in {}s",
            descriptor::DRIVER,
            result.channel_type,
            result.topic,
            result.decoded,
            result.failed,
            args.secs
        );
        if let Some(last) = &result.last {
            println!("  last sample: {last}");
        }
        results.push(result);
    }

    let all_pass = !results.is_empty() && results.iter().all(|r| r.decoded > 0 && r.failed == 0);
    let summary = results
        .iter()
        .map(|r| {
            format!(
                "{}({}) decoded={} failed={}",
                r.channel_type, r.topic, r.decoded, r.failed
            )
        })
        .collect::<Vec<_>>()
        .join(", ");

    if all_pass {
        println!("SELFTEST PASS [{summary}]");
        Ok(())
    } else {
        println!("SELFTEST INCOMPLETE [{summary}]");
        Err(format!("SELFTEST INCOMPLETE [{summary}]").into())
    }
}

fn run_raw(
    client: &CoraBridgeClient,
    channel_type: &'static str,
    topic: &str,
    secs: u64,
) -> Result<ChannelResult, Box<dyn std::error::Error>> {
    client
        .relay_subscribe(topic, Duration::from_secs(6))
        .map_err(|e| {
            format!(
                "{}: relay_subscribe(\"{topic}\") failed: {e}",
                descriptor::DRIVER
            )
        })?;
    let _guard = UnsubscribeGuard::new(client, topic);
    let sub = RelaySubscriber::open_with_profile(client.node(), topic, relay_profile_for("Image"))
        .map_err(|e| format!("{}: relay subscriber open failed: {e}", descriptor::DRIVER))?;

    let mut decoded = 0u64;
    let mut failed = 0u64;
    let mut last: Option<String> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = sub.poll(|frame| match decode_image(frame.bytes) {
            Ok(img) => {
                decoded += 1;
                last = Some(format!("{}x{} {}", img.width, img.height, img.encoding));
            }
            Err(_) => failed += 1,
        })?;
        if n == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    Ok(ChannelResult {
        channel_type,
        topic: topic.to_string(),
        decoded,
        failed,
        last,
    })
}

fn run_h264(
    client: &CoraBridgeClient,
    channel_type: &'static str,
    topic: &str,
    secs: u64,
) -> Result<ChannelResult, Box<dyn std::error::Error>> {
    client
        .relay_subscribe(topic, Duration::from_secs(6))
        .map_err(|e| {
            format!(
                "{}: relay_subscribe(\"{topic}\") failed: {e}",
                descriptor::DRIVER
            )
        })?;
    let _guard = UnsubscribeGuard::new(client, topic);
    let sub = RelaySubscriber::open_with_profile(
        client.node(),
        topic,
        relay_profile_for("CompressedVideo"),
    )
    .map_err(|e| format!("{}: relay subscriber open failed: {e}", descriptor::DRIVER))?;

    let mut assembler = EagerCoraSdkNalAssembler::new();
    let mut decoded = 0u64;
    let mut failed = 0u64;
    let mut last: Option<String> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = sub.poll(|frame| match decode_compressed_video(frame.bytes) {
            Ok(pkt) => {
                assembler.feed(&pkt.data, pkt.ts_us);
                while assembler.is_ready() {
                    if let Some((au, _ts)) = assembler.take() {
                        decoded += 1;
                        let (s, p, i) = scan_sps_pps(&au);
                        let keyframe = s && p && i;
                        last = Some(format!("{} bytes keyframe={keyframe}", au.len()));
                    }
                }
            }
            Err(_) => failed += 1,
        })?;
        if n == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    Ok(ChannelResult {
        channel_type,
        topic: topic.to_string(),
        decoded,
        failed,
        last,
    })
}

/// RAII guard: matching `relay_unsubscribe` on every drop path.
struct UnsubscribeGuard<'a> {
    client: &'a CoraBridgeClient,
    topic: String,
}

impl<'a> UnsubscribeGuard<'a> {
    fn new(client: &'a CoraBridgeClient, topic: &str) -> Self {
        Self {
            client,
            topic: topic.to_string(),
        }
    }
}

impl Drop for UnsubscribeGuard<'_> {
    fn drop(&mut self) {
        let _ = self
            .client
            .relay_unsubscribe(&self.topic, Duration::from_secs(2));
    }
}
