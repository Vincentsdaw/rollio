//! `selftest` — P5 live acceptance harness for metadata-cora.
//!
//! Talks straight to the bridge (no config, no metadata publisher): relay
//! subscribe one or two topics, open their `cora/relay/<topic>` subscribers,
//! decode each raw-CDR `CameraInfo` / `TFMessage` frame locally and count.
//! Exits non-zero unless at least one frame decoded and none failed across the
//! provided topics.

use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber};

use crate::decode::{decode_camera_info, decode_tf_message, CameraInfoSample, TfMessageSample};
use crate::driver_name;

pub struct SelftestArgs {
    pub camera_info: Option<String>,
    pub tf: Option<String>,
    pub secs: u64,
}

pub fn run(args: SelftestArgs) -> Result<(), Box<dyn std::error::Error>> {
    if args.camera_info.is_none() && args.tf.is_none() {
        return Err(format!(
            "{}: selftest requires at least one of --camera-info <topic> or --tf <topic>",
            driver_name()
        )
        .into());
    }

    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("{}: cannot reach cora bridge: {e}", driver_name()))?;

    // Per-topic results: (label, topic, decoded, failed). Pass only if every
    // requested topic had decoded > 0 && failed == 0 — a global sum hides the
    // case where one topic was never live (zero frames) while another worked.
    let mut results: Vec<(&'static str, String, u64, u64)> = Vec::new();

    if let Some(topic) = &args.camera_info {
        let (decoded, failed, last) = run_camera_info(&client, topic, args.secs)?;
        results.push(("camera_info", topic.clone(), decoded, failed));
        println!(
            "{}: selftest camera_info topic={topic} decoded={decoded} failed={failed} in {}s",
            driver_name(),
            args.secs
        );
        if let Some(s) = last {
            println!(
                "  last sample: ts_us={} frame_id={:?} width={} height={} distortion_model={:?} d_len={}",
                s.ts_us,
                s.frame_id,
                s.width,
                s.height,
                s.distortion_model,
                s.d.len(),
            );
        }
    }

    if let Some(topic) = &args.tf {
        let (decoded, failed, last) = run_tf(&client, topic, args.secs)?;
        results.push(("tf", topic.clone(), decoded, failed));
        println!(
            "{}: selftest tf topic={topic} decoded={decoded} failed={failed} in {}s",
            driver_name(),
            args.secs
        );
        if let Some(s) = last {
            println!(
                "  last sample: ts_us={} transforms={}",
                s.ts_us,
                s.transforms.len()
            );
        }
    }

    // Unsubscribes happen via the per-topic UnsubscribeGuard inside
    // `run_camera_info` / `run_tf` — no manual cleanup loop here.

    let all_pass = !results.is_empty()
        && results
            .iter()
            .all(|(_, _, decoded, failed)| *decoded > 0 && *failed == 0);

    let summary = results
        .iter()
        .map(|(label, topic, d, f)| format!("{label}({topic}) decoded={d} failed={f}"))
        .collect::<Vec<_>>()
        .join(", ");

    if all_pass {
        println!("SELFTEST PASS [{summary}]");
        Ok(())
    } else {
        Err(format!("SELFTEST FAIL [{summary}]").into())
    }
}

fn run_camera_info(
    client: &CoraBridgeClient,
    topic: &str,
    secs: u64,
) -> Result<(u64, u64, Option<CameraInfoSample>), Box<dyn std::error::Error>> {
    client
        .relay_subscribe(topic, Duration::from_secs(6))
        .map_err(|e| {
            format!(
                "{}: relay_subscribe(\"{topic}\") failed: {e}",
                driver_name()
            )
        })?;
    // Subscription is live on the bridge — guarantee a matching unsubscribe
    // on every exit path (including the open() error below), or we leak the
    // bridge-side refcount.
    let _unsub_guard = UnsubscribeGuard::new(client, topic);
    let subscriber = RelaySubscriber::open(client.node(), topic)
        .map_err(|e| format!("{}: relay subscriber open failed: {e}", driver_name()))?;

    let mut decoded: u64 = 0;
    let mut failed: u64 = 0;
    let mut last: Option<CameraInfoSample> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = subscriber.poll(|frame| match decode_camera_info(frame.bytes) {
            Ok(sample) => {
                decoded += 1;
                last = Some(sample);
            }
            Err(_) => failed += 1,
        })?;
        if n == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    Ok((decoded, failed, last))
}

fn run_tf(
    client: &CoraBridgeClient,
    topic: &str,
    secs: u64,
) -> Result<(u64, u64, Option<TfMessageSample>), Box<dyn std::error::Error>> {
    client
        .relay_subscribe(topic, Duration::from_secs(6))
        .map_err(|e| {
            format!(
                "{}: relay_subscribe(\"{topic}\") failed: {e}",
                driver_name()
            )
        })?;
    let _unsub_guard = UnsubscribeGuard::new(client, topic);
    let subscriber = RelaySubscriber::open(client.node(), topic)
        .map_err(|e| format!("{}: relay subscriber open failed: {e}", driver_name()))?;

    let mut decoded: u64 = 0;
    let mut failed: u64 = 0;
    let mut last: Option<TfMessageSample> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = subscriber.poll(|frame| match decode_tf_message(frame.bytes) {
            Ok(sample) => {
                decoded += 1;
                last = Some(sample);
            }
            Err(_) => failed += 1,
        })?;
        if n == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    Ok((decoded, failed, last))
}

/// RAII guard: once constructed (after a successful `relay_subscribe`),
/// guarantees a matching `relay_unsubscribe` on every drop path — including
/// `?` early returns from later steps like `RelaySubscriber::open`.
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
