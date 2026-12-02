//! `selftest` — P3b live acceptance harness for tactile-cora.
//!
//! Talks straight to the bridge (no config, no sample publisher): relay
//! subscribe one topic, open its `cora/relay/<topic>` subscriber, decode each
//! raw-CDR PointCloud2 frame locally and count. Exits non-zero unless at least
//! one frame decoded and none failed.

use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber};

use crate::decode::{decode_point_cloud2, PointCloud2Sample};
use crate::driver_name;

pub fn run(topic: &str, secs: u64) -> Result<(), Box<dyn std::error::Error>> {
    let client = CoraBridgeClient::connect()
        .map_err(|e| format!("{}: cannot reach cora bridge: {e}", driver_name()))?;
    client
        .relay_subscribe(topic, Duration::from_secs(6))
        .map_err(|e| {
            format!(
                "{}: relay_subscribe(\"{topic}\") failed: {e}",
                driver_name()
            )
        })?;
    let subscriber = RelaySubscriber::open(client.node(), topic)
        .map_err(|e| format!("{}: relay subscriber open failed: {e}", driver_name()))?;

    let mut decoded: u64 = 0;
    let mut failed: u64 = 0;
    let mut last: Option<PointCloud2Sample> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = subscriber.poll(|frame| match decode_point_cloud2(frame.bytes) {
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
    let _ = client.relay_unsubscribe(topic, Duration::from_secs(2));

    println!(
        "{}: selftest topic={topic} decoded={decoded} failed={failed} in {secs}s",
        driver_name()
    );
    if let Some(s) = &last {
        let points = s.width.saturating_mul(s.height);
        let names: Vec<&str> = s.fields.iter().map(|f| f.name.as_str()).collect();
        println!(
            "  last sample: ts_us={} width={} height={} points={} point_step={} fields={:?}",
            s.ts_us, s.width, s.height, points, s.point_step, names
        );
    }

    if decoded > 0 && failed == 0 {
        println!("SELFTEST PASS");
        Ok(())
    } else {
        Err(format!("SELFTEST FAIL: decoded={decoded} failed={failed}").into())
    }
}
