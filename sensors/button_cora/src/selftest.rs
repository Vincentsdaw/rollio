//! `selftest` — live acceptance harness. Relay-subscribe one Bool topic, decode
//! each raw-CDR frame, count decoded/failed, report the last value. Exits
//! non-zero unless at least one frame decoded and none failed.

use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber};

use crate::decode::decode_bool;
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
    let mut last: Option<bool> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = subscriber.poll(|frame| match decode_bool(frame.bytes) {
            Ok(v) => {
                decoded += 1;
                last = Some(v);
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
    if let Some(v) = last {
        println!("  last sample: value={v}");
    }

    if decoded > 0 && failed == 0 {
        println!("SELFTEST PASS");
        Ok(())
    } else {
        Err(format!("SELFTEST FAIL: decoded={decoded} failed={failed}").into())
    }
}
