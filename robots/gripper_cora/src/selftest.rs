//! `selftest` — P3b live acceptance harness for gripper-cora.
//!
//! Talks straight to the bridge (no config, no state publisher): relay
//! subscribe one topic, open its `cora/relay/<topic>` subscriber, decode each
//! raw-CDR JointState frame locally and count. Exits non-zero unless at least
//! one frame decoded and none failed.

use std::time::{Duration, Instant};

use cora_relay_client::{CoraBridgeClient, RelaySubscriber};

use crate::decode::{decode_joint_state, JointStateSample};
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
    let mut last: Option<JointStateSample> = None;
    let deadline = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < deadline {
        let n = subscriber.poll(|frame| match decode_joint_state(frame.bytes) {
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
        println!(
            "  last sample: ts_us={} names={:?} positions={:?} velocities={:?} efforts={:?}",
            s.ts_us, s.names, s.positions, s.velocities, s.efforts
        );
    }

    if decoded > 0 && failed == 0 {
        println!("SELFTEST PASS");
        Ok(())
    } else {
        Err(format!("SELFTEST FAIL: decoded={decoded} failed={failed}").into())
    }
}
