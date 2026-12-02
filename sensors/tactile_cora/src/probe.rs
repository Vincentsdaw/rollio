//! `probe --json` asks the running `rollio-cora-bridge` for its current
//! discovery snapshot (iceoryx2 `cora/bridge/list` RPC) and reports one entry
//! per discovered `sensor_msgs/PointCloud2` topic. No DDS participant is created
//! here — the bridge is the only process that touches DDS, and the tactile
//! layout is fixed (25-point 5×5), so no per-topic shape capture is needed.
//!
//! If the bridge is not running the probe degrades to an empty list (design §7).

use cora_relay_client::{ClientError, CoraBridgeClient, DEFAULT_RPC_TIMEOUT};
use serde_json::json;

use crate::{descriptor, driver_name};

pub fn run(json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let topics = match CoraBridgeClient::connect()
        .and_then(|client| client.list_topics(DEFAULT_RPC_TIMEOUT))
    {
        Ok(topics) => topics,
        Err(ClientError::BridgeUnavailable(_)) => {
            eprintln!(
                "{}: cora bridge not running (no list RPC server); reporting no topics",
                driver_name()
            );
            Vec::new()
        }
        Err(e) => {
            eprintln!("{}: cora bridge list failed: {e}", driver_name());
            Vec::new()
        }
    };

    if std::env::var("ROLLIO_CORA_PROBE_DEBUG").is_ok() {
        for t in &topics {
            eprintln!(
                "{}: bridge topic={} type={} reliable={}",
                driver_name(),
                t.topic,
                t.dds_type,
                t.reliable,
            );
        }
    }

    let mut entries: Vec<serde_json::Value> = topics
        .into_iter()
        .filter(|t| descriptor::is_supported_type(&t.dds_type))
        .map(|t| {
            json!({
                "id": descriptor::id_from_topic(&t.topic),
                "name": descriptor::name_from_topic(&t.topic),
                "driver": driver_name(),
                "type": descriptor::DEVICE_TYPE,
            })
        })
        .collect();
    entries.sort_by(|a, b| {
        a.get("id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .cmp(b.get("id").and_then(|v| v.as_str()).unwrap_or(""))
    });

    if json {
        println!("{}", serde_json::to_string_pretty(&entries)?);
    } else if entries.is_empty() {
        println!(
            "{}: no PointCloud2 topics reported by the cora bridge",
            driver_name()
        );
    } else {
        for entry in &entries {
            println!("- {entry}");
        }
    }
    Ok(())
}
