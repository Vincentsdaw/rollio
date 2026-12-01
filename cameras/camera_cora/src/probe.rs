//! `probe --json` asks the running cora bridge for its discovery snapshot and
//! reports one entry per static mount whose channel topics are present (with a
//! supported `Image` / `CompressedVideo` type). No DDS participant here.
//!
//! Per design C8 entries carry no resolution/fps — those are read at runtime
//! per frame. Each channel entry carries a `kind` discriminator
//! (`"raw_image"` | `"h264"`) and its C9 `record_default`.

use std::collections::HashMap;

use cora_relay_client::{ClientError, CoraBridgeClient, DEFAULT_RPC_TIMEOUT};
use serde_json::json;

use crate::descriptor::{self, ChannelKind};

fn kind_str(kind: ChannelKind) -> &'static str {
    match kind {
        ChannelKind::RawImage => "raw_image",
        ChannelKind::H264AnnexB => "h264",
    }
}

pub fn run(json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let topics = match CoraBridgeClient::connect()
        .and_then(|client| client.list_topics(DEFAULT_RPC_TIMEOUT))
    {
        Ok(topics) => topics,
        Err(ClientError::BridgeUnavailable(_)) => {
            eprintln!(
                "{}: cora bridge not running (no list RPC server); reporting no mounts",
                descriptor::DRIVER
            );
            Vec::new()
        }
        Err(e) => {
            eprintln!("{}: cora bridge list failed: {e}", descriptor::DRIVER);
            Vec::new()
        }
    };

    // topic -> dds_type, restricted to supported types.
    let supported: HashMap<&str, &str> = topics
        .iter()
        .filter(|t| descriptor::is_supported_type(&t.dds_type))
        .map(|t| (t.topic.as_str(), t.dds_type.as_str()))
        .collect();

    if std::env::var("ROLLIO_CORA_PROBE_DEBUG").is_ok() {
        for t in &topics {
            eprintln!(
                "{}: bridge topic={} type={} reliable={}",
                descriptor::DRIVER,
                t.topic,
                t.dds_type,
                t.reliable,
            );
        }
    }

    let mut entries: Vec<serde_json::Value> = descriptor::MOUNTS
        .iter()
        .filter_map(|mount| {
            let channels: Vec<serde_json::Value> = mount
                .channels
                .iter()
                .filter_map(|ch| {
                    let topic = descriptor::channel_topic(mount, ch);
                    if supported.contains_key(topic.as_str()) {
                        Some(json!({
                            "channel_type": ch.channel_type,
                            "cora_topic": topic,
                            "kind": kind_str(ch.kind),
                            "record_default": ch.default_record,
                        }))
                    } else {
                        None
                    }
                })
                .collect();
            if channels.is_empty() {
                return None;
            }
            Some(json!({
                "id": mount.id,
                "name": mount.name,
                "driver": descriptor::DRIVER,
                "type": descriptor::DEVICE_TYPE,
                "channels": channels,
            }))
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
            "{}: no Image/CompressedVideo camera topics reported by the cora bridge",
            descriptor::DRIVER
        );
    } else {
        for entry in &entries {
            println!("- {entry}");
        }
    }
    Ok(())
}
