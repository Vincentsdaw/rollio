//! `validate <id> --channel-type ...` is declarative — this driver accepts any
//! mount id and only the four static camera channel_types
//! (left/right × raw/h264).

use serde_json::json;

use crate::descriptor;

fn supported_channel_types() -> Vec<&'static str> {
    descriptor::CHANNELS
        .iter()
        .map(|c| c.channel_type)
        .collect()
}

pub fn run(
    id: &str,
    channel_types: &[String],
    json: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    let supported = supported_channel_types();
    let mut unknown = Vec::new();
    for ct in channel_types {
        if !supported.iter().any(|s| s == ct) {
            unknown.push(ct.clone());
        }
    }
    let valid = unknown.is_empty();
    let report = json!({
        "driver": descriptor::DRIVER,
        "valid": valid,
        "id": id,
        "channel_types": channel_types,
        "unknown_channel_types": unknown,
        "supported_channel_types": supported,
    });
    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else if valid {
        println!("{} {} valid", descriptor::DRIVER, id);
    } else {
        println!(
            "{} {} invalid: unknown channel_types={:?}, supported={:?}",
            descriptor::DRIVER,
            id,
            report["unknown_channel_types"],
            supported,
        );
    }
    if valid {
        Ok(())
    } else {
        Err("camera-cora validate failed".into())
    }
}
