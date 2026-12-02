//! `validate` exits non-zero when the supplied channel-types are incompatible.
//! button-cora serves any device id and only the `button` channel_type.

use serde_json::json;

use crate::driver_name;
use crate::query::DEFAULT_CHANNEL_TYPE;

pub fn run(
    id: &str,
    channel_types: &[String],
    json: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    let unknown: Vec<String> = channel_types
        .iter()
        .filter(|ct| ct.as_str() != DEFAULT_CHANNEL_TYPE)
        .cloned()
        .collect();
    let valid = unknown.is_empty();
    let report = json!({
        "driver": driver_name(),
        "valid": valid,
        "id": id,
        "channel_types": channel_types,
        "unknown_channel_types": unknown,
        "supported_channel_types": [DEFAULT_CHANNEL_TYPE],
    });
    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else if valid {
        println!("{} {} valid", driver_name(), id);
    } else {
        println!(
            "{} {} invalid: unknown channel_types={:?}, supported=[{}]",
            driver_name(),
            id,
            report["unknown_channel_types"],
            DEFAULT_CHANNEL_TYPE
        );
    }
    if valid {
        Ok(())
    } else {
        Err("button-cora validate failed".into())
    }
}
