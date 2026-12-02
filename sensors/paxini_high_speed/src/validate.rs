//! Hardware and configuration validation for the PaXini high-speed board.

use serde_json::json;

use crate::config::{load_optional_device, PaxiniDeviceConfig, DRIVER_NAME};
use crate::transport::HighSpeedTransport;

pub fn run(
    id: &str,
    channel_types: &[String],
    json_output: bool,
    config: Option<&std::path::Path>,
    config_inline: Option<&str>,
) -> Result<(), Box<dyn std::error::Error>> {
    let configured = load_optional_device(config, config_inline)?;
    let config_error = configured.as_ref().and_then(|device| {
        if device.id != id {
            Some(format!(
                "validate id \"{id}\" does not match config id \"{}\"",
                device.id
            ))
        } else {
            PaxiniDeviceConfig::parse(device)
                .err()
                .map(|error| error.to_string())
        }
    });
    let type_error = channel_types
        .iter()
        .find(|channel| channel.trim().is_empty())
        .map(|channel| format!("channel type must not be empty (got {channel:?})"));
    let hardware_error = match HighSpeedTransport::open(id) {
        Ok(mut board) => board.get_version().err().map(|error| error.to_string()),
        Err(error) => Some(error.to_string()),
    };
    let error = config_error.or(type_error).or(hardware_error);
    let valid = error.is_none();
    if json_output {
        println!(
            "{}",
            serde_json::to_string_pretty(&json!({
                "driver": DRIVER_NAME,
                "valid": valid,
                "id": id,
                "channel_types": channel_types,
                "error": error,
            }))?
        );
    } else if let Some(error) = &error {
        println!("{DRIVER_NAME}: {id} invalid: {error}");
    } else {
        println!("{DRIVER_NAME}: {id} valid (PaXini high-speed board responded)");
    }
    if valid {
        Ok(())
    } else {
        Err(format!("{DRIVER_NAME} validation failed").into())
    }
}
