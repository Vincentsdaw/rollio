//! Probe serial ports for a responding PaXini high-speed communication board.

use serde::Serialize;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::config::{load_optional_device, serial_description, DRIVER_NAME};
use crate::transport::HighSpeedTransport;

#[derive(Debug, Serialize)]
struct ProbeDevice {
    id: String,
    name: String,
    driver: &'static str,
    #[serde(rename = "type")]
    device_type: &'static str,
    transport: &'static str,
    baudrate: u32,
}

pub fn run(
    json: bool,
    config: Option<&Path>,
    config_inline: Option<&str>,
) -> Result<(), Box<dyn std::error::Error>> {
    let configured = load_optional_device(config, config_inline)?;
    let candidates = if let Some(device) = configured {
        if device.driver != DRIVER_NAME {
            return Err(format!(
                "probe config uses driver \"{}\", expected \"{DRIVER_NAME}\"",
                device.driver
            )
            .into());
        }
        vec![PathBuf::from(device.id)]
    } else {
        candidate_ports()
    };

    let mut devices = Vec::new();
    for path in candidates {
        let path_string = path.to_string_lossy().into_owned();
        let Ok(mut board) = HighSpeedTransport::open(&path_string) else {
            continue;
        };
        if board.get_version().is_err() {
            continue;
        }
        devices.push(ProbeDevice {
            id: path_string,
            name: serial_description(),
            driver: DRIVER_NAME,
            device_type: "sensor",
            transport: "serial",
            baudrate: crate::protocol::SERIAL_BAUD_RATE,
        });
    }
    devices.sort_by(|a, b| a.id.cmp(&b.id));
    if json {
        println!("{}", serde_json::to_string_pretty(&devices)?);
    } else if devices.is_empty() {
        println!("{DRIVER_NAME}: no responding PaXini high-speed boards found");
    } else {
        for device in &devices {
            println!("- {} ({})", device.id, device.name);
        }
    }
    Ok(())
}

fn candidate_ports() -> Vec<PathBuf> {
    // Keep the stable /dev/serial/by-id name when available, deduplicating its
    // ttyACM/ttyUSB target by canonical path.
    let mut paths: BTreeMap<String, PathBuf> = BTreeMap::new();
    for directory in ["/dev/serial/by-id", "/dev"] {
        let Ok(entries) = fs::read_dir(directory) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let name = path
                .file_name()
                .and_then(|name| name.to_str())
                .unwrap_or("");
            let candidate = directory == "/dev/serial/by-id"
                || name.starts_with("ttyACM")
                || name.starts_with("ttyUSB");
            if !candidate {
                continue;
            }
            let identity = fs::canonicalize(&path).unwrap_or_else(|_| path.clone());
            paths
                .entry(identity.to_string_lossy().into_owned())
                .or_insert(path);
        }
    }
    paths.into_values().collect()
}
