//! Configuration parsing for the PaXini high-speed communication board.

use std::collections::BTreeSet;

use rollio_types::config::{
    BinaryDeviceConfig, DeviceChannelConfigV2, DeviceType, SensorStateKind,
};
use thiserror::Error;

use crate::protocol::{MAX_MODULE_ID, S1610_POINT_COUNT, SERIAL_BAUD_RATE};

pub const DRIVER_NAME: &str = "paxini-high-speed";
pub const DEFAULT_SAMPLE_RATE_HZ: f64 = 83.3;
pub const MAX_SAMPLE_RATE_HZ: f64 = 83.3;

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("device \"{device}\" uses driver \"{driver}\", expected \"{DRIVER_NAME}\"")]
    WrongDriver { device: String, driver: String },
    #[error("device \"{device}\" channel \"{channel}\": module_id is required")]
    MissingModuleId { device: String, channel: String },
    #[error("device \"{device}\" channel \"{channel}\": module_id must be an integer")]
    ModuleIdType { device: String, channel: String },
    #[error("device \"{device}\" channel \"{channel}\": module_id must be in 0..={MAX_MODULE_ID}, got {module_id}")]
    ModuleIdRange {
        device: String,
        channel: String,
        module_id: i64,
    },
    #[error("device \"{device}\" has duplicate enabled module_id {module_id}")]
    DuplicateModuleId { device: String, module_id: u8 },
    #[error("device \"{device}\" channel \"{channel}\": kind must be sensor")]
    WrongKind { device: String, channel: String },
    #[error("device \"{device}\" channel \"{channel}\": publish_sensors must contain tactile_point_cloud2")]
    MissingSensorKind { device: String, channel: String },
    #[error("device \"{device}\" channel \"{channel}\": sample_rate_hz must be finite and in (0, {MAX_SAMPLE_RATE_HZ}], got {rate}")]
    InvalidSampleRate {
        device: String,
        channel: String,
        rate: f64,
    },
    #[error("device \"{device}\" has no enabled channels")]
    NoEnabledChannels { device: String },
    #[error("device \"{device}\" has duplicate output topic {bus_root}/{channel_type}")]
    DuplicateTopic {
        device: String,
        bus_root: String,
        channel_type: String,
    },
}

#[derive(Debug, Clone)]
pub struct PaxiniChannelConfig {
    pub channel_type: String,
    pub bus_root: String,
    pub module_id: u8,
    pub sample_rate_hz: f64,
}

#[derive(Debug, Clone)]
pub struct PaxiniDeviceConfig {
    pub id: String,
    pub channels: Vec<PaxiniChannelConfig>,
}

impl PaxiniDeviceConfig {
    pub fn parse(device: &BinaryDeviceConfig) -> Result<Self, ConfigError> {
        if device.driver != DRIVER_NAME {
            return Err(ConfigError::WrongDriver {
                device: device.name.clone(),
                driver: device.driver.clone(),
            });
        }

        let mut module_ids = BTreeSet::new();
        let mut topics = BTreeSet::new();
        let mut channels = Vec::new();
        for channel in device.channels.iter().filter(|channel| channel.enabled) {
            let extra = parse_channel_extra(device, channel)?;
            if !module_ids.insert(extra.module_id) {
                return Err(ConfigError::DuplicateModuleId {
                    device: device.name.clone(),
                    module_id: extra.module_id,
                });
            }
            let bus_root = channel
                .extra
                .get("rollio_bus_root")
                .and_then(toml::Value::as_str)
                .unwrap_or(&device.bus_root)
                .to_owned();
            let channel_type = channel
                .extra
                .get("rollio_channel_type")
                .and_then(toml::Value::as_str)
                .unwrap_or(&channel.channel_type)
                .to_owned();
            if !topics.insert((bus_root.clone(), channel_type.clone())) {
                return Err(ConfigError::DuplicateTopic {
                    device: device.name.clone(),
                    bus_root,
                    channel_type,
                });
            }
            channels.push(PaxiniChannelConfig {
                channel_type,
                bus_root,
                module_id: extra.module_id,
                sample_rate_hz: extra.sample_rate_hz,
            });
        }
        if channels.is_empty() {
            return Err(ConfigError::NoEnabledChannels {
                device: device.name.clone(),
            });
        }
        Ok(Self {
            id: device.id.clone(),
            channels,
        })
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PaxiniChannelExtra {
    pub module_id: u8,
    pub sample_rate_hz: f64,
}

pub fn parse_channel_extra(
    device: &BinaryDeviceConfig,
    channel: &DeviceChannelConfigV2,
) -> Result<PaxiniChannelExtra, ConfigError> {
    if channel.kind != DeviceType::Sensor {
        return Err(ConfigError::WrongKind {
            device: device.name.clone(),
            channel: channel.channel_type.clone(),
        });
    }
    if !channel
        .publish_sensors
        .contains(&SensorStateKind::TactilePointCloud2)
    {
        return Err(ConfigError::MissingSensorKind {
            device: device.name.clone(),
            channel: channel.channel_type.clone(),
        });
    }

    let module_id_value =
        channel
            .extra
            .get("module_id")
            .ok_or_else(|| ConfigError::MissingModuleId {
                device: device.name.clone(),
                channel: channel.channel_type.clone(),
            })?;
    let module_id = match module_id_value {
        toml::Value::Integer(value) => *value,
        _ => {
            return Err(ConfigError::ModuleIdType {
                device: device.name.clone(),
                channel: channel.channel_type.clone(),
            })
        }
    };
    if !(0..=i64::from(MAX_MODULE_ID)).contains(&module_id) {
        return Err(ConfigError::ModuleIdRange {
            device: device.name.clone(),
            channel: channel.channel_type.clone(),
            module_id,
        });
    }
    let sample_rate_hz = channel.sample_rate_hz.unwrap_or(DEFAULT_SAMPLE_RATE_HZ);
    if !sample_rate_hz.is_finite() || !(0.0..=MAX_SAMPLE_RATE_HZ).contains(&sample_rate_hz) {
        return Err(ConfigError::InvalidSampleRate {
            device: device.name.clone(),
            channel: channel.channel_type.clone(),
            rate: sample_rate_hz,
        });
    }
    Ok(PaxiniChannelExtra {
        module_id: module_id as u8,
        sample_rate_hz,
    })
}

pub fn load_device(
    config: Option<&std::path::Path>,
    config_inline: Option<&str>,
) -> Result<BinaryDeviceConfig, Box<dyn std::error::Error>> {
    let device = match (config, config_inline) {
        (Some(path), None) => BinaryDeviceConfig::from_file(path)?,
        (None, Some(text)) => text.parse::<BinaryDeviceConfig>()?,
        _ => return Err("run requires exactly one of --config or --config-inline".into()),
    };
    Ok(device)
}

pub fn load_optional_device(
    config: Option<&std::path::Path>,
    config_inline: Option<&str>,
) -> Result<Option<BinaryDeviceConfig>, Box<dyn std::error::Error>> {
    match (config, config_inline) {
        (None, None) => Ok(None),
        (Some(path), None) => Ok(Some(BinaryDeviceConfig::from_file(path)?)),
        (None, Some(text)) => Ok(Some(text.parse::<BinaryDeviceConfig>()?)),
        _ => Err("--config and --config-inline are mutually exclusive".into()),
    }
}

pub fn serial_description() -> String {
    format!("PaXini high-speed communication board @ {SERIAL_BAUD_RATE} baud")
}

pub const SHAPE_HINT: [u32; 2] = [S1610_POINT_COUNT as u32, 6];

#[cfg(test)]
mod tests {
    use super::*;

    fn device(module_a: i64, module_b: i64) -> BinaryDeviceConfig {
        let text = format!(
            r#"
name = "paxini"
driver = "paxini-high-speed"
id = "/dev/ttyACM0"
bus_root = "paxini"

[[channels]]
channel_type = "tactile_left"
kind = "sensor"
publish_sensors = ["tactile_point_cloud2"]
module_id = {module_a}

[[channels]]
channel_type = "tactile_right"
kind = "sensor"
publish_sensors = ["tactile_point_cloud2"]
module_id = {module_b}
"#
        );
        text.parse().unwrap()
    }

    #[test]
    fn parses_two_independent_s1610_channels() {
        let parsed = PaxiniDeviceConfig::parse(&device(5, 9)).unwrap();
        assert_eq!(parsed.channels.len(), 2);
        assert_eq!(parsed.channels[0].module_id, 5);
        assert_eq!(parsed.channels[1].module_id, 9);
        assert_eq!(parsed.channels[0].sample_rate_hz, DEFAULT_SAMPLE_RATE_HZ);
    }

    #[test]
    fn rejects_duplicate_module_ids() {
        assert!(matches!(
            PaxiniDeviceConfig::parse(&device(5, 5)),
            Err(ConfigError::DuplicateModuleId { module_id: 5, .. })
        ));
    }

    #[test]
    fn rejects_rate_above_sensor_output_frequency() {
        let mut device = device(5, 9);
        device.channels[0].sample_rate_hz = Some(90.0);
        assert!(matches!(
            PaxiniDeviceConfig::parse(&device),
            Err(ConfigError::InvalidSampleRate { rate: 90.0, .. })
        ));
    }
}
