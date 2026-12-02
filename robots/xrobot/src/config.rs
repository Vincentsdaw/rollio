use std::collections::HashSet;
use std::path::{Path, PathBuf};

use rollio_types::config::{BinaryDeviceConfig, DeviceType, RobotStateKind};
use thiserror::Error;

use crate::frame::Hand;
use crate::transform::{PoseBasis, TransformError, XR_ROBOTICS_HEADSET_TO_WORLD};
use crate::DRIVER_NAME;

const DEFAULT_SDK_LIBRARY: &str = "/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so";

#[derive(Debug, Error)]
pub enum ConfigError {
    #[error("device uses driver \"{0}\", expected \"{DRIVER_NAME}\"")]
    WrongDriver(String),
    #[error("xrobot id must not be empty")]
    EmptyId,
    #[error("xrobot requires at least one enabled left_controller/right_controller channel")]
    MissingController,
    #[error("xrobot channel \"{0}\" is not an allowed controller channel")]
    InvalidChannel(String),
    #[error("xrobot channel \"{0}\" must be kind=robot")]
    WrongKind(String),
    #[error("xrobot channel \"{0}\" must have dof=6")]
    InvalidDof(String),
    #[error("xrobot channel \"{0}\" must publish pose and input")]
    MissingState(String),
    #[error("xrobot has duplicate controller hand \"{0}\"")]
    DuplicateHand(String),
    #[error("xrobot control_frequency_hz must be finite and positive")]
    InvalidRate,
    #[error("xrobot extra.{0} is obsolete; configure controller input in teleop control_groups")]
    ObsoleteExtra(&'static str),
    #[error("{0}")]
    InvalidBasis(#[from] TransformError),
    #[error("device extra.xr_basis must contain nine numbers")]
    InvalidBasisShape,
}

#[derive(Debug, Clone)]
pub struct ControllerRuntimeChannel {
    pub hand: Hand,
    pub channel_type: String,
}

#[derive(Debug, Clone)]
pub struct RuntimeConfig {
    pub id: String,
    pub bus_root: String,
    pub sdk_library: PathBuf,
    pub basis: PoseBasis,
    pub controllers: Vec<ControllerRuntimeChannel>,
}

impl RuntimeConfig {
    pub fn parse(device: &BinaryDeviceConfig) -> Result<Self, ConfigError> {
        if device.driver != DRIVER_NAME {
            return Err(ConfigError::WrongDriver(device.driver.clone()));
        }
        if device.id.trim().is_empty() {
            return Err(ConfigError::EmptyId);
        }
        for key in [
            "hand",
            "grip_threshold",
            "button_chord_ms",
            "gripper_max_width_m",
        ] {
            if device.extra.contains_key(key) {
                return Err(ConfigError::ObsoleteExtra(key));
            }
        }
        let mut hands = HashSet::new();
        let mut controllers = Vec::new();
        for channel in &device.channels {
            if !channel.enabled {
                continue;
            }
            let Some(hand_name) = channel.channel_type.strip_suffix("_controller") else {
                return Err(ConfigError::InvalidChannel(channel.channel_type.clone()));
            };
            let Some(hand) = Hand::parse(hand_name) else {
                return Err(ConfigError::InvalidChannel(channel.channel_type.clone()));
            };
            if channel.kind != DeviceType::Robot {
                return Err(ConfigError::WrongKind(channel.channel_type.clone()));
            }
            if channel.dof != Some(6) {
                return Err(ConfigError::InvalidDof(channel.channel_type.clone()));
            }
            if !channel.publish_states.contains(&RobotStateKind::Pose)
                || !channel
                    .publish_states
                    .contains(&RobotStateKind::ControllerInput)
            {
                return Err(ConfigError::MissingState(channel.channel_type.clone()));
            }
            if let Some(rate) = channel.control_frequency_hz {
                if !rate.is_finite() || rate <= 0.0 {
                    return Err(ConfigError::InvalidRate);
                }
            }
            if !hands.insert(hand) {
                return Err(ConfigError::DuplicateHand(hand.as_str().into()));
            }
            controllers.push(ControllerRuntimeChannel {
                hand,
                channel_type: channel.channel_type.clone(),
            });
        }
        if controllers.is_empty() {
            return Err(ConfigError::MissingController);
        }
        let sdk_library =
            PathBuf::from(string_extra(device, "sdk_library").unwrap_or(DEFAULT_SDK_LIBRARY));
        let basis = PoseBasis::new(parse_basis(device)?)?;
        Ok(Self {
            id: device.id.clone(),
            bus_root: device.bus_root.clone(),
            sdk_library,
            basis,
            controllers,
        })
    }
}

fn string_extra<'a>(device: &'a BinaryDeviceConfig, name: &str) -> Option<&'a str> {
    device.extra.get(name).and_then(toml::Value::as_str)
}

fn number(value: &toml::Value) -> Option<f64> {
    match value {
        toml::Value::Float(value) => Some(*value),
        toml::Value::Integer(value) => Some(*value as f64),
        _ => None,
    }
}

fn parse_basis(device: &BinaryDeviceConfig) -> Result<[f64; 9], ConfigError> {
    let Some(value) = device.extra.get("xr_basis") else {
        return Ok(XR_ROBOTICS_HEADSET_TO_WORLD);
    };
    let values = value
        .as_array()
        .ok_or(ConfigError::InvalidBasisShape)?
        .iter()
        .map(number)
        .collect::<Option<Vec<_>>>()
        .ok_or(ConfigError::InvalidBasisShape)?;
    values
        .try_into()
        .map_err(|_| ConfigError::InvalidBasisShape)
}

pub fn load_device(
    config: Option<&Path>,
    config_inline: Option<&str>,
) -> Result<BinaryDeviceConfig, Box<dyn std::error::Error>> {
    match (config, config_inline) {
        (Some(path), None) => Ok(BinaryDeviceConfig::from_file(path)?),
        (None, Some(text)) => Ok(text.parse::<BinaryDeviceConfig>()?),
        _ => Err("run requires exactly one of --config or --config-inline".into()),
    }
}

pub fn load_optional_device(
    config: Option<&Path>,
    config_inline: Option<&str>,
) -> Result<Option<BinaryDeviceConfig>, Box<dyn std::error::Error>> {
    match (config, config_inline) {
        (None, None) => Ok(None),
        (Some(path), None) => Ok(Some(BinaryDeviceConfig::from_file(path)?)),
        (None, Some(text)) => Ok(Some(text.parse::<BinaryDeviceConfig>()?)),
        _ => Err("--config and --config-inline are mutually exclusive".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device() -> BinaryDeviceConfig {
        r#"
name = "xrobot"
driver = "xrobot"
id = "local"
bus_root = "xrobot"

[[channels]]
channel_type = "left_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose", "input"]

[[channels]]
channel_type = "right_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose", "input"]
"#
        .parse()
        .unwrap()
    }

    #[test]
    fn parses_dual_controller_contract_without_limits() {
        let config = RuntimeConfig::parse(&device()).unwrap();
        assert_eq!(config.controllers.len(), 2);
        assert_eq!(config.controllers[0].hand, Hand::Left);
        assert_eq!(config.controllers[1].channel_type, "right_controller");
    }

    #[test]
    fn rejects_legacy_arm_gripper_channel() {
        let mut device = device();
        device.channels[0].channel_type = "right_arm".into();
        assert!(matches!(
            RuntimeConfig::parse(&device),
            Err(ConfigError::InvalidChannel(_))
        ));
    }

    #[test]
    fn rejects_xrobot_specific_input_extras() {
        let mut device = device();
        device
            .extra
            .insert("grip_threshold".into(), toml::Value::Float(0.7));
        assert!(matches!(
            RuntimeConfig::parse(&device),
            Err(ConfigError::ObsoleteExtra("grip_threshold"))
        ));
    }
}
