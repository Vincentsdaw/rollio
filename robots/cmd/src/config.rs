//! WebSocket-specific config for `rollio-device-cmd`. The observation list and
//! manifest types are shared with `rollio-device-cmd-native` via the
//! `rollio_device_cmd_core` crate; see its `config` and `manifest` modules.

use rollio_device_cmd_core::config::observations_from_extra;
pub use rollio_device_cmd_core::config::ObservationSource;
pub use rollio_device_cmd_core::DRIVER_CMD as DRIVER_NAME;
use rollio_types::config::BinaryDeviceConfig;
use serde::Deserialize;
use std::error::Error;

pub const DEFAULT_LISTEN: &str = "0.0.0.0:9100";

#[derive(Debug, Clone, Deserialize)]
pub struct WebsocketConfig {
    #[serde(default = "default_listen")]
    pub listen: String,
    #[serde(default = "default_max_clients")]
    pub max_clients: usize,
}

fn default_listen() -> String {
    DEFAULT_LISTEN.to_string()
}

fn default_max_clients() -> usize {
    4
}

impl Default for WebsocketConfig {
    fn default() -> Self {
        Self {
            listen: DEFAULT_LISTEN.into(),
            max_clients: default_max_clients(),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct CmdConfig {
    pub websocket: WebsocketConfig,
    pub observations: Vec<ObservationSource>,
}

impl CmdConfig {
    pub fn from_device(device: &BinaryDeviceConfig) -> Result<Self, Box<dyn Error>> {
        let websocket = match device.extra.get("websocket") {
            Some(v) => v.clone().try_into()?,
            None => WebsocketConfig::default(),
        };
        let observations = observations_from_extra(&device.extra)?;
        Ok(Self {
            websocket,
            observations,
        })
    }
}
