//! `query --json <id>` emits a `DeviceQueryResponse` describing this driver's
//! single episode-trigger "button" channel. button-cora is static-config: the
//! device has no live config at query time, only the id on the command line.
//!
//! NOTE: button-cora emits `EpisodeCommand` rather than sensor samples, so it
//! does not fit the sample-channel model cleanly. The channel is reported with
//! `kind=Sensor`, an empty `supported_sensor_kinds`, and a `role="episode"`
//! marker in `optional_info` so the setup UI (P6) can label it. The exact
//! setup→config translation is finalized in P6; here we only emit a coherent
//! discoverable descriptor and carry the `cora_topic` in channel extra.

use rollio_types::config::{
    ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
    DirectJointCompatibility, CHANNEL_EXTRA_ROLE_KEY, CHANNEL_ROLE_EPISODE,
};

use crate::{descriptor, driver_name};

pub const DEFAULT_CHANNEL_TYPE: &str = "button";

pub fn run(id: &str, json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let default_name = descriptor::name_from_id(id);
    let cora_topic = descriptor::topic_from_id(id);

    let mut channel_extra = toml::Table::new();
    channel_extra.insert("cora_topic".to_string(), toml::Value::String(cora_topic));
    // Marker so the setup UI (P6) can render this as an episode trigger rather
    // than a sample source.
    channel_extra.insert(
        CHANNEL_EXTRA_ROLE_KEY.to_string(),
        toml::Value::String(CHANNEL_ROLE_EPISODE.to_string()),
    );

    let channel = DeviceQueryChannel {
        channel_type: DEFAULT_CHANNEL_TYPE.to_string(),
        kind: DeviceType::Sensor,
        available: true,
        channel_label: Some("Cora button (episode trigger)".to_string()),
        default_name: Some(DEFAULT_CHANNEL_TYPE.to_string()),
        modes: vec!["enabled".to_string(), "disabled".to_string()],
        profiles: Vec::new(),
        supported_states: Vec::new(),
        supported_commands: Vec::new(),
        supports_fk: false,
        supports_ik: false,
        dof: None,
        default_control_frequency_hz: None,
        direct_joint_compatibility: DirectJointCompatibility::default(),
        defaults: ChannelCommandDefaults::default(),
        value_limits: Vec::new(),
        motion_limits: Default::default(),
        supported_sensor_kinds: Vec::new(),
        default_sample_rate_hz: None,
        sensor_shape_hints: std::collections::BTreeMap::new(),
        optional_info: channel_extra,
    };
    let device = DeviceQueryDevice {
        id: id.to_string(),
        device_class: "sensor".to_string(),
        device_label: "Cora button (episode trigger)".to_string(),
        default_device_name: Some(default_name.clone()),
        optional_info: toml::Table::new(),
        channels: vec![channel],
    };
    let response = DeviceQueryResponse {
        driver: driver_name().to_string(),
        devices: vec![device],
    };
    if json {
        println!("{}", serde_json::to_string_pretty(&response)?);
    } else {
        println!(
            "{}: device id={} name={} class=sensor channel_type={} role=episode",
            driver_name(),
            id,
            default_name,
            DEFAULT_CHANNEL_TYPE
        );
    }
    Ok(())
}
