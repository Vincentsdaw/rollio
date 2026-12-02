//! `query --json <id>` reports a single metadata channel. Because the id alone
//! cannot disambiguate `camera_info` vs `tf_static` (id = topic), `query` emits
//! a generic `"metadata"` channel and carries the cora topic in `optional_info`.
//! It deliberately omits `channel_kind`: `run` derives the decode path from the
//! bridge discovery snapshot (cora_topic → dds_type → kind), so the kind never
//! needs to round-trip through config/setup.

use rollio_types::config::{
    ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
    DirectJointCompatibility, CHANNEL_EXTRA_ROLE_KEY, CHANNEL_ROLE_METADATA,
};

use crate::{descriptor, driver_name};

pub const DEFAULT_CHANNEL_TYPE: &str = "metadata";

pub fn run(id: &str, json: bool) -> Result<(), Box<dyn std::error::Error>> {
    let default_name = descriptor::name_from_id(id);
    let cora_topic = descriptor::topic_from_id(id);

    let mut channel_extra = toml::Table::new();
    channel_extra.insert(
        "cora_topic".to_string(),
        toml::Value::String(cora_topic.clone()),
    );
    channel_extra.insert(
        CHANNEL_EXTRA_ROLE_KEY.to_string(),
        toml::Value::String(CHANNEL_ROLE_METADATA.to_string()),
    );

    let channel = DeviceQueryChannel {
        channel_type: DEFAULT_CHANNEL_TYPE.to_string(),
        kind: DeviceType::Sensor,
        available: true,
        channel_label: Some("Cora recording metadata (camera_info | tf_static)".to_string()),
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

    let device_optional_info = toml::Table::new();
    let device = DeviceQueryDevice {
        id: id.to_string(),
        device_class: "sensor".to_string(),
        device_label: "Cora recording-metadata aggregator".to_string(),
        default_device_name: Some(default_name.clone()),
        optional_info: device_optional_info,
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
            "{}: device id={} name={} class=sensor channel_type={} kind=sensor cora_topic={}",
            driver_name(),
            id,
            default_name,
            DEFAULT_CHANNEL_TYPE,
            cora_topic,
        );
    }
    Ok(())
}
