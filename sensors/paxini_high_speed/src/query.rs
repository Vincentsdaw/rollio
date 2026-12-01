//! Static capability description for controller setup and runtime refresh.

use rollio_types::config::{
    ChannelCommandDefaults, DeviceQueryChannel, DeviceQueryDevice, DeviceQueryResponse, DeviceType,
    DirectJointCompatibility, SensorStateKind,
};

use crate::config::{
    load_optional_device, parse_channel_extra, DEFAULT_SAMPLE_RATE_HZ, DRIVER_NAME, SHAPE_HINT,
};
const DEFAULT_LEFT_MODULE_ID: u8 = 5;
const DEFAULT_RIGHT_MODULE_ID: u8 = 9;

#[derive(Debug, Clone)]
struct QueryChannel {
    channel_type: String,
    module_id: u8,
    enabled: bool,
}

pub fn run(
    id: &str,
    json: bool,
    config: Option<&std::path::Path>,
    config_inline: Option<&str>,
) -> Result<(), Box<dyn std::error::Error>> {
    let configured = load_optional_device(config, config_inline)?;
    let channels = if let Some(device) = configured.as_ref() {
        if device.driver != DRIVER_NAME {
            return Err(format!(
                "query config uses driver \"{}\", expected \"{DRIVER_NAME}\"",
                device.driver
            )
            .into());
        }
        if device.id != id {
            return Err(format!(
                "query id \"{id}\" does not match config id \"{}\"",
                device.id
            )
            .into());
        }
        device
            .channels
            .iter()
            .map(
                |channel| -> Result<QueryChannel, Box<dyn std::error::Error>> {
                    Ok(QueryChannel {
                        channel_type: channel.channel_type.clone(),
                        module_id: parse_channel_extra(device, channel)?.module_id,
                        enabled: channel.enabled,
                    })
                },
            )
            .collect::<Result<Vec<_>, _>>()?
    } else {
        vec![
            QueryChannel {
                channel_type: "tactile_left".to_owned(),
                module_id: DEFAULT_LEFT_MODULE_ID,
                enabled: true,
            },
            QueryChannel {
                channel_type: "tactile_right".to_owned(),
                module_id: DEFAULT_RIGHT_MODULE_ID,
                enabled: true,
            },
        ]
    };

    let channels = channels
        .into_iter()
        .map(channel_descriptor)
        .collect::<Vec<_>>();
    let device = DeviceQueryDevice {
        id: id.to_owned(),
        device_class: "sensor".to_owned(),
        device_label: "PaXini high-speed communication board (S1610)".to_owned(),
        default_device_name: Some("paxini".to_owned()),
        optional_info: [
            (
                "baudrate".to_owned(),
                toml::Value::Integer(crate::protocol::SERIAL_BAUD_RATE as i64),
            ),
            (
                "point_count".to_owned(),
                toml::Value::Integer(crate::protocol::S1610_POINT_COUNT as i64),
            ),
        ]
        .into_iter()
        .collect(),
        channels,
    };
    let response = DeviceQueryResponse {
        driver: DRIVER_NAME.to_owned(),
        devices: vec![device],
    };
    if json {
        println!("{}", serde_json::to_string_pretty(&response)?);
    } else {
        println!(
            "{DRIVER_NAME}: device id={id} channels={} shape=[25,6] sample_rate_hz={DEFAULT_SAMPLE_RATE_HZ}",
            response.devices[0].channels.len()
        );
    }
    Ok(())
}

fn channel_descriptor(channel: QueryChannel) -> DeviceQueryChannel {
    let mut shape_hints = std::collections::BTreeMap::new();
    shape_hints.insert(SensorStateKind::TactilePointCloud2, SHAPE_HINT.to_vec());
    let mut optional_info = toml::Table::new();
    optional_info.insert(
        "module_id".to_owned(),
        toml::Value::Integer(channel.module_id as i64),
    );
    optional_info.insert(
        "sensor_model".to_owned(),
        toml::Value::String("PX6AX-GEN3-IP-S1610-Elite".to_owned()),
    );
    DeviceQueryChannel {
        channel_type: channel.channel_type.clone(),
        kind: DeviceType::Sensor,
        available: channel.enabled,
        channel_label: Some(format!("PaXini S1610 module {}", channel.module_id)),
        default_name: Some(channel.channel_type),
        modes: vec!["enabled".to_owned(), "disabled".to_owned()],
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
        supported_sensor_kinds: vec![SensorStateKind::TactilePointCloud2],
        default_sample_rate_hz: Some(DEFAULT_SAMPLE_RATE_HZ),
        sensor_shape_hints: shape_hints,
        optional_info,
    }
}
