//! Helpers for re-querying device executables to refresh runtime-only
//! metadata (currently `value_limits`) on every controller startup.
//!
//! The persisted `config.toml` no longer carries `value_limits` — operators
//! never edit them and stale values silently broke the visualizer. Instead,
//! both `setup` (resume path) and `collect` (run path) call
//! [`refresh_value_limits_from_devices`] to re-run each device's `query
//! --json` invocation and copy the freshly reported limits into the
//! in-memory channel config before downstream consumers (visualizer
//! runtime config) see it.

use crate::discovery::run_driver_json;
use crate::runtime_paths::{default_device_executable_name, resolve_registered_program};
use rollio_types::config::{
    BinaryDeviceConfig, CartesianMotionLimits, DeviceType, DirectJointCompatibility,
    DirectJointCompatibilityPeer, MotionLimits, ProjectConfig, RobotCommandKind, RobotStateKind,
    StateValueLimitsEntry,
};
use serde_json::Value;
use std::collections::BTreeMap;
use std::error::Error;
use std::ffi::OsString;
use std::path::Path;
use std::time::Duration;

const DEVICE_QUERY_TIMEOUT: Duration = Duration::from_millis(2_000);

/// Per-channel runtime metadata pulled from a fresh `query --json`
/// invocation. Indexed by `(device_name, channel_type)` so callers can
/// match it back to entries in the project config.
#[derive(Debug, Clone, Default)]
pub(crate) struct ChannelRuntimeMeta {
    pub(crate) value_limits: Vec<StateValueLimitsEntry>,
    pub(crate) motion_limits: MotionLimits,
    /// `dof` as reported by the query, used to validate `motion_limits`
    /// (the persisted config `dof` may be `None` for virtual drivers).
    pub(crate) dof: Option<u32>,
    pub(crate) supported_states: Vec<RobotStateKind>,
    pub(crate) supported_commands: Vec<RobotCommandKind>,
    pub(crate) direct_joint_compatibility: DirectJointCompatibility,
}

pub(crate) type DeviceRuntimeMetaMap = BTreeMap<(String, String), ChannelRuntimeMeta>;

/// Re-runs `<executable> query --json <id>` for every device in `config`
/// that exposes a robot channel and overwrites each robot channel's
/// `value_limits` from the response. Camera-only devices are skipped
/// because cameras do not advertise value limits.
///
/// Returns a map of fresh per-channel runtime metadata so callers can
/// also surface supported-state lists to the wizard UI.
///
/// Returns an error the first time a device query fails. The visualizer
/// treats absent limits as a hard error (renders `???` placeholder bars),
/// so we surface the underlying driver/path error early instead of
/// limping forward with empty envelopes.
pub(crate) fn refresh_value_limits_from_devices(
    config: &mut ProjectConfig,
    workspace_root: &Path,
    process_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<DeviceRuntimeMetaMap, Box<dyn Error>> {
    let mut runtime_meta = DeviceRuntimeMetaMap::new();
    for device in config.devices.iter_mut() {
        if !device
            .channels
            .iter()
            .any(|channel| channel.kind == DeviceType::Robot && channel.enabled)
        {
            continue;
        }
        let meta_by_channel = refresh_device_value_limits(
            device,
            workspace_root,
            process_working_dir,
            current_exe_dir,
        )?;
        for (channel_type, meta) in meta_by_channel {
            runtime_meta.insert((device.name.clone(), channel_type), meta);
        }
    }
    Ok(runtime_meta)
}

fn refresh_device_value_limits(
    device: &mut BinaryDeviceConfig,
    workspace_root: &Path,
    process_working_dir: &Path,
    current_exe_dir: &Path,
) -> Result<BTreeMap<String, ChannelRuntimeMeta>, Box<dyn Error>> {
    let executable_name = device
        .executable
        .clone()
        .unwrap_or_else(|| default_device_executable_name(&device.driver));
    let program = resolve_registered_program(&executable_name, workspace_root, current_exe_dir);
    // Forward the device's inline config so virtual drivers (e.g. `cmd`) can
    // synthesize a query response matching the operator's intent, and so
    // physical drivers can use config values as a fallback for fields the
    // hardware does not report. Drivers that don't recognize the flag should
    // accept it silently.
    let device_inline = toml::to_string(device).unwrap_or_default();
    let response = run_driver_json(
        &program,
        &[
            OsString::from("query"),
            OsString::from("--json"),
            OsString::from("--config-inline"),
            OsString::from(&device_inline),
            OsString::from(&device.id),
        ],
        process_working_dir,
        DEVICE_QUERY_TIMEOUT,
    )
    .map_err(|error| -> Box<dyn Error> {
        format!(
            "rollio: failed to refresh value_limits for device \"{}\" (driver \"{}\", id \"{}\"): {}",
            device.name, device.driver, device.id, error
        )
        .into()
    })?;

    let query_device = response
        .get("devices")
        .and_then(Value::as_array)
        .and_then(|devices| {
            devices
                .iter()
                .find(|d| value_as_string(d.get("id")).as_deref() == Some(device.id.as_str()))
                .or_else(|| devices.first())
        })
        .ok_or_else(|| -> Box<dyn Error> {
            format!(
                "rollio: device \"{}\" query returned no devices for id \"{}\"",
                device.name, device.id
            )
            .into()
        })?;

    let meta_by_channel = parse_channel_runtime_meta(query_device);

    for channel in device.channels.iter_mut() {
        if channel.kind != DeviceType::Robot {
            continue;
        }
        if let Some(meta) = meta_by_channel.get(&channel.channel_type) {
            channel.value_limits = meta.value_limits.clone();
            channel.motion_limits = meta.motion_limits.clone();
            channel.supported_commands = meta.supported_commands.clone();
            channel.direct_joint_compatibility = meta.direct_joint_compatibility.clone();
            // Motion limits constrain commands sent to a follower. Read-only
            // channels (for example AIRBOT Replay in free-drive or identifying
            // mode) advertise no supported commands and never consume them.
            // Validate command-capable channels against the query-reported
            // dof (the persisted config dof can be None for virtual drivers).
            validate_motion_limits_for_channel(
                &device.name,
                &channel.channel_type,
                channel.enabled,
                &channel.supported_commands,
                &channel.motion_limits,
                meta.dof.or(channel.dof).unwrap_or(0),
            )
            .map_err(|error| -> Box<dyn Error> { format!("rollio: {error}").into() })?;
        }
    }

    Ok(meta_by_channel)
}

fn validate_motion_limits_for_channel(
    device_name: &str,
    channel_type: &str,
    enabled: bool,
    supported_commands: &[RobotCommandKind],
    motion_limits: &MotionLimits,
    dof: u32,
) -> Result<(), rollio_types::config::ConfigError> {
    if !enabled || supported_commands.is_empty() {
        return Ok(());
    }
    motion_limits.validate(
        &format!("device \"{device_name}\" channel \"{channel_type}\""),
        dof,
        supported_commands.contains(&RobotCommandKind::EndPose),
    )
}

fn parse_channel_runtime_meta(device: &Value) -> BTreeMap<String, ChannelRuntimeMeta> {
    device
        .get("channels")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|channel| {
            let channel_type = value_as_string(channel.get("channel_type"))?;
            let value_limits = parse_query_value_limits(channel.get("value_limits"));
            let motion_limits = parse_query_motion_limits(channel.get("motion_limits"));
            let dof = channel
                .get("dof")
                .and_then(Value::as_u64)
                .map(|value| value as u32);
            let mut supported_states =
                parse_query_supported_states(channel.get("supported_states"));
            if supported_states.is_empty() {
                supported_states = value_limits.iter().map(|entry| entry.state_kind).collect();
            }
            let supported_commands =
                parse_query_supported_commands(channel.get("supported_commands"));
            let direct_joint_compatibility =
                parse_query_direct_joint_compatibility(channel.get("direct_joint_compatibility"));
            Some((
                channel_type,
                ChannelRuntimeMeta {
                    value_limits,
                    motion_limits,
                    dof,
                    supported_states,
                    supported_commands,
                    direct_joint_compatibility,
                },
            ))
        })
        .collect()
}

/// Parse the `motion_limits` object from a per-channel query entry. Mirrors
/// the serde JSON of `rollio_types::config::MotionLimits`. Missing fields
/// fall back to empty / zero so validation (not parsing) surfaces an
/// incomplete contract.
pub(crate) fn parse_query_motion_limits(value: Option<&Value>) -> MotionLimits {
    let Some(map) = value.and_then(Value::as_object) else {
        return MotionLimits::default();
    };
    let array = |key: &str| value_as_f64_array(map.get(key));
    let cartesian = map.get("cartesian").and_then(Value::as_object).map(|c| {
        let scalar = |key: &str| c.get(key).and_then(Value::as_f64).unwrap_or(0.0);
        CartesianMotionLimits {
            max_linear_velocity: scalar("max_linear_velocity"),
            max_linear_acceleration: scalar("max_linear_acceleration"),
            max_linear_jerk: scalar("max_linear_jerk"),
            max_angular_velocity: scalar("max_angular_velocity"),
            max_angular_acceleration: scalar("max_angular_acceleration"),
            max_angular_jerk: scalar("max_angular_jerk"),
            max_linear_tracking_error: scalar("max_linear_tracking_error"),
            max_angular_tracking_error: scalar("max_angular_tracking_error"),
        }
    });
    MotionLimits {
        max_velocity: array("max_velocity"),
        max_acceleration: array("max_acceleration"),
        max_jerk: array("max_jerk"),
        max_tracking_error: array("max_tracking_error"),
        cartesian,
    }
}

/// Public so the setup discovery path can reuse the same parser when
/// building `DiscoveredChannelMeta` from the initial device query.
pub(crate) fn parse_query_value_limits(value: Option<&Value>) -> Vec<StateValueLimitsEntry> {
    let Some(entries) = value.and_then(Value::as_array) else {
        return Vec::new();
    };
    entries
        .iter()
        .filter_map(|entry| {
            let state_kind_str = value_as_string(entry.get("state_kind"))?;
            let state_kind: RobotStateKind =
                serde_json::from_value(serde_json::Value::String(state_kind_str)).ok()?;
            let min = value_as_f64_array(entry.get("min"));
            let max = value_as_f64_array(entry.get("max"));
            Some(StateValueLimitsEntry {
                state_kind,
                min,
                max,
            })
        })
        .collect()
}

/// Read the `supported_states` array from a per-channel query entry.
/// New drivers populate this explicitly; older ones implicitly enumerate
/// supported kinds via `value_limits` (handled by callers as a fallback).
pub(crate) fn parse_query_supported_states(value: Option<&Value>) -> Vec<RobotStateKind> {
    let Some(entries) = value.and_then(Value::as_array) else {
        return Vec::new();
    };
    entries
        .iter()
        .filter_map(|entry| {
            let kind_str = entry.as_str()?;
            serde_json::from_value(serde_json::Value::String(kind_str.to_owned())).ok()
        })
        .collect()
}

/// Read the `supported_commands` array from a per-channel query entry. The
/// controller persists this on `DeviceChannelConfigV2.supported_commands`
/// so downstream teleop/pairing logic stays driver-agnostic.
pub(crate) fn parse_query_supported_commands(value: Option<&Value>) -> Vec<RobotCommandKind> {
    let Some(entries) = value.and_then(Value::as_array) else {
        return Vec::new();
    };
    entries
        .iter()
        .filter_map(|entry| {
            let kind_str = entry.as_str()?;
            serde_json::from_value(serde_json::Value::String(kind_str.to_owned())).ok()
        })
        .collect()
}

/// Read the `direct_joint_compatibility` object from a per-channel query
/// entry. Each peer is `{ "driver": "...", "channel_type": "..." }`.
pub(crate) fn parse_query_direct_joint_compatibility(
    value: Option<&Value>,
) -> DirectJointCompatibility {
    let Some(map) = value.and_then(Value::as_object) else {
        return DirectJointCompatibility::default();
    };
    let parse_peers = |key: &str| -> Vec<DirectJointCompatibilityPeer> {
        let Some(entries) = map.get(key).and_then(Value::as_array) else {
            return Vec::new();
        };
        entries
            .iter()
            .filter_map(|entry| {
                let driver = value_as_string(entry.get("driver"))?;
                let channel_type = value_as_string(entry.get("channel_type"))?;
                Some(DirectJointCompatibilityPeer {
                    driver,
                    channel_type,
                })
            })
            .collect()
    };
    DirectJointCompatibility {
        can_lead: parse_peers("can_lead"),
        can_follow: parse_peers("can_follow"),
    }
}

fn value_as_string(value: Option<&Value>) -> Option<String> {
    value.and_then(Value::as_str).map(ToOwned::to_owned)
}

fn value_as_f64_array(value: Option<&Value>) -> Vec<f64> {
    value
        .and_then(Value::as_array)
        .map(|values| values.iter().filter_map(Value::as_f64).collect())
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::PermissionsExt;

    fn write_query_driver(dir: &tempfile::TempDir, response: &str) -> std::path::PathBuf {
        let path = dir.path().join("fake-xrobot-query");
        fs::write(&path, format!("#!/bin/sh\nprintf '%s\\n' '{response}'\n"))
            .expect("write query driver");
        let mut permissions = fs::metadata(&path).expect("driver metadata").permissions();
        permissions.set_mode(0o755);
        fs::set_permissions(&path, permissions).expect("make query driver executable");
        path
    }

    #[test]
    fn refresh_allows_state_only_xrobot_channel_without_motion_limits() {
        let dir = tempfile::tempdir().expect("tempdir");
        let driver = write_query_driver(
            &dir,
            r#"{"driver":"xrobot","devices":[{"id":"local","channels":[{"channel_type":"left_controller","dof":6,"supported_states":["pose","input"],"supported_commands":[],"value_limits":[],"motion_limits":{},"direct_joint_compatibility":{"can_lead":[],"can_follow":[]}},{"channel_type":"right_controller","dof":6,"supported_states":["pose","input"],"supported_commands":[],"value_limits":[],"motion_limits":{},"direct_joint_compatibility":{"can_lead":[],"can_follow":[]}}]}]}"#,
        );
        let mut config = ProjectConfig::draft_setup_template();
        let mut xrobot = include_str!("../../robots/xrobot/config.example.toml")
            .parse::<BinaryDeviceConfig>()
            .expect("parse XRobot device config");
        xrobot.executable = Some(driver.to_string_lossy().into_owned());
        config.devices.push(xrobot);

        refresh_value_limits_from_devices(&mut config, dir.path(), dir.path(), dir.path())
            .expect("state-only XRobot channel must not require motion limits");
    }

    #[test]
    fn refresh_rejects_command_follower_without_motion_limits() {
        let dir = tempfile::tempdir().expect("tempdir");
        let driver = write_query_driver(
            &dir,
            r#"{"driver":"fake","devices":[{"id":"local","channels":[{"channel_type":"left_controller","dof":6,"supported_states":["pose"],"supported_commands":["end_pose"],"value_limits":[],"motion_limits":{},"direct_joint_compatibility":{"can_lead":[],"can_follow":[]}},{"channel_type":"right_controller","dof":6,"supported_states":["pose"],"supported_commands":["end_pose"],"value_limits":[],"motion_limits":{},"direct_joint_compatibility":{"can_lead":[],"can_follow":[]}}]}]}"#,
        );
        let mut config = ProjectConfig::draft_setup_template();
        let mut device = include_str!("../../robots/xrobot/config.example.toml")
            .parse::<BinaryDeviceConfig>()
            .expect("parse device config");
        device.executable = Some(driver.to_string_lossy().into_owned());
        config.devices.push(device);

        let error =
            refresh_value_limits_from_devices(&mut config, dir.path(), dir.path(), dir.path())
                .expect_err("command follower without motion limits must be rejected");
        assert!(
            error
                .to_string()
                .contains("motion_limits.max_velocity length 0 must match dof 6"),
            "{error}"
        );
    }

    #[test]
    fn read_only_robot_channels_do_not_require_motion_limits() {
        for (channel_type, dof) in [("arm", 6), ("e2", 1)] {
            validate_motion_limits_for_channel(
                "airbot_replay",
                channel_type,
                true,
                &[],
                &MotionLimits::default(),
                dof,
            )
            .expect("read-only Replay channels do not consume motion limits");
        }
    }

    #[test]
    fn command_capable_robot_channels_require_dof_sized_motion_limits() {
        for limits in [
            MotionLimits::default(),
            MotionLimits::uniform(5, 1.0, 10.0, 100.0, 0.25),
        ] {
            let error = validate_motion_limits_for_channel(
                "airbot_play",
                "arm",
                true,
                &[RobotCommandKind::JointPosition],
                &limits,
                6,
            )
            .expect_err("missing or incorrectly sized limits must be rejected");
            assert!(error.to_string().contains("must match dof 6"));
        }
    }

    #[test]
    fn command_capable_robot_channels_accept_complete_motion_limits() {
        validate_motion_limits_for_channel(
            "airbot_play",
            "arm",
            true,
            &[RobotCommandKind::JointPosition],
            &MotionLimits::uniform(6, 1.0, 10.0, 100.0, 0.25),
            6,
        )
        .expect("complete command-channel limits are valid");
    }

    #[test]
    fn end_pose_commands_still_require_cartesian_motion_limits() {
        let joint_limits = MotionLimits::uniform(6, 1.0, 10.0, 100.0, 0.25);
        let error = validate_motion_limits_for_channel(
            "airbot_play",
            "arm",
            true,
            &[RobotCommandKind::EndPose],
            &joint_limits,
            6,
        )
        .expect_err("end-pose commands require Cartesian limits");
        assert!(
            error
                .to_string()
                .contains("motion_limits.cartesian is required")
        );

        let complete_limits = joint_limits.with_cartesian(CartesianMotionLimits {
            max_linear_velocity: 1.0,
            max_linear_acceleration: 10.0,
            max_linear_jerk: 100.0,
            max_angular_velocity: 2.0,
            max_angular_acceleration: 20.0,
            max_angular_jerk: 200.0,
            max_linear_tracking_error: 0.05,
            max_angular_tracking_error: 0.1,
        });
        validate_motion_limits_for_channel(
            "airbot_play",
            "arm",
            true,
            &[RobotCommandKind::EndPose],
            &complete_limits,
            6,
        )
        .expect("complete Cartesian limits are valid");
    }

    #[test]
    fn disabled_command_capable_channels_skip_motion_limit_validation() {
        validate_motion_limits_for_channel(
            "airbot_play",
            "arm",
            false,
            &[RobotCommandKind::JointPosition],
            &MotionLimits::default(),
            6,
        )
        .expect("disabled channels preserve the existing validation bypass");
    }
}
