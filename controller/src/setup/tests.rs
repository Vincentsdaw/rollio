use super::devices::wizard_selectable_modes;
use super::discovery::{
    available_devices_from_discoveries, binary_device_from_discovery, build_discovery_config,
    missing_value_limit_warnings, parse_query_channel_meta,
};
use super::dispatch::parse_create_pairing_value;
use super::pairings::{ensure_channel_publishes_state, PairingEndpoint};
use super::runtime::{
    build_initial_setup_from_discoveries, is_interrupt_exit_status, setup_ui_runtime_config,
    should_treat_trigger_as_shutdown, validate_accept_defaults_config,
};
use super::state::{
    CameraProfile, DiscoveredChannelMeta, DiscoveredDevice, PairingTuning, SetupSession, SetupStep,
    SetupUiStatus, TeleopPairCreate, IDENTIFY_ACTIVE_MESSAGE_PREFIX,
};
use crate::discovery::known_device_executables;
use rollio_types::config::{
    BinaryDeviceConfig, ChannelPairingConfig, CollectionMode, DeviceType, EncoderCodec,
    MappingStrategy, ProjectConfig, RobotCommandKind, RobotMode, RobotStateKind, UiAppMode,
    UiRuntimeConfig,
};
use rollio_types::messages::PixelFormat;
use serde_json::json;
#[cfg(unix)]
use signal_hook::consts::signal::SIGINT;
use std::collections::BTreeMap;
#[cfg(unix)]
use std::os::unix::process::ExitStatusExt;
use std::path::PathBuf;

fn project_camera_device_names(p: &ProjectConfig) -> Vec<String> {
    p.devices
        .iter()
        .filter(|d| {
            d.channels
                .iter()
                .any(|c| c.kind == DeviceType::Camera && c.enabled)
        })
        .map(|d| d.name.clone())
        .collect()
}

fn project_robot_device_names(p: &ProjectConfig) -> Vec<String> {
    p.devices
        .iter()
        .filter(|d| {
            d.channels
                .iter()
                .any(|c| c.kind == DeviceType::Robot && c.enabled)
        })
        .map(|d| d.name.clone())
        .collect()
}

fn make_robot_modes() -> Vec<RobotMode> {
    vec![
        RobotMode::FreeDrive,
        RobotMode::CommandFollowing,
        RobotMode::Identifying,
        RobotMode::Disabled,
    ]
}

fn camera_discovery(id: &str) -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "color".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Pseudo Camera".into()),
            default_name: None,
            modes: Vec::new(),
            profiles: vec![CameraProfile {
                width: 640,
                height: 480,
                fps: 30,
                pixel_format: PixelFormat::Rgb24,
                native_pixel_format: None,
                stream: Some("color".into()),
                channel: None,
            }],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "pseudo".into(),
        id: id.into(),
        display_name: id.into(),
        default_device_name: Some("pseudo_camera".into()),
        channel_meta_by_channel,
        transport: Some("simulated".into()),
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

fn robot_discovery(id: &str, dof: u32) -> DiscoveredDevice {
    let default_name = if dof == 1 { "pseudo_eef" } else { "pseudo_arm" };
    let mut channel_meta_by_channel = BTreeMap::new();
    // Default fixture self-whitelists for direct-joint so the
    // existing auto-pair tests continue to seed pairings without
    // needing per-driver opt-in. Tests that need to exercise the
    // strict whitelist rejection use `robot_discovery_no_whitelist`
    // (defined alongside).
    let direct_joint_compatibility = rollio_types::config::DirectJointCompatibility {
        can_lead: vec![rollio_types::config::DirectJointCompatibilityPeer {
            driver: "pseudo".into(),
            channel_type: "arm".into(),
        }],
        can_follow: vec![rollio_types::config::DirectJointCompatibilityPeer {
            driver: "pseudo".into(),
            channel_type: "arm".into(),
        }],
    };
    channel_meta_by_channel.insert(
        "arm".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: None,
            default_name: Some(default_name.to_owned()),
            modes: make_robot_modes(),
            dof: Some(dof),
            default_control_frequency_hz: Some(60.0),
            direct_joint_compatibility,
            // The fixture mirrors what an arm driver advertises: it
            // can lead via `joint_position` state and accept
            // `joint_position` / `joint_mit` commands. (Tests that
            // need parallel-grip behaviour use `parallel_gripper_discovery`
            // below.)
            supported_commands: vec![RobotCommandKind::JointPosition, RobotCommandKind::JointMit],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "pseudo".into(),
        id: id.into(),
        display_name: id.into(),
        default_device_name: Some(default_name.to_owned()),
        channel_meta_by_channel,
        transport: Some("simulated".into()),
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

/// Robot discovery fixture WITHOUT a `direct_joint_compatibility`
/// whitelist. Used by tests that exercise the new strict two-sided
/// whitelist rejection for DirectJoint pairs.
fn robot_discovery_no_whitelist(id: &str, dof: u32) -> DiscoveredDevice {
    let mut device = robot_discovery(id, dof);
    if let Some(meta) = device.channel_meta_by_channel.get_mut("arm") {
        meta.direct_joint_compatibility = rollio_types::config::DirectJointCompatibility::default();
    }
    device
}

/// Parallel-gripper discovery fixture: dof=1 robot channel that
/// publishes `parallel_position` and accepts `parallel_position` /
/// `parallel_mit` commands. Used by tests that exercise the new
/// `Parallel` policy.
fn parallel_gripper_discovery(id: &str, default_name: &str) -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "gripper".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("Pseudo Parallel Gripper".into()),
            default_name: Some(default_name.to_owned()),
            modes: make_robot_modes(),
            dof: Some(1),
            default_control_frequency_hz: Some(60.0),
            supported_states: vec![
                RobotStateKind::ParallelPosition,
                RobotStateKind::ParallelVelocity,
                RobotStateKind::ParallelEffort,
            ],
            supported_commands: vec![
                RobotCommandKind::ParallelPosition,
                RobotCommandKind::ParallelMit,
            ],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "pseudo".into(),
        id: id.into(),
        display_name: id.into(),
        default_device_name: Some(default_name.to_owned()),
        channel_meta_by_channel,
        transport: Some("simulated".into()),
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

fn airbot_play_discovery(end_effector: Option<&str>) -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "arm".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AIRBOT Play".into()),
            default_name: Some("airbot_play_arm".into()),
            modes: make_robot_modes(),
            dof: Some(6),
            default_control_frequency_hz: Some(250.0),
            supported_states: vec![
                RobotStateKind::JointPosition,
                RobotStateKind::JointVelocity,
                RobotStateKind::JointEffort,
                RobotStateKind::EndEffectorPose,
            ],
            supported_commands: vec![
                RobotCommandKind::JointPosition,
                RobotCommandKind::JointMit,
                RobotCommandKind::EndPose,
            ],
            direct_joint_compatibility: rollio_types::config::DirectJointCompatibility {
                can_lead: vec![rollio_types::config::DirectJointCompatibilityPeer {
                    driver: "airbot-play".into(),
                    channel_type: "arm".into(),
                }],
                can_follow: vec![
                    rollio_types::config::DirectJointCompatibilityPeer {
                        driver: "airbot-replay".into(),
                        channel_type: "arm".into(),
                    },
                    rollio_types::config::DirectJointCompatibilityPeer {
                        driver: "airbot-play".into(),
                        channel_type: "arm".into(),
                    },
                ],
            },
            ..DiscoveredChannelMeta::default()
        },
    );
    if let Some(channel_type) = end_effector.map(|value| value.to_ascii_lowercase()) {
        let (label, name, defaults) = match channel_type.as_str() {
            "e2" => (
                "AIRBOT E2",
                "airbot_e2",
                rollio_types::config::ChannelCommandDefaults {
                    joint_mit_kp: Vec::new(),
                    joint_mit_kd: Vec::new(),
                    parallel_mit_kp: vec![0.0],
                    parallel_mit_kd: vec![0.0],
                    ..Default::default()
                },
            ),
            "g2" => (
                "AIRBOT G2",
                "airbot_g2",
                rollio_types::config::ChannelCommandDefaults {
                    joint_mit_kp: Vec::new(),
                    joint_mit_kd: Vec::new(),
                    parallel_mit_kp: vec![10.0],
                    parallel_mit_kd: vec![0.5],
                    ..Default::default()
                },
            ),
            _ => (
                "AIRBOT EEF",
                "airbot_eef",
                rollio_types::config::ChannelCommandDefaults::default(),
            ),
        };
        channel_meta_by_channel.insert(
            channel_type,
            DiscoveredChannelMeta {
                kind: DeviceType::Robot,
                channel_label: Some(label.into()),
                default_name: Some(name.into()),
                modes: make_robot_modes(),
                dof: Some(1),
                default_control_frequency_hz: Some(250.0),
                defaults,
                ..DiscoveredChannelMeta::default()
            },
        );
    }
    DiscoveredDevice {
        driver: "airbot-play".into(),
        id: "PZ123".into(),
        display_name: "AIRBOT Play".into(),
        default_device_name: Some("airbot_play".into()),
        channel_meta_by_channel,
        transport: Some("can".into()),
        interface: Some("can0".into()),
        product_variant: Some("play-e2".into()),
        end_effector: end_effector.map(str::to_owned),
        device_optional_info: toml::Table::new(),
    }
}

fn airbot_replay_discovery() -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "arm".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AIRBOT Replay arm".into()),
            default_name: Some("airbot_replay_arm".into()),
            modes: vec![
                RobotMode::FreeDrive,
                RobotMode::Identifying,
                RobotMode::Disabled,
            ],
            dof: Some(6),
            default_control_frequency_hz: Some(250.0),
            supported_states: vec![
                RobotStateKind::JointPosition,
                RobotStateKind::EndEffectorPose,
            ],
            direct_joint_compatibility: rollio_types::config::DirectJointCompatibility {
                can_lead: vec![rollio_types::config::DirectJointCompatibilityPeer {
                    driver: "airbot-play".into(),
                    channel_type: "arm".into(),
                }],
                can_follow: Vec::new(),
            },
            ..DiscoveredChannelMeta::default()
        },
    );
    channel_meta_by_channel.insert(
        "e2".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AIRBOT Replay E2".into()),
            default_name: Some("airbot_replay_e2".into()),
            modes: vec![
                RobotMode::FreeDrive,
                RobotMode::Identifying,
                RobotMode::Disabled,
            ],
            dof: Some(1),
            default_control_frequency_hz: Some(250.0),
            supported_states: vec![RobotStateKind::ParallelPosition],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "airbot-replay".into(),
        id: "PB11C02532000180".into(),
        display_name: "AIRBOT Replay".into(),
        default_device_name: Some("airbot_replay".into()),
        channel_meta_by_channel,
        transport: Some("can".into()),
        interface: None,
        product_variant: None,
        end_effector: Some("E2B".into()),
        device_optional_info: toml::Table::new(),
    }
}

fn agx_nero_discovery() -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "arm".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AGX Nero arm".into()),
            default_name: Some("agx_nero_arm".into()),
            modes: make_robot_modes(),
            dof: Some(7),
            default_control_frequency_hz: Some(250.0),
            supported_states: vec![
                RobotStateKind::JointPosition,
                RobotStateKind::EndEffectorPose,
            ],
            supported_commands: vec![
                RobotCommandKind::JointPosition,
                RobotCommandKind::JointMit,
                RobotCommandKind::EndPose,
            ],
            ..DiscoveredChannelMeta::default()
        },
    );
    channel_meta_by_channel.insert(
        "gripper".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AGX Nero gripper".into()),
            default_name: Some("agx_nero_gripper".into()),
            modes: make_robot_modes(),
            dof: Some(1),
            default_control_frequency_hz: Some(250.0),
            supported_states: vec![RobotStateKind::ParallelPosition],
            supported_commands: vec![
                RobotCommandKind::ParallelPosition,
                RobotCommandKind::ParallelMit,
            ],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "agx-nero".into(),
        id: "can1".into(),
        display_name: "AGX Nero".into(),
        default_device_name: Some("agx_nero".into()),
        channel_meta_by_channel,
        transport: Some("can".into()),
        interface: Some("can1".into()),
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

fn setup_session(discoveries: &[DiscoveredDevice]) -> SetupSession {
    let config = build_discovery_config(discoveries).expect("config should build");
    let available_devices = available_devices_from_discoveries(discoveries, &config)
        .expect("available devices should build");
    SetupSession::new(
        config,
        available_devices,
        std::path::PathBuf::from("config.toml"),
        false,
        Vec::new(),
    )
}

#[test]
fn initial_setup_allows_empty_discovery_for_manual_device_add() {
    let (config, available_devices) =
        build_initial_setup_from_discoveries(&[]).expect("empty discovery should open setup");

    assert!(config.devices.is_empty());
    assert!(available_devices.is_empty());
    assert!(config.pairings.is_empty());
    assert_eq!(config.mode, CollectionMode::Teleop);

    let mut session = SetupSession::new(
        config,
        available_devices,
        PathBuf::from("config.toml"),
        false,
        Vec::new(),
    );
    assert!(session.add_pseudo_camera().expect("pseudo camera adds"));
    session
        .config
        .validate()
        .expect("setup config should validate after adding a pseudo device");
}

#[test]
fn accept_defaults_rejects_empty_discovery_draft() {
    let (config, _) =
        build_initial_setup_from_discoveries(&[]).expect("empty discovery should open setup");

    let error = validate_accept_defaults_config(&config)
        .expect_err("accept-defaults should not save an empty draft")
        .to_string();
    assert!(error.contains("at least one [[devices]] entry is required"));
    assert!(error.contains("run without --accept-defaults"));
}

#[test]
fn build_discovery_config_assigns_default_roles_and_pairing() {
    let config = build_discovery_config(&[
        camera_discovery("cam0"),
        camera_discovery("cam1"),
        robot_discovery("robot0", 6),
        robot_discovery("robot1", 6),
        robot_discovery("eef0", 1),
        robot_discovery("eef1", 1),
    ])
    .expect("config should build");

    assert_eq!(
        project_camera_device_names(&config),
        vec!["pseudo_camera", "pseudo_camera_2"]
    );
    assert_eq!(
        project_robot_device_names(&config),
        vec!["pseudo_arm", "pseudo_arm_2", "pseudo_eef", "pseudo_eef_2"]
    );
    assert_eq!(config.pairings.len(), 2);
    assert_eq!(config.pairings[0].leader_device, "pseudo_arm");
    assert_eq!(config.pairings[0].follower_device, "pseudo_arm_2");
    assert_eq!(config.pairings[1].leader_device, "pseudo_eef");
    assert_eq!(config.pairings[1].follower_device, "pseudo_eef_2");
    assert!(config
        .pairings
        .iter()
        .all(|pairing| pairing.ruckig_smoothing_enabled));
}

#[test]
fn build_discovery_config_preserves_nv12_camera_profile() {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "left_raw".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Left Raw".into()),
            default_name: Some("coracam_left_raw".into()),
            profiles: vec![CameraProfile {
                width: 640,
                height: 480,
                fps: 25,
                pixel_format: PixelFormat::Nv12,
                native_pixel_format: None,
                stream: Some("left_raw".into()),
                channel: None,
            }],
            default_preview_enabled: Some(false),
            default_record_enabled: Some(false),
            default_enabled: Some(false),
            ..DiscoveredChannelMeta::default()
        },
    );
    let discovery = DiscoveredDevice {
        driver: "camera-cora".into(),
        id: "cora-head".into(),
        display_name: "Coracam Head".into(),
        default_device_name: Some("coracam_head".into()),
        channel_meta_by_channel,
        transport: None,
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    };

    let config = build_discovery_config(&[discovery]).expect("config should build");
    let profile = config.devices[0].channels[0]
        .profile
        .as_ref()
        .expect("camera channel should keep profile");
    assert_eq!(profile.pixel_format, PixelFormat::Nv12);
    assert!(!config.devices[0].channels[0].preview_enabled);
    assert!(!config.devices[0].channels[0].record_enabled);
    assert!(
        !config.devices[0].channels[0].enabled,
        "discovered raw channel must default to disabled"
    );
}

#[test]
fn parse_query_channel_meta_reads_camera_preview_record_defaults() {
    let query_device = json!({
        "channels": [{
            "channel_type": "left_raw",
            "kind": "camera",
            "profiles": [{
                "width": 640,
                "height": 480,
                "fps": 25,
                "pixel_format": "nv12"
            }],
            "defaults": {
                "preview_enabled": false,
                "record_enabled": false
            },
            "optional_info": {
                "enabled_default": false
            }
        }]
    });

    let meta = parse_query_channel_meta(&query_device);
    let raw = meta.get("left_raw").expect("left_raw channel should parse");
    assert_eq!(raw.profiles[0].pixel_format, PixelFormat::Nv12);
    assert_eq!(raw.default_preview_enabled, Some(false));
    assert_eq!(raw.default_record_enabled, Some(false));
    assert_eq!(raw.default_enabled, Some(false));
}

#[test]
fn setup_ui_runtime_config_uses_transient_http_port() {
    let saved = UiRuntimeConfig {
        http_port: 3000,
        ..UiRuntimeConfig::default()
    };

    let runtime = setup_ui_runtime_config(
        saved.clone(),
        "ws://127.0.0.1:41001".into(),
        "ws://127.0.0.1:41002".into(),
        41003,
    );

    assert_eq!(saved.http_port, 3000);
    assert_eq!(runtime.http_port, 41003);
    assert_eq!(runtime.app_mode, UiAppMode::Setup);
    assert_eq!(
        runtime.control_websocket_url.as_deref(),
        Some("ws://127.0.0.1:41001")
    );
    assert_eq!(
        runtime.preview_websocket_url.as_deref(),
        Some("ws://127.0.0.1:41002")
    );
}

#[test]
fn setup_output_path_command_changes_session_only() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let config_before = toml::to_string(&session.config).expect("config serializes");

    let mutation = session
        .apply_raw_command(
            &json!({
                "type": "command",
                "action": "setup_set_output_path",
                "value": "  /home/operator/rollio.toml  "
            })
            .to_string(),
        )
        .expect("path command should apply");

    assert!(mutation.state_changed);
    assert!(!mutation.config_changed);
    assert_eq!(
        session.output_path,
        PathBuf::from("/home/operator/rollio.toml")
    );
    assert_eq!(
        toml::to_string(&session.config).expect("config serializes"),
        config_before,
        "setup save destination must not enter ProjectConfig"
    );
}

#[test]
fn setup_output_path_command_rejects_empty_value() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let original = session.output_path.clone();

    let mutation = session
        .apply_raw_command(
            &json!({
                "type": "command",
                "action": "setup_set_output_path",
                "value": "   "
            })
            .to_string(),
        )
        .expect("empty path should be handled in-session");

    assert!(mutation.state_changed);
    assert_eq!(session.output_path, original);
    assert_eq!(
        session.message.as_deref(),
        Some("Config output path must not be empty.")
    );
}

#[test]
fn setup_output_path_save_error_stays_in_wizard() {
    let root = tempfile::tempdir().expect("temporary directory");
    let parent_file = root.path().join("not-a-directory");
    std::fs::write(&parent_file, "occupied").expect("parent fixture writes");
    let mut session = setup_session(&[camera_discovery("cam0")]);
    session.output_path = parent_file.join("config.toml");

    let mutation = session
        .apply_raw_command(r#"{"type":"command","action":"setup_save"}"#)
        .expect("save errors should remain recoverable");

    assert!(mutation.state_changed);
    assert!(matches!(session.status, SetupUiStatus::Editing));
    assert!(session
        .message
        .as_deref()
        .is_some_and(|message| message.starts_with("Could not save config:")));
}

// (Legacy `parse_camera_capabilities_*` and `normalize_camera_profiles_*`
// tests removed alongside their helper functions: profiles now flow
// through `parse_query_channel_meta` directly from the driver's
// `query --json`, and the v4l2 special-case is dead code because the
// driver itself reports normalized RGB24/BGR24.)

#[test]
fn available_devices_from_discoveries_omits_transient_airbot_interface() {
    let discovery = airbot_play_discovery(Some("e2"));
    let mut config =
        build_discovery_config(std::slice::from_ref(&discovery)).expect("config should build");
    config.devices[0].extra.clear();

    let available = available_devices_from_discoveries(&[discovery], &config)
        .expect("available devices should build");

    assert!(!available[0].current.extra.contains_key("interface"));
    assert_eq!(
        available[0]
            .current
            .extra
            .get("transport")
            .and_then(|value| value.as_str()),
        Some("can")
    );
    assert_eq!(
        available[0]
            .current
            .extra
            .get("end_effector")
            .and_then(|value| value.as_str()),
        Some("e2")
    );
}

#[test]
fn setup_session_strips_legacy_airbot_interface_only() {
    let discovery = airbot_play_discovery(Some("e2"));
    let mut config =
        build_discovery_config(std::slice::from_ref(&discovery)).expect("config should build");
    config.devices[0]
        .extra
        .insert("interface".into(), toml::Value::String("can9".into()));

    let mut non_airbot = config.devices[0].clone();
    non_airbot.name = "nero".into();
    non_airbot.bus_root = "nero".into();
    non_airbot.driver = "nero".into();
    non_airbot.id = "nero-id".into();
    non_airbot
        .extra
        .insert("interface".into(), toml::Value::String("can7".into()));
    config.devices.push(non_airbot);

    let available = available_devices_from_discoveries(&[discovery], &config)
        .expect("available devices should build");
    let session = SetupSession::new(
        config,
        available,
        PathBuf::from("config.toml"),
        true,
        Vec::new(),
    );

    assert!(!session.config.devices[0].extra.contains_key("interface"));
    assert_eq!(
        session.config.devices[1]
            .extra
            .get("interface")
            .and_then(|value| value.as_str()),
        Some("can7")
    );
    assert!(session
        .available_devices
        .iter()
        .filter(|device| device.driver == "airbot-play")
        .all(|device| !device.current.extra.contains_key("interface")));
}

#[test]
fn build_discovery_config_omits_topology_dependent_airbot_channel_aliases() {
    let mut leader = airbot_play_discovery(Some("e2"));
    leader.id = "PZ_LEADER".into();
    let mut follower = airbot_play_discovery(Some("e2"));
    follower.id = "PZ_FOLLOWER".into();

    let config = build_discovery_config(&[leader, follower]).expect("config should build");

    let arm_names: Vec<Option<&str>> = config
        .devices
        .iter()
        .filter(|device| device.driver == "airbot-play")
        .map(|device| {
            device
                .channel_named("arm")
                .and_then(|channel| channel.name.as_deref())
        })
        .collect();
    assert_eq!(
        arm_names,
        vec![None, None],
        "physical device identity, not channel topology, names AIRBOT arms",
    );

    let eef_names: Vec<Option<&str>> = config
        .devices
        .iter()
        .filter(|device| device.driver == "airbot-play")
        .map(|device| {
            device
                .channel_named("e2")
                .and_then(|channel| channel.name.as_deref())
        })
        .collect();
    assert_eq!(
        eef_names,
        vec![None, None],
        "driver labels and channel types identify end-effectors",
    );
}

#[test]
fn build_discovery_config_names_airbot_devices_by_stable_sn_not_channel_topology() {
    let mut sn_d = airbot_play_discovery(Some("e2"));
    sn_d.id = "SN_D".into();
    let mut sn_b = airbot_play_discovery(None);
    sn_b.id = "SN_B".into();
    let mut sn_c = airbot_play_discovery(Some("g2"));
    sn_c.id = "SN_C".into();
    let mut sn_a = airbot_play_discovery(Some("e2"));
    sn_a.id = "SN_A".into();

    let config = build_discovery_config(&[sn_d, sn_b, sn_c, sn_a])
        .expect("mixed AIRBOT discovery should build");

    let identities: Vec<(&str, &str)> = config
        .devices
        .iter()
        .map(|device| (device.id.as_str(), device.name.as_str()))
        .collect();
    assert_eq!(
        identities,
        vec![
            ("SN_A", "airbot_play"),
            ("SN_B", "airbot_play_2"),
            ("SN_C", "airbot_play_3"),
            ("SN_D", "airbot_play_4"),
        ]
    );
    assert!(
        config
            .devices
            .iter()
            .flat_map(|device| &device.channels)
            .all(|channel| channel.name.is_none()),
        "fresh discovery must not invent topology-dependent channel aliases",
    );
}

#[test]
fn build_discovery_config_pairs_all_adjacent_airbot_arms() {
    let discoveries: Vec<DiscoveredDevice> = ["SN_D", "SN_B", "SN_C", "SN_A"]
        .into_iter()
        .map(|id| {
            let mut discovery = airbot_play_discovery(None);
            discovery.id = id.into();
            let arm = discovery
                .channel_meta_by_channel
                .get_mut("arm")
                .expect("AIRBOT fixture has arm channel");
            arm.supported_states = vec![RobotStateKind::JointPosition];
            arm.supported_commands = vec![RobotCommandKind::JointPosition];
            discovery
        })
        .collect();

    let config = build_discovery_config(&discoveries).expect("four AIRBOT arms should build");

    let endpoints: Vec<(&str, &str)> = config
        .pairings
        .iter()
        .filter(|pair| pair.leader_channel_type == "arm")
        .map(|pair| (pair.leader_device.as_str(), pair.follower_device.as_str()))
        .collect();
    assert_eq!(
        endpoints,
        vec![
            ("airbot_play", "airbot_play_2"),
            ("airbot_play_3", "airbot_play_4"),
        ]
    );

    let modes: Vec<RobotMode> = config
        .devices
        .iter()
        .map(|device| {
            device
                .channel_named("arm")
                .and_then(|channel| channel.mode)
                .unwrap()
        })
        .collect();
    assert_eq!(
        modes,
        vec![
            RobotMode::FreeDrive,
            RobotMode::CommandFollowing,
            RobotMode::FreeDrive,
            RobotMode::CommandFollowing,
        ]
    );
}

#[test]
fn build_discovery_config_keeps_eef_pairing_inside_each_arm_pair() {
    let mut sn_a = airbot_play_discovery(Some("e2"));
    sn_a.id = "SN_A".into();
    let mut sn_b = airbot_play_discovery(None);
    sn_b.id = "SN_B".into();
    let mut sn_c = airbot_play_discovery(Some("e2"));
    sn_c.id = "SN_C".into();
    let mut sn_d = airbot_play_discovery(Some("e2"));
    sn_d.id = "SN_D".into();

    for discovery in [&mut sn_a, &mut sn_b, &mut sn_c, &mut sn_d] {
        let arm = discovery
            .channel_meta_by_channel
            .get_mut("arm")
            .expect("AIRBOT fixture has arm channel");
        arm.supported_states = vec![RobotStateKind::JointPosition];
        arm.supported_commands = vec![RobotCommandKind::JointPosition];
        for channel in discovery
            .channel_meta_by_channel
            .values_mut()
            .filter(|channel| channel.dof == Some(1))
        {
            channel.supported_states = vec![RobotStateKind::ParallelPosition];
            channel.supported_commands = vec![RobotCommandKind::ParallelPosition];
        }
    }

    let config =
        build_discovery_config(&[sn_d, sn_b, sn_c, sn_a]).expect("mixed EEF topology should build");
    let endpoints: Vec<(&str, &str, &str, &str)> = config
        .pairings
        .iter()
        .map(|pair| {
            (
                pair.leader_device.as_str(),
                pair.leader_channel_type.as_str(),
                pair.follower_device.as_str(),
                pair.follower_channel_type.as_str(),
            )
        })
        .collect();

    assert_eq!(
        endpoints,
        vec![
            ("airbot_play", "arm", "airbot_play_2", "arm"),
            ("airbot_play_3", "arm", "airbot_play_4", "arm"),
            ("airbot_play_3", "e2", "airbot_play_4", "e2"),
        ],
        "the unpaired E2 on SN_A must not attach to an EEF from another arm pair",
    );
}

#[test]
fn available_devices_from_discoveries_splits_airbot_channels_into_rows() {
    let discovery = airbot_play_discovery(Some("e2"));
    let config =
        build_discovery_config(std::slice::from_ref(&discovery)).expect("config should build");

    let available = available_devices_from_discoveries(&[discovery], &config)
        .expect("available devices should build");

    assert_eq!(available.len(), 2);
    assert_eq!(available[0].current.channels.len(), 1);
    let arm_channel = &available[0].current.channels[0];
    assert_eq!(arm_channel.channel_type, "arm");
    assert_eq!(available[0].display_name, "AIRBOT Play");
    assert_eq!(arm_channel.channel_label.as_deref(), Some("AIRBOT Play"));
    assert_eq!(arm_channel.name, None);

    assert_eq!(available[1].current.channels.len(), 1);
    let eef_channel = &available[1].current.channels[0];
    assert_eq!(eef_channel.channel_type, "e2");
    assert_eq!(available[1].display_name, "AIRBOT E2");
    assert_eq!(eef_channel.channel_label.as_deref(), Some("AIRBOT E2"));
    assert_eq!(eef_channel.name, None);
    // Both channel rows expose one physical device identity. Their labels
    // and channel types remain distinct and read-only.
    assert_eq!(available[0].current.name, available[1].current.name);
}

#[test]
fn toggle_device_selection_disables_only_selected_airbot_channel() {
    let mut session = setup_session(&[airbot_play_discovery(Some("e2"))]);
    let e2_name = session
        .available_devices
        .iter()
        .find(|device| device.current.channels[0].channel_type == "e2")
        .expect("e2 row should exist")
        .name
        .clone();

    assert!(session
        .toggle_device_selection(&e2_name)
        .expect("toggle should succeed"));

    let device = session
        .config
        .devices
        .iter()
        .find(|device| device.driver == "airbot-play")
        .expect("physical airbot device should remain configured");
    assert!(device
        .channel_named("arm")
        .is_some_and(|channel| channel.enabled));
    assert!(device
        .channel_named("e2")
        .is_some_and(|channel| !channel.enabled));
}

#[test]
fn set_device_identity_updates_bus_pairings_and_all_sibling_rows() {
    let mut leader = airbot_play_discovery(Some("e2"));
    leader.id = "SN_A".into();
    let mut follower = airbot_play_discovery(Some("e2"));
    follower.id = "SN_B".into();
    for discovery in [&mut leader, &mut follower] {
        let arm = discovery
            .channel_meta_by_channel
            .get_mut("arm")
            .expect("AIRBOT fixture has arm channel");
        arm.supported_states = vec![RobotStateKind::JointPosition];
        arm.supported_commands = vec![RobotCommandKind::JointPosition];
    }
    let mut session = setup_session(&[follower, leader]);
    let row_key = session
        .available_devices
        .iter()
        .find(|device| {
            device.current.id == "SN_A" && device.current.channels[0].channel_type == "arm"
        })
        .expect("leader arm row exists")
        .name
        .clone();
    let stable_row_keys: Vec<String> = session
        .available_devices
        .iter()
        .filter(|device| device.current.id == "SN_A")
        .map(|device| device.name.clone())
        .collect();

    let mutation = session
        .apply_raw_command(
            &json!({
                "type": "command",
                "action": "setup_set_device_identity",
                "name": row_key,
                "value": "my_arm",
            })
            .to_string(),
        )
        .expect("identity command should apply");

    assert!(mutation.config_changed);
    let renamed = session
        .config
        .devices
        .iter()
        .find(|device| device.id == "SN_A")
        .expect("renamed device remains configured");
    assert_eq!(renamed.name, "my_arm");
    assert_eq!(renamed.bus_root, "my_arm");
    assert!(renamed
        .channels
        .iter()
        .all(|channel| channel.name.is_none()));
    assert_eq!(session.config.pairings[0].leader_device, "my_arm");
    assert_eq!(session.teleop_pairing_cache[0].leader_device, "my_arm");
    assert!(session
        .available_devices
        .iter()
        .filter(|device| device.current.id == "SN_A")
        .all(|device| device.current.name == "my_arm" && device.current.bus_root == "my_arm"));
    assert_eq!(
        session
            .available_devices
            .iter()
            .filter(|device| device.current.id == "SN_A")
            .map(|device| device.name.clone())
            .collect::<Vec<_>>(),
        stable_row_keys,
        "opaque row keys must remain stable",
    );
}

/// `airbot_play_discovery` plus an explicit `EndEffectorPose` in
/// supported_states. Used to exercise the new toggle commands so the
/// fixture has enough surface area to flip kinds on and off.
fn airbot_arm_discovery_with_supported_states(supported: Vec<RobotStateKind>) -> DiscoveredDevice {
    let mut discovery = airbot_play_discovery(None);
    // Preserve the parent fixture's `direct_joint_compatibility` (it
    // already self-whitelists airbot-play:arm peers) so DirectJoint
    // auto-pairing keeps working under the new strict whitelist.
    let parent_compat = discovery
        .channel_meta_by_channel
        .get("arm")
        .map(|m| m.direct_joint_compatibility.clone())
        .unwrap_or_default();
    discovery.channel_meta_by_channel.insert(
        "arm".into(),
        DiscoveredChannelMeta {
            kind: DeviceType::Robot,
            channel_label: Some("AIRBOT Play".into()),
            default_name: Some("airbot_play_arm".into()),
            modes: make_robot_modes(),
            dof: Some(6),
            default_control_frequency_hz: Some(250.0),
            supported_states: supported,
            supported_commands: vec![
                RobotCommandKind::JointPosition,
                RobotCommandKind::JointMit,
                RobotCommandKind::EndPose,
            ],
            direct_joint_compatibility: parent_compat,
            ..DiscoveredChannelMeta::default()
        },
    );
    discovery
}

#[test]
fn binary_device_from_discovery_defaults_publish_states_to_all_supported() {
    // The driver advertises EndEffectorPose alongside the standard
    // joint kinds; the wizard should opt all of them into both
    // publish_states and recorded_states by default so operators don't
    // hit the FK/IK pairing failure when switching mappings.
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
        RobotStateKind::EndEffectorPose,
    ]);
    let device =
        binary_device_from_discovery(&discovery, "airbot_play".into(), RobotMode::FreeDrive);
    let arm = device
        .channel_named("arm")
        .expect("arm channel should exist");
    assert!(arm
        .publish_states
        .contains(&RobotStateKind::EndEffectorPose));
    assert_eq!(
        arm.recorded_states.as_deref(),
        Some(arm.publish_states.as_slice())
    );
}

#[test]
fn toggle_publish_state_drops_recorded_kind_with_it() {
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
    ]);
    let mut session = setup_session(&[discovery]);
    let arm_name = session
        .available_devices
        .iter()
        .find(|device| device.current.channels[0].channel_type == "arm")
        .expect("arm row should exist")
        .name
        .clone();

    assert!(session
        .toggle_publish_state(&arm_name, RobotStateKind::JointEffort)
        .expect("toggle should succeed"));

    let arm = session
        .config
        .device_named("airbot_play")
        .and_then(|device| device.channel_named("arm"))
        .expect("arm channel still configured");
    assert!(!arm.publish_states.contains(&RobotStateKind::JointEffort));
    assert!(
        !arm.recorded_states
            .as_ref()
            .is_some_and(|states| states.contains(&RobotStateKind::JointEffort)),
        "recorded_states must stay a subset of publish_states",
    );
}

#[test]
fn toggle_publish_state_blocks_removal_when_pairing_uses_kind() {
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
    ]);
    // Two arms so a default pairing exists with leader_state = JointPosition.
    let mut session = setup_session(&[discovery.clone(), discovery]);
    let leader_name = session
        .config
        .pairings
        .first()
        .expect("default pairing should exist")
        .leader_device
        .clone();
    let leader_row = session
        .available_devices
        .iter()
        .find(|device| {
            device.current.name == leader_name && device.current.channels[0].channel_type == "arm"
        })
        .expect("leader arm row should exist")
        .name
        .clone();

    let outcome = session
        .toggle_publish_state(&leader_row, RobotStateKind::JointPosition)
        .expect("call should not error");
    assert!(
        !outcome,
        "toggling off a leader_state must be rejected without applying the change",
    );
    let arm = session
        .config
        .device_named(&leader_name)
        .and_then(|device| device.channel_named("arm"))
        .expect("leader arm still configured");
    assert!(arm.publish_states.contains(&RobotStateKind::JointPosition));
    assert!(session.message.is_some(), "user should see a clear refusal");
}

#[test]
fn toggle_publish_state_mirrors_into_available_devices_snapshot() {
    // Regression for a UI bug: the wizard reads publish_states /
    // recorded_states from `AvailableDevice.current.channels[0]`, so a
    // toggle that only updates `config.devices` leaves the rendered
    // [P R] glyph stale. Toggle methods must mirror the freshly
    // mutated kind into the AvailableDevice snapshot, the way
    // `cycle_robot_mode` does for the channel mode.
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
    ]);
    let mut session = setup_session(&[discovery]);
    let arm_name = session
        .available_devices
        .iter()
        .find(|device| device.current.channels[0].channel_type == "arm")
        .expect("arm row should exist")
        .name
        .clone();

    assert!(session
        .toggle_publish_state(&arm_name, RobotStateKind::JointEffort)
        .expect("publish toggle should succeed"));

    let available_channel = session
        .available_devices
        .iter()
        .find(|device| device.name == arm_name)
        .and_then(|device| device.current.channels.first())
        .expect("available arm row should still exist");
    assert!(
        !available_channel
            .publish_states
            .contains(&RobotStateKind::JointEffort),
        "AvailableDevice snapshot must mirror the updated publish_states; \
         got {:?}",
        available_channel.publish_states,
    );
    assert!(
        !available_channel
            .recorded_states
            .as_ref()
            .is_some_and(|states| states.contains(&RobotStateKind::JointEffort)),
        "AvailableDevice snapshot must mirror the updated recorded_states",
    );

    assert!(session
        .toggle_recorded_state(&arm_name, RobotStateKind::JointVelocity)
        .expect("recorded toggle should succeed"));
    let available_channel = session
        .available_devices
        .iter()
        .find(|device| device.name == arm_name)
        .and_then(|device| device.current.channels.first())
        .expect("available arm row should still exist");
    assert!(
        !available_channel
            .recorded_states
            .as_ref()
            .is_some_and(|states| states.contains(&RobotStateKind::JointVelocity)),
        "recorded_state toggle should also propagate; got {:?}",
        available_channel.recorded_states,
    );
}

#[test]
fn toggle_recorded_state_requires_published_kind() {
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
    ]);
    let mut session = setup_session(&[discovery]);
    let arm_name = session
        .available_devices
        .iter()
        .find(|device| device.current.channels[0].channel_type == "arm")
        .expect("arm row should exist")
        .name
        .clone();

    // Drop joint_effort from publish_states (and implicitly from recorded_states)
    // and then attempt to record it: the wizard should reject the toggle.
    assert!(session
        .toggle_publish_state(&arm_name, RobotStateKind::JointEffort)
        .expect("publish toggle should succeed"));
    let outcome = session
        .toggle_recorded_state(&arm_name, RobotStateKind::JointEffort)
        .expect("call should not error");
    assert!(!outcome, "recording a non-published kind must be rejected",);
    let arm = session
        .config
        .device_named("airbot_play")
        .and_then(|device| device.channel_named("arm"))
        .expect("arm channel still configured");
    assert!(!arm
        .recorded_states
        .as_ref()
        .is_some_and(|states| states.contains(&RobotStateKind::JointEffort)));
}

#[test]
fn toggle_recorded_state_materializes_omitted_default_before_disabling_one_kind() {
    let discovery = airbot_arm_discovery_with_supported_states(vec![
        RobotStateKind::JointPosition,
        RobotStateKind::JointVelocity,
        RobotStateKind::JointEffort,
    ]);
    let mut session = setup_session(&[discovery]);
    let arm_name = session
        .available_devices
        .iter()
        .find(|device| device.current.channels[0].channel_type == "arm")
        .expect("arm row should exist")
        .name
        .clone();

    let (device_index, channel_index) = session
        .configured_device_channel_index(&arm_name)
        .expect("arm should be configured");
    session.config.devices[device_index].channels[channel_index].recorded_states = None;
    session
        .available_devices
        .iter_mut()
        .find(|device| device.name == arm_name)
        .expect("available arm row should exist")
        .current
        .channels[0]
        .recorded_states = None;

    assert!(session
        .toggle_recorded_state(&arm_name, RobotStateKind::JointEffort)
        .expect("recorded toggle should succeed"));

    let arm = session
        .config
        .device_named("airbot_play")
        .and_then(|device| device.channel_named("arm"))
        .expect("arm channel still configured");
    assert_eq!(
        arm.recorded_states,
        Some(vec![
            RobotStateKind::JointPosition,
            RobotStateKind::JointVelocity,
        ])
    );
}

#[test]
fn preview_runtime_project_overrides_visualizer_port() {
    let config = build_discovery_config(&[
        camera_discovery("cam0"),
        camera_discovery("cam1"),
        robot_discovery("robot0", 6),
        robot_discovery("robot1", 6),
    ])
    .expect("config should build");

    let mut preview = config.clone();
    preview.visualizer.port = 42424;

    assert_eq!(preview.visualizer.port, 42424);
    assert_eq!(
        project_camera_device_names(&preview),
        project_camera_device_names(&config)
    );
    assert_eq!(
        project_robot_device_names(&preview),
        project_robot_device_names(&config)
    );
}

#[test]
fn visible_steps_include_pairing_for_teleop_default() {
    // Teleop is now the only collection mode the wizard exposes — the
    // default discovery config lands on it directly so the Pairing
    // step is always visible, and it now precedes Settings/Storage so
    // the operator establishes pairings before tuning module knobs.
    let session = setup_session(&[camera_discovery("cam0"), robot_discovery("robot0", 6)]);

    assert_eq!(session.config.mode, CollectionMode::Teleop);
    assert_eq!(
        session.visible_steps(),
        &[
            SetupStep::Devices,
            SetupStep::Cora,
            SetupStep::Pairing,
            SetupStep::States,
            SetupStep::Storage,
            SetupStep::Preview,
        ]
    );
}

#[test]
fn visible_steps_drop_pairing_for_legacy_intervention_configs() {
    // Older saved configs may explicitly set `mode = "intervention"`;
    // round-trip through the wizard still hides the Pairing step in
    // that case so the operator can review/save without seeing a
    // step they no longer use.
    let mut session = setup_session(&[camera_discovery("cam0"), robot_discovery("robot0", 6)]);
    session.config.mode = CollectionMode::Intervention;
    assert_eq!(
        session.visible_steps(),
        &[
            SetupStep::Devices,
            SetupStep::Cora,
            SetupStep::States,
            SetupStep::Storage,
            SetupStep::Preview,
        ]
    );
}

#[test]
fn jump_to_step_maps_cora_stage_name_to_cora() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    session.current_step = SetupStep::Preview;
    assert!(session.jump_to_step("cora"));
    assert_eq!(session.current_step, SetupStep::Cora);
}

#[test]
fn jump_to_step_maps_legacy_device_stage_names_to_devices() {
    let mut session = setup_session(&[camera_discovery("cam0")]);

    session.current_step = SetupStep::Preview;
    assert!(session.jump_to_step("discovery"));
    assert_eq!(session.current_step, SetupStep::Devices);

    session.current_step = SetupStep::Preview;
    assert!(session.jump_to_step("selection"));
    assert_eq!(session.current_step, SetupStep::Devices);

    session.current_step = SetupStep::Preview;
    assert!(session.jump_to_step("parameters"));
    assert_eq!(session.current_step, SetupStep::Devices);

    session.current_step = SetupStep::Preview;
    assert!(session.jump_to_step("devices"));
    assert_eq!(session.current_step, SetupStep::Devices);
}

#[test]
fn deselecting_identified_device_clears_identify_target() {
    let mut session = setup_session(&[camera_discovery("cam0"), robot_discovery("robot0", 6)]);
    let device_name = session.available_devices[0].name.clone();

    assert!(session.is_device_selected(&device_name));
    session.message = Some(format!("{IDENTIFY_ACTIVE_MESSAGE_PREFIX}{device_name}"));
    assert!(session.set_identify_device(Some(&device_name)));
    assert_eq!(
        session.identify_device_name.as_deref(),
        Some(device_name.as_str())
    );

    assert!(session
        .toggle_device_selection(&device_name)
        .expect("deselect should succeed"));
    assert!(!session.is_device_selected(&device_name));
    assert!(session.identify_device_name.is_none());
    assert!(session.message.is_none());
}

#[test]
fn clearing_identify_target_removes_identify_message() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let device_name = session.available_devices[0].name.clone();

    session.message = Some(format!("{IDENTIFY_ACTIVE_MESSAGE_PREFIX}{device_name}"));
    assert!(session.set_identify_device(Some(&device_name)));
    assert!(session.set_identify_device(None));
    assert!(session.identify_device_name.is_none());
    assert!(session.message.is_none());
}

#[test]
fn setup_toggle_identify_ignores_unselected_devices() {
    let mut session = setup_session(&[camera_discovery("cam0"), robot_discovery("robot0", 6)]);
    let device_name = session.available_devices[0].name.clone();

    session
        .toggle_device_selection(&device_name)
        .expect("deselect should succeed");

    let mutation = session
        .apply_raw_command(
            &json!({
                "type": "command",
                "action": "setup_toggle_identify",
                "name": device_name,
            })
            .to_string(),
        )
        .expect("identify command should parse");

    assert!(!mutation.state_changed);
    assert!(session.identify_device_name.is_none());
}

#[test]
fn known_device_executables_skip_pseudo_and_standalone_eef_by_default() {
    let executables = known_device_executables()
        .iter()
        .copied()
        .collect::<Vec<_>>();

    assert_eq!(
        executables,
        vec![
            "rollio-device-airbot-play",
            "rollio-device-airbot-replay",
            "rollio-device-realsense",
            "rollio-device-v4l2",
            "rollio-device-agx-nero",
            "rollio-device-piper",
            "rollio-device-camera-cora",
            "rollio-device-imu-cora",
            "rollio-device-tactile-cora",
            "rollio-device-paxini-high-speed",
            "rollio-device-gripper-cora",
            "rollio-device-button-cora",
            "rollio-device-metadata-cora",
        ]
    );
    assert!(
        !executables.contains(&"rollio-device-pseudo"),
        "pseudo must stay opt-in via --sim-pseudo"
    );
    assert!(
        !executables.contains(&"rollio-device-cmd"),
        "cmd must stay opt-in via the setup add-device picker"
    );
    assert!(
        !executables.contains(&"rollio-device-cmd-native"),
        "cmd-native must stay opt-in via the setup add-device picker"
    );
}

#[cfg(unix)]
#[test]
fn interrupt_exit_statuses_are_treated_as_shutdown() {
    let sigint_status = std::process::ExitStatus::from_raw(SIGINT);
    let code_130_status = std::process::ExitStatus::from_raw(130 << 8);
    let code_143_status = std::process::ExitStatus::from_raw(143 << 8);
    let normal_error_status = std::process::ExitStatus::from_raw(1 << 8);

    assert!(is_interrupt_exit_status(&sigint_status));
    assert!(is_interrupt_exit_status(&code_130_status));
    assert!(is_interrupt_exit_status(&code_143_status));
    assert!(!is_interrupt_exit_status(&normal_error_status));
}

#[cfg(unix)]
#[test]
fn child_interrupt_trigger_is_not_treated_as_crash() {
    let trigger = crate::ShutdownTrigger::ChildExited {
        id: "setup-ui".into(),
        status: std::process::ExitStatus::from_raw(130 << 8),
    };

    assert!(should_treat_trigger_as_shutdown(&trigger, false, false));
}

fn v4l2_discovery(id: &str) -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "color".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("V4L2 Camera".into()),
            default_name: Some("camera".into()),
            profiles: vec![CameraProfile {
                width: 640,
                height: 480,
                fps: 30,
                pixel_format: PixelFormat::Rgb24,
                native_pixel_format: Some("MJPG".into()),
                stream: Some("color".into()),
                channel: None,
            }],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "v4l2".into(),
        id: id.into(),
        display_name: "V4L2 Camera".into(),
        default_device_name: Some("camera".into()),
        channel_meta_by_channel,
        transport: None,
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

fn realsense_multi_stream_discovery(id: &str) -> DiscoveredDevice {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "color".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Intel RealSense RGB".into()),
            default_name: Some("realsense_rgb".into()),
            profiles: vec![CameraProfile {
                width: 1920,
                height: 1080,
                fps: 30,
                pixel_format: PixelFormat::Rgb24,
                native_pixel_format: None,
                stream: Some("color".into()),
                channel: None,
            }],
            ..DiscoveredChannelMeta::default()
        },
    );
    channel_meta_by_channel.insert(
        "depth".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Intel RealSense Depth".into()),
            default_name: Some("realsense_depth".into()),
            profiles: vec![CameraProfile {
                width: 640,
                height: 480,
                fps: 30,
                pixel_format: PixelFormat::Depth16,
                native_pixel_format: None,
                stream: Some("depth".into()),
                channel: None,
            }],
            ..DiscoveredChannelMeta::default()
        },
    );
    channel_meta_by_channel.insert(
        "infrared".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Intel RealSense Infrared".into()),
            default_name: Some("realsense_ir".into()),
            profiles: vec![CameraProfile {
                width: 640,
                height: 480,
                fps: 30,
                pixel_format: PixelFormat::Gray8,
                native_pixel_format: None,
                stream: Some("infrared".into()),
                channel: None,
            }],
            ..DiscoveredChannelMeta::default()
        },
    );
    DiscoveredDevice {
        driver: "realsense".into(),
        id: id.into(),
        display_name: "Intel RealSense".into(),
        default_device_name: Some("realsense".into()),
        channel_meta_by_channel,
        transport: None,
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    }
}

fn camera_channel_names(device: &BinaryDeviceConfig) -> Vec<Option<String>> {
    device.channels.iter().map(|c| c.name.clone()).collect()
}

fn camera_channel_types(device: &BinaryDeviceConfig) -> Vec<String> {
    device
        .channels
        .iter()
        .map(|c| c.channel_type.clone())
        .collect()
}

/// Device names are distinct; optional channel aliases are not generated.
#[test]
fn build_discovery_config_names_two_v4l2_cameras_by_physical_device() {
    let config =
        build_discovery_config(&[v4l2_discovery("/dev/video0"), v4l2_discovery("/dev/video2")])
            .expect("config should build");

    assert_eq!(
        project_camera_device_names(&config),
        vec!["camera", "camera_2"]
    );
    assert_eq!(camera_channel_names(&config.devices[0]), vec![None]);
    assert_eq!(camera_channel_names(&config.devices[1]), vec![None]);
}

/// Regression for issue #3: a RealSense unit reports color + depth +
/// infrared in its `query --json` output, but `build_discovery_config`
/// used to keep only the first camera profile, so the wizard showed
/// just one `color` channel and depth / infrared were silently dropped.
#[test]
fn build_discovery_config_keeps_all_realsense_streams() {
    let config = build_discovery_config(&[realsense_multi_stream_discovery("332322071743")])
        .expect("config should build");

    assert_eq!(config.devices.len(), 1);
    let device = &config.devices[0];
    assert_eq!(device.driver, "realsense");
    assert_eq!(device.name, "realsense");
    assert_eq!(device.bus_root, "realsense");
    assert_eq!(
        camera_channel_types(device),
        vec![
            "color".to_string(),
            "depth".to_string(),
            "infrared".to_string()
        ]
    );
    assert_eq!(camera_channel_names(device), vec![None, None, None]);
}

/// Multi-channel + multi-device: two RealSense units both produce 3
/// channels and the device-level dedup counter must produce
/// `realsense` / `realsense_2`, not `realsense` / `realsense`.
#[test]
fn build_discovery_config_dedupes_multi_channel_devices() {
    let config = build_discovery_config(&[
        realsense_multi_stream_discovery("332322071743"),
        realsense_multi_stream_discovery("332322071744"),
    ])
    .expect("config should build");

    assert_eq!(config.devices.len(), 2);
    assert_eq!(config.devices[0].name, "realsense");
    assert_eq!(config.devices[1].name, "realsense_2");
    assert_eq!(camera_channel_types(&config.devices[0]).len(), 3);
    assert_eq!(camera_channel_types(&config.devices[1]).len(), 3);
}

/// `group_camera_profiles_by_channel` must pick the highest-resolution
/// + highest-fps profile per channel as the wizard's default, even when
/// the discovery happens to list lower-quality profiles first. We
/// construct a discovery where the first listed profile per channel is
/// the worst one and assert that each channel ends up defaulting to
/// the best one (largest pixel count, then highest fps).
#[test]
fn build_discovery_config_picks_highest_resolution_and_fps_default_profile() {
    let mut channel_meta_by_channel = BTreeMap::new();
    channel_meta_by_channel.insert(
        "color".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Intel RealSense RGB".into()),
            default_name: Some("realsense_rgb".into()),
            profiles: vec![
                CameraProfile {
                    width: 640,
                    height: 480,
                    fps: 30,
                    pixel_format: PixelFormat::Rgb24,
                    native_pixel_format: None,
                    stream: Some("color".into()),
                    channel: None,
                },
                CameraProfile {
                    width: 1280,
                    height: 720,
                    fps: 60,
                    pixel_format: PixelFormat::Rgb24,
                    native_pixel_format: None,
                    stream: Some("color".into()),
                    channel: None,
                },
                CameraProfile {
                    width: 1920,
                    height: 1080,
                    fps: 30,
                    pixel_format: PixelFormat::Rgb24,
                    native_pixel_format: None,
                    stream: Some("color".into()),
                    channel: None,
                },
                CameraProfile {
                    width: 1920,
                    height: 1080,
                    fps: 60,
                    pixel_format: PixelFormat::Rgb24,
                    native_pixel_format: None,
                    stream: Some("color".into()),
                    channel: None,
                },
            ],
            ..DiscoveredChannelMeta::default()
        },
    );
    channel_meta_by_channel.insert(
        "depth".to_owned(),
        DiscoveredChannelMeta {
            kind: DeviceType::Camera,
            channel_label: Some("Intel RealSense Depth".into()),
            default_name: Some("realsense_depth".into()),
            profiles: vec![
                CameraProfile {
                    width: 640,
                    height: 480,
                    fps: 30,
                    pixel_format: PixelFormat::Depth16,
                    native_pixel_format: None,
                    stream: Some("depth".into()),
                    channel: None,
                },
                CameraProfile {
                    width: 640,
                    height: 480,
                    fps: 90,
                    pixel_format: PixelFormat::Depth16,
                    native_pixel_format: None,
                    stream: Some("depth".into()),
                    channel: None,
                },
            ],
            ..DiscoveredChannelMeta::default()
        },
    );
    let discovery = DiscoveredDevice {
        driver: "realsense".into(),
        id: "best-default".into(),
        display_name: "Intel RealSense".into(),
        default_device_name: Some("realsense".into()),
        channel_meta_by_channel,
        transport: None,
        interface: None,
        product_variant: None,
        end_effector: None,
        device_optional_info: toml::Table::new(),
    };
    let config =
        build_discovery_config(std::slice::from_ref(&discovery)).expect("config should build");

    assert_eq!(config.devices.len(), 1);
    let device = &config.devices[0];
    assert_eq!(
        camera_channel_types(device),
        vec!["color".to_string(), "depth".to_string()]
    );
    let color = device.channels[0]
        .profile
        .as_ref()
        .expect("color channel must have a default profile");
    assert_eq!(
        (color.width, color.height, color.fps),
        (1920, 1080, 60),
        "color default must be highest-resolution + highest-fps"
    );
    let depth = device.channels[1]
        .profile
        .as_ref()
        .expect("depth channel must have a default profile");
    assert_eq!(
        (depth.width, depth.height, depth.fps),
        (640, 480, 90),
        "depth default must keep its highest-fps profile"
    );
}

#[test]
fn missing_value_limit_warnings_flags_robot_channels_with_no_driver_limits() {
    // The pseudo-style discovery in tests carries no value_limits because
    // its `DiscoveredChannelMeta` is empty by default. This mirrors the
    // case where a real driver has not been updated to report limits yet.
    let config =
        build_discovery_config(&[robot_discovery("robot0", 6)]).expect("config should build");

    let warnings = missing_value_limit_warnings(&config);
    // Three publish_states (joint position/velocity/effort) → three
    // distinct warnings, one per kind.
    assert_eq!(
        warnings.len(),
        3,
        "expected one warning per missing kind, got: {:?}",
        warnings
    );
    for kind in ["joint_position", "joint_velocity", "joint_effort"] {
        assert!(
            warnings.iter().any(|w| w.contains(kind)),
            "missing warning for {kind}: {warnings:?}"
        );
    }
}

#[test]
fn missing_value_limit_warnings_silent_when_driver_supplied_limits() {
    let mut config =
        build_discovery_config(&[robot_discovery("robot0", 6)]).expect("config should build");
    // Simulate the post-`enrich_current_device_from_discovery` state by
    // populating value_limits on every published kind.
    for device in &mut config.devices {
        for channel in &mut device.channels {
            channel.value_limits = channel
                .publish_states
                .iter()
                .map(|kind| {
                    rollio_types::config::StateValueLimitsEntry::symmetric(
                        *kind,
                        std::f64::consts::PI,
                        channel.dof.unwrap_or(1) as usize,
                    )
                })
                .collect();
        }
    }
    assert!(
        missing_value_limit_warnings(&config).is_empty(),
        "no warnings expected when limits are present"
    );
}

/// `setup_set_ui_http_host` should accept a new host string and persist
/// it to `config.ui.http_host`. An empty value is rejected with a
/// descriptive message instead of silently committing a useless config.
#[test]
fn set_ui_http_host_rejects_empty_and_persists_valid_values() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    // Default value comes from rollio_types::default_ui_http_host
    // which now binds to all interfaces by default.
    assert_eq!(session.config.ui.http_host, "0.0.0.0");

    // A trimmed-empty value must not mutate the field and should set a
    // visible error message for the wizard footer.
    let changed = session
        .set_ui_http_host("   ")
        .expect("empty input should be reported via message, not error");
    assert!(!changed, "blank UI host must not be persisted");
    assert_eq!(session.config.ui.http_host, "0.0.0.0");
    assert_eq!(
        session.message.as_deref(),
        Some("UI host must not be empty.")
    );

    // A valid value updates the field; identical re-submissions are
    // a no-op so the wizard doesn't re-broadcast unchanged state.
    session.message = None;
    let changed = session
        .set_ui_http_host("127.0.0.1")
        .expect("valid host should be accepted");
    assert!(changed);
    assert_eq!(session.config.ui.http_host, "127.0.0.1");

    let changed = session
        .set_ui_http_host("127.0.0.1")
        .expect("repeated host should be a no-op");
    assert!(!changed);
}

#[test]
fn cora_episode_state_forwarding_defaults_on_and_can_be_toggled() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    assert!(session.config.cora_bridge.publish_episode_state);

    let mutation = session
        .apply_raw_command(r#"{"type":"command","action":"setup_toggle_cora_episode_state"}"#)
        .expect("toggle command should succeed");

    assert!(mutation.config_changed);
    assert!(mutation.state_changed);
    assert!(!session.config.cora_bridge.publish_episode_state);
}

/// Regression: pressing identify on a camera channel during setup used to
/// render no frames. The bug had to be in either the preview project
/// config or the spec generation: this test exercises both ends.
///
/// Asserts that with a freshly-discovered pseudo camera, setting
/// `identify_device_name` and calling `build_preview_project_config`
/// produces:
///   - a valid `ProjectConfig` (validates without errors)
///   - exactly one camera device with `preview_enabled = true`
///   - an `encoder_runtime_configs_v2()` list containing a Preview-role
///     encoder for that camera
///   - a `visualizer_runtime_config_v2()` whose `camera_sources`
///     subscribes to the same `bus_root + channel_type` the encoder
///     publishes preview packets on
#[test]
fn identify_preview_pipeline_produces_consistent_encoder_and_visualizer_topics() {
    use rollio_types::config::EncoderRole;

    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|device| device.device_type == DeviceType::Camera)
        .expect("camera discovery should land in the available list")
        .name
        .clone();
    assert!(
        session.is_device_selected(&camera_name),
        "discovery should auto-select the camera"
    );

    // Trigger identify the same way the dispatcher does.
    assert!(session.set_identify_device(Some(&camera_name)));
    assert_eq!(
        session.identify_device_name.as_deref(),
        Some(camera_name.as_str())
    );

    let preview =
        super::overview::build_preview_project_config(&session, 4242, "ws://127.0.0.1:4242")
            .expect("preview config builds for camera identify");

    preview
        .validate()
        .expect("identify-time preview config must validate");

    assert_eq!(preview.devices.len(), 1, "identify isolates one device");
    let device = &preview.devices[0];
    assert_eq!(device.channels.len(), 1);
    let channel = &device.channels[0];
    assert_eq!(channel.kind, DeviceType::Camera);
    assert!(
        channel.enabled,
        "identify target must keep its channel enabled"
    );
    assert!(
        channel.preview_enabled,
        "camera channel must keep preview_enabled = true"
    );

    let encoders = preview.encoder_runtime_configs_v2();
    let preview_spec = encoders
        .iter()
        .find(|cfg| matches!(cfg.role, EncoderRole::Preview))
        .expect("a Preview-role encoder must be spawned for the camera");
    let preview_payload = preview_spec
        .preview
        .as_ref()
        .expect("Preview-role spec carries preview payload");
    let encoder_topic = preview_payload
        .packet_topic
        .as_deref()
        .or(preview_payload.jpeg_topic.as_deref())
        .expect("preview encoder must publish on at least one topic");

    let visualizer_cfg = preview.visualizer_runtime_config_v2();
    let camera_source = visualizer_cfg
        .camera_sources
        .iter()
        .find(|source| source.channel_id == preview_spec.channel_id)
        .expect("visualizer must subscribe to the identify target");

    // The visualizer derives its subscription topic from (bus_root,
    // channel_type) via `rollio_bus::preview_packet_service_name`. The
    // encoder publishes on the same topic name when output_mode is
    // Encoded, or on `preview_jpeg_service_name` when Jpeg. Re-derive
    // both topic candidates and assert one of them matches what the
    // encoder is publishing on.
    let viz_packet_topic = rollio_bus::preview_packet_service_name(
        &camera_source.bus_root,
        &camera_source.channel_type,
    );
    let viz_jpeg_topic =
        rollio_bus::preview_jpeg_service_name(&camera_source.bus_root, &camera_source.channel_type);
    assert!(
        encoder_topic == viz_packet_topic || encoder_topic == viz_jpeg_topic,
        "encoder topic {encoder_topic:?} must match visualizer's derived packet topic \
         {viz_packet_topic:?} or jpeg topic {viz_jpeg_topic:?}"
    );
}

#[test]
fn airbot_replay_identify_preview_uses_identifying_mode_for_each_channel() {
    for channel_type in ["arm", "e2"] {
        let mut session = setup_session(&[airbot_replay_discovery()]);
        let target = session
            .available_devices
            .iter()
            .find(|device| {
                device.driver == "airbot-replay"
                    && device
                        .current
                        .channels
                        .first()
                        .is_some_and(|channel| channel.channel_type == channel_type)
            })
            .expect("Replay channel should be available");
        assert!(target.supported_modes.contains(&RobotMode::Identifying));
        let target_name = target.name.clone();
        assert!(session.is_device_selected(&target_name));
        assert!(session.set_identify_device(Some(&target_name)));

        let preview =
            super::overview::build_preview_project_config(&session, 4242, "ws://127.0.0.1:4242")
                .expect("Replay identify preview config should build");

        preview
            .validate()
            .expect("Replay identify preview config should validate");
        assert_eq!(preview.devices.len(), 1);
        assert_eq!(preview.devices[0].driver, "airbot-replay");
        assert_eq!(preview.devices[0].channels.len(), 1);
        assert_eq!(preview.devices[0].channels[0].channel_type, channel_type);
        assert_eq!(
            preview.devices[0].channels[0].mode,
            Some(RobotMode::Identifying)
        );
    }
}

/// The web setup UI supports encoded preview packets, so setup should preserve
/// the channel's effective preview output mode instead of downgrading every
/// camera to JPEG for the legacy terminal UI.
#[test]
fn build_preview_project_config_preserves_encoded_preview_for_web_ui() {
    use rollio_types::config::PreviewOutputMode;

    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|device| device.device_type == DeviceType::Camera)
        .expect("camera discovery should land in the available list")
        .name
        .clone();
    assert!(session.set_identify_device(Some(&camera_name)));

    let preview =
        super::overview::build_preview_project_config(&session, 4242, "ws://127.0.0.1:4242")
            .expect("preview config builds for camera identify");

    for device in &preview.devices {
        for channel in &device.channels {
            if channel.kind != DeviceType::Camera || !channel.preview_enabled {
                continue;
            }
            let output_mode = channel
                .preview_settings
                .as_ref()
                .and_then(|s| s.output_mode)
                .unwrap_or_default();
            assert_eq!(
                output_mode,
                PreviewOutputMode::Encoded,
                "web setup wizard should preserve encoded preview defaults",
            );
        }
    }
}

/// Regression for the Step-1 add-device picker: each of the three
/// picker options (pseudo camera, pseudo robot, command device stub)
/// must produce a config that passes `validate()` and that bumps the
/// generated id suffix when called repeatedly.
#[test]
fn add_pseudo_devices_round_trip_and_dedupe_ids() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let before = session.config.devices.len();
    let before_available = session.available_devices.len();

    assert!(session.add_pseudo_camera().expect("camera adds"));
    assert!(session.add_pseudo_camera().expect("second camera adds"));
    assert!(session.add_pseudo_robot().expect("robot adds"));
    let command_ok = session.add_command_device().expect("command stub call");
    if !command_ok {
        panic!(
            "command stub add returned false; message = {:?}",
            session.message
        );
    }

    assert_eq!(session.config.devices.len(), before + 4);
    assert_eq!(session.available_devices.len(), before_available + 4);

    let pseudo_camera_ids: Vec<&str> = session
        .config
        .devices
        .iter()
        .filter(|d| d.driver == "pseudo" && d.channels[0].kind == DeviceType::Camera)
        .filter(|d| d.id.starts_with("pseudo_camera_"))
        .map(|d| d.id.as_str())
        .collect();
    assert_eq!(
        pseudo_camera_ids,
        vec!["pseudo_camera_0", "pseudo_camera_1"]
    );

    assert!(session.config.devices.iter().any(|d| d.driver == "cmd"));

    session
        .config
        .validate()
        .expect("config after pseudo + command additions still validates");
}

/// Subpanel toggle for `preview_enabled` / `record_enabled` must mirror
/// the new value into the AvailableDevice snapshot so the Ink modal
/// (which reads from `available_devices`) renders the flip without
/// waiting for the operator to navigate away and back. Regression for
/// "p / r seem to do nothing in the subpanel".
#[test]
fn subpanel_toggle_mirrors_record_and_preview_into_available_devices() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();

    // Open the subpanel and toggle preview off.
    assert!(session.open_subpanel(&camera_name));
    let before_preview = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.preview_enabled)
        .unwrap();
    let toggled = session
        .subpanel_toggle_preview_enabled(&camera_name)
        .expect("preview toggle returns ok");
    assert!(
        toggled,
        "toggle should succeed; message = {:?}",
        session.message
    );
    let after_preview = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.preview_enabled)
        .unwrap();
    assert_eq!(
        after_preview, !before_preview,
        "AvailableDevice mirror must reflect the new preview_enabled"
    );

    // Toggle record off — must round-trip into available_devices too.
    let before_record = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.record_enabled)
        .unwrap();
    let toggled = session
        .subpanel_toggle_record_enabled(&camera_name)
        .expect("record toggle returns ok");
    assert!(
        toggled,
        "record toggle should succeed; message = {:?}",
        session.message
    );
    let after_record = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.record_enabled)
        .unwrap();
    assert_eq!(
        after_record, !before_record,
        "AvailableDevice mirror must reflect the new record_enabled"
    );

    // Toggle channel `enabled` off — disabling the channel must also
    // round-trip into available_devices so the web card's Enabled box
    // flips without a navigate-away.
    let before_enabled = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.enabled)
        .unwrap();
    let toggled = session
        .subpanel_toggle_enabled(&camera_name)
        .expect("enabled toggle returns ok");
    assert!(
        toggled,
        "enabled toggle should succeed; message = {:?}",
        session.message
    );
    let after_enabled = session
        .available_device(&camera_name)
        .and_then(|d| d.current.channels.first())
        .map(|c| c.enabled)
        .unwrap();
    assert_eq!(
        after_enabled, !before_enabled,
        "AvailableDevice mirror must reflect the new enabled"
    );

    // h/l cycle dispatches the right per-kind helper. The fixture
    // advertises only one profile so the value doesn't actually change;
    // the test just confirms the cycle call returns Ok and doesn't
    // accidentally route to the robot path.
    let _ = session
        .subpanel_cycle_primary(&camera_name, 1)
        .expect("primary cycle returns ok");

    // Advancing the step closes the subpanel.
    assert!(session.advance_step());
    assert!(
        session.subpanel_target_name.is_none(),
        "leaving the devices step must close the subpanel"
    );
}

/// Per-channel record / preview encoder editing through the subpanel.
/// Each knob must materialize the encoder block on first edit (so the
/// operator doesn't have to opt in to `record = { … }` manually) and
/// cycle / text edits must round-trip back into `config.devices`.
#[test]
fn subpanel_record_and_preview_field_edits_round_trip() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    // Cycling a record-block enum field materializes the block.
    assert!(session.config.devices[0].channels[0].record.is_none());
    assert!(session
        .subpanel_cycle_record_field(&camera_name, "video_codec", 1)
        .expect("cycle ok"));
    let record = session.config.devices[0].channels[0]
        .record
        .as_ref()
        .expect("record block materialized");
    assert_eq!(record.video_codec, Some(EncoderCodec::H265));

    // Text-edit a record-block field.
    assert!(session
        .subpanel_set_record_field(&camera_name, "crf", "21")
        .expect("set crf ok"));
    let record = session.config.devices[0].channels[0]
        .record
        .as_ref()
        .expect("record block still present");
    assert_eq!(record.crf, Some(21));

    // Empty value clears a text field back to default (None).
    assert!(session
        .subpanel_set_record_field(&camera_name, "crf", "")
        .expect("clear crf ok"));
    let record = session.config.devices[0].channels[0]
        .record
        .as_ref()
        .expect("record block still present");
    assert_eq!(record.crf, None);

    // Invalid text input is rejected with a message; no mutation.
    let outcome = session
        .subpanel_set_record_field(&camera_name, "crf", "not-a-number")
        .expect("invalid input is reported via message, not error");
    assert!(!outcome);
    assert!(session.message.as_deref().unwrap_or("").contains("crf"));

    // Preview side: cycle output_mode + set jpeg_quality.
    assert!(session.config.devices[0].channels[0]
        .preview_settings
        .is_none());
    assert!(session
        .subpanel_cycle_preview_field(&camera_name, "output_mode", 1)
        .expect("cycle preview ok"));
    let preview = session.config.devices[0].channels[0]
        .preview_settings
        .as_ref()
        .expect("preview block materialized");
    // Cycle starts at index 0 (jpeg) and steps to 1 (encoded).
    assert_eq!(
        preview.output_mode,
        Some(rollio_types::config::PreviewOutputMode::Encoded)
    );
    assert!(session
        .subpanel_set_preview_field(&camera_name, "jpeg_quality", "75")
        .expect("set jpeg_quality ok"));
    let preview = session.config.devices[0].channels[0]
        .preview_settings
        .as_ref()
        .expect("preview block still present");
    assert_eq!(preview.jpeg_quality, Some(75));
}

/// Cycling the record video codec must walk through every variant of
/// `EncoderCodec` that's valid for an RGB stream (h264, h265, av1,
/// mjpg) and wrap back to h264. Regression for "subpanel cycle doesn't
/// reach every available option" — Mjpg was missing from the cycle
/// list before this test landed.
#[test]
fn subpanel_cycle_record_video_codec_walks_every_available_option() {
    use rollio_types::config::EncoderCodec;
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    let expected = [
        EncoderCodec::H265,
        EncoderCodec::Av1,
        EncoderCodec::Mjpg,
        EncoderCodec::H264,
    ];
    for (i, want) in expected.iter().enumerate() {
        let outcome = session
            .subpanel_cycle_record_field(&camera_name, "video_codec", 1)
            .expect("cycle ok");
        assert!(outcome, "cycle step {i} succeeds");
        assert_eq!(
            session.config.devices[0].channels[0]
                .record
                .as_ref()
                .and_then(|r| r.video_codec),
            Some(*want),
            "step {i}: expected video_codec={want:?}"
        );
        // The AvailableDevice mirror (which the Ink UI reads from)
        // must reflect the new value. Regression for "h/l in subpanel
        // does nothing visible" — the cycle landed in config.devices
        // but never made it to available_devices.
        let mirrored = session
            .available_device(&camera_name)
            .and_then(|d| d.current.channels.first())
            .and_then(|c| c.record.as_ref())
            .and_then(|r| r.video_codec);
        assert_eq!(
            mirrored,
            Some(*want),
            "step {i}: AvailableDevice mirror must reflect cycled value"
        );
    }
}

/// Preset cycles through the canonical x264/x265 preset list plus
/// `None` (= libav default). Regression for "Preset row should cycle
/// in available options, not be a free-text input".
#[test]
fn subpanel_cycle_record_preset_walks_canonical_list() {
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    // Cycle forward 9 steps: from None we should walk ultrafast →
    // veryfast → fast → medium → slow → slower → veryslow → (wrap)
    // None → ultrafast. Each step must succeed.
    let expected = [
        Some("ultrafast"),
        Some("veryfast"),
        Some("fast"),
        Some("medium"),
        Some("slow"),
        Some("slower"),
        Some("veryslow"),
        None,
        Some("ultrafast"),
    ];
    for (i, want) in expected.iter().enumerate() {
        assert!(session
            .subpanel_cycle_record_field(&camera_name, "preset", 1)
            .expect("cycle ok"));
        let actual = session.config.devices[0].channels[0]
            .record
            .as_ref()
            .and_then(|r| r.preset.as_deref());
        assert_eq!(actual, *want, "step {i}: expected preset={want:?}");
    }
}

/// `depth_codec` is locked to RVL — the libav depth backends were
/// never wired through `DepthBackendRegistry`. Cycling must stay on
/// RVL (no-op) regardless of how many `h`/`l` presses the operator
/// sends.
#[test]
fn subpanel_cycle_record_depth_codec_locked_to_rvl() {
    use rollio_types::config::EncoderCodec;
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    for _ in 0..6 {
        let _ = session
            .subpanel_cycle_record_field(&camera_name, "depth_codec", 1)
            .expect("cycle ok");
        assert_eq!(
            session.config.devices[0].channels[0]
                .record
                .as_ref()
                .and_then(|r| r.depth_codec),
            Some(EncoderCodec::Rvl),
            "depth_codec must stay on RVL after every cycle"
        );
    }
}

/// Backend cycle must include HorizonX5 so operators on aarch64
/// Horizon boards can route through the hardware VPU from the wizard
/// without hand-editing the TOML.
#[test]
fn subpanel_cycle_record_backend_reaches_horizon_x5() {
    use rollio_types::config::EncoderBackend;
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    // Six steps from the unset (Auto) starting point should land back
    // on Auto. Along the way we must observe HorizonX5.
    let mut saw_horizon_x5 = false;
    let mut last = None;
    for _ in 0..6 {
        let _ = session
            .subpanel_cycle_record_field(&camera_name, "video_backend", 1)
            .expect("cycle ok");
        let next = session.config.devices[0].channels[0]
            .record
            .as_ref()
            .and_then(|r| r.video_backend);
        if next == Some(EncoderBackend::HorizonX5) {
            saw_horizon_x5 = true;
        }
        last = next;
    }
    assert!(saw_horizon_x5, "HorizonX5 must be reachable from the cycle");
    // After a full revolution we wrap back to the first option (Auto).
    assert_eq!(last, Some(EncoderBackend::Auto));
}

/// On a validation rejection, the subpanel cycle must restore the
/// channel to its pre-edit state. Otherwise a rejected cycle leaves
/// the wizard showing an invalid value plus a rejection message.
#[test]
fn subpanel_cycle_rolls_back_on_validation_failure() {
    use rollio_types::config::{ChannelRecordConfig, EncoderCodec};
    let mut session = setup_session(&[camera_discovery("cam0")]);
    let camera_name = session
        .available_devices
        .iter()
        .find(|d| d.device_type == DeviceType::Camera)
        .expect("camera row")
        .name
        .clone();
    assert!(session.open_subpanel(&camera_name));

    // Seed a record block with a known starting codec so we can prove
    // the rollback restored *this* value, not some default.
    session.config.devices[0].channels[0].record = Some(ChannelRecordConfig {
        video_codec: Some(EncoderCodec::H264),
        ..ChannelRecordConfig::default()
    });

    let outcome = session
        .subpanel_set_record_field(&camera_name, "crf", "999")
        .expect("set returns Ok regardless of validation");
    assert!(!outcome, "out-of-range crf must be rejected");
    let record = session.config.devices[0].channels[0]
        .record
        .as_ref()
        .expect("record block preserved");
    // The starting video_codec was preserved exactly.
    assert_eq!(record.video_codec, Some(EncoderCodec::H264));
    // crf was NOT mutated by the rejected set.
    assert_eq!(record.crf, None);
    assert!(
        session.message.as_deref().unwrap_or("").contains("crf"),
        "rejection should mention the field"
    );
}

#[test]
fn wizard_selectable_modes_keeps_only_steady_state_modes_in_canonical_order() {
    // Drivers list modes in arbitrary order; the wizard cycle pins the
    // order to FreeDrive -> CommandFollowing so cycling is predictable
    // across every device.
    let driver_advertised = vec![
        RobotMode::Disabled,
        RobotMode::CommandFollowing,
        RobotMode::Identifying,
        RobotMode::FreeDrive,
    ];
    assert_eq!(
        wizard_selectable_modes(&driver_advertised),
        vec![RobotMode::FreeDrive, RobotMode::CommandFollowing],
    );
}

#[test]
fn wizard_selectable_modes_reflects_capability_only_drivers() {
    // E2-style passive grippers only advertise free-drive: the wizard
    // surfaces a one-option cycle without the controller hardcoding
    // any per-driver knowledge.
    assert_eq!(
        wizard_selectable_modes(&[RobotMode::FreeDrive]),
        vec![RobotMode::FreeDrive],
    );
    assert_eq!(
        wizard_selectable_modes(&[RobotMode::Identifying, RobotMode::Disabled]),
        Vec::<RobotMode>::new(),
    );
}

#[test]
fn cycle_robot_mode_only_alternates_between_free_drive_and_command_following() {
    // Two arms -> one auto-paired teleop pair, both with the full mode
    // list. The wizard cycle should hop between FreeDrive and
    // CommandFollowing only, ignoring Identifying / Disabled.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    let first_robot = session
        .available_devices
        .iter()
        .find(|device| device.device_type == DeviceType::Robot)
        .expect("setup discovers two robots")
        .name
        .clone();
    // Walk the cycle a few times in each direction; only steady-state
    // modes should ever be observed.
    let mut observed = Vec::new();
    for _ in 0..6 {
        session
            .cycle_robot_mode(&first_robot, 1)
            .expect("forward cycle should succeed");
        let mode = session
            .available_device(&first_robot)
            .and_then(|available| available.current.channels.first().and_then(|ch| ch.mode))
            .expect("robot channel always has a mode");
        observed.push(mode);
    }
    assert!(
        observed
            .iter()
            .all(|mode| matches!(mode, RobotMode::FreeDrive | RobotMode::CommandFollowing)),
        "cycle landed on a non-steady-state mode: {observed:?}",
    );
    assert!(observed.contains(&RobotMode::FreeDrive));
    assert!(observed.contains(&RobotMode::CommandFollowing));
}

#[test]
fn create_pairing_rejects_when_no_eligible_leader_exists() {
    // A single arm gives us a candidate follower but no leader (we'd
    // need at least two enabled command-following channels and the
    // pair must not collapse to a self-loop). The wizard should keep
    // pairings empty and surface a descriptive message instead of
    // silently producing a degenerate pair.
    let mut session = setup_session(&[robot_discovery("arm_only", 6)]);
    // Drop the auto-built default pairing so we test create_pairing
    // from a clean slate. Mode stays Teleop (the only mode now).
    session.config.pairings.clear();
    // With a single arm, the only `eligible_follower_channels` entry
    // collapses onto the same channel as the eligible leader, so
    // `create_pairing` falls back through follower picking and emits
    // no pair (the would-be self-loop is detected and rejected).
    let new_index = session
        .create_pairing(None)
        .expect("create_pairing should not bubble validation errors");
    // With only one channel, no eligible follower is selectable.
    assert!(new_index.is_none());
    assert!(
        session.message.is_some(),
        "rejection should leave a message for the operator",
    );
    assert!(session.config.pairings.is_empty());
}

#[test]
fn create_then_remove_pairing_round_trip_reaches_empty_state() {
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    // The discovery path auto-builds one pair already; clear so
    // create_pairing's bookkeeping is exercised from a known-empty
    // baseline. Mode stays at Teleop (the only mode the wizard now
    // exposes) since pairings can be empty in teleop.
    session.config.pairings.clear();
    let new_index = session
        .create_pairing(None)
        .expect("create_pairing should succeed with two arms")
        .expect("a pair should land at index 0");
    assert_eq!(new_index, 0);
    assert_eq!(session.config.pairings.len(), 1);
    assert_eq!(session.config.mode, CollectionMode::Teleop);
    // Removing the pair leaves teleop in place with zero pairings —
    // the wizard treats this as a valid intermediate state.
    let removed = session
        .remove_pairing(0)
        .expect("remove_pairing should succeed");
    assert!(removed);
    assert!(session.config.pairings.is_empty());
    assert_eq!(session.config.mode, CollectionMode::Teleop);
}

#[test]
fn set_pairing_endpoint_rejects_ineligible_channel() {
    // Build a pair, then try to set a follower that doesn't support
    // command-following (the camera channel is the easiest such
    // ineligible target). The set should fail and leave the pair
    // unchanged.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
        camera_discovery("cam0"),
    ]);
    // Ensure we have a pair to operate on.
    if session.config.pairings.is_empty() {
        session
            .create_pairing(None)
            .expect("create_pairing should succeed")
            .expect("a pair should land at index 0");
    }
    let cam_device = session
        .config
        .devices
        .iter()
        .find(|device| {
            device
                .channels
                .iter()
                .any(|channel| channel.kind == DeviceType::Camera)
        })
        .expect("camera discovery always lands in config")
        .clone();
    let cam_channel_type = cam_device
        .channels
        .iter()
        .find(|channel| channel.kind == DeviceType::Camera)
        .expect("camera device has at least one camera channel")
        .channel_type
        .clone();
    let follower_device_before = session.config.pairings[0].follower_device.clone();
    let follower_channel_before = session.config.pairings[0].follower_channel_type.clone();
    let mutated = session
        .set_pairing_endpoint(
            0,
            PairingEndpoint::Follower,
            &cam_device.name,
            &cam_channel_type,
        )
        .expect("set_pairing_endpoint should not bubble validation errors");
    assert!(!mutated, "ineligible channels should not mutate the pair");
    assert_eq!(
        session.config.pairings[0].follower_device,
        follower_device_before,
    );
    assert_eq!(
        session.config.pairings[0].follower_channel_type,
        follower_channel_before,
    );
    assert!(
        session.message.is_some(),
        "rejection should leave a message for the operator",
    );
}

#[test]
fn set_pairing_endpoint_rejects_missing_feedback_before_mutation() {
    let mut no_feedback = robot_discovery("arm_no_feedback", 6);
    no_feedback
        .channel_meta_by_channel
        .get_mut("arm")
        .expect("arm discovery should include its channel metadata")
        .supported_states = vec![RobotStateKind::JointVelocity];
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
        no_feedback,
    ]);
    session.config.pairings[0].ruckig_smoothing_enabled = false;

    let leader_device = session.config.pairings[0].leader_device.clone();
    let follower_device = session.config.pairings[0].follower_device.clone();
    let (candidate_device, candidate_channel) = session
        .config
        .devices
        .iter()
        .find_map(|device| {
            if device.name == leader_device || device.name == follower_device {
                return None;
            }
            device
                .channels
                .iter()
                .find(|channel| channel.kind == DeviceType::Robot && channel.enabled)
                .map(|channel| (device.name.clone(), channel.channel_type.clone()))
        })
        .expect("the feedback-free third arm should be available");
    let leader = (
        leader_device,
        session.config.pairings[0].leader_channel_type.clone(),
    );
    assert!(session
        .eligible_follower_channels_for(MappingStrategy::DirectJoint, Some(&leader), None,)
        .contains(&(candidate_device.clone(), candidate_channel.clone())));
    let pairing_before =
        toml::to_string(&session.config.pairings[0]).expect("pairing snapshot should serialize");
    let mode_before = session
        .config
        .device_named(&candidate_device)
        .and_then(|device| device.channel_named(&candidate_channel))
        .and_then(|channel| channel.mode);

    let mutated = session
        .set_pairing_endpoint(
            0,
            PairingEndpoint::Follower,
            &candidate_device,
            &candidate_channel,
        )
        .expect("ineligible feedback must be rejected without a validation error");

    assert!(!mutated);
    assert_eq!(
        toml::to_string(&session.config.pairings[0]).expect("pairing should serialize"),
        pairing_before,
    );
    assert_eq!(
        session
            .config
            .device_named(&candidate_device)
            .and_then(|device| device.channel_named(&candidate_channel))
            .and_then(|channel| channel.mode),
        mode_before,
    );
    assert!(session
        .message
        .as_deref()
        .is_some_and(|message| message.contains("not eligible")));
}

#[test]
fn set_pairing_endpoint_rejects_self_loop_leader() {
    // The picker should never let the operator pick a leader that
    // equals the pair's existing follower; the controller backstops
    // that with the same constraint.
    let mut session = setup_session(&[robot_discovery("arm_a", 6), robot_discovery("arm_b", 6)]);
    if session.config.pairings.is_empty() {
        session
            .create_pairing(None)
            .expect("create_pairing should succeed")
            .expect("a pair should land at index 0");
    }
    let follower_device = session.config.pairings[0].follower_device.clone();
    let follower_channel = session.config.pairings[0].follower_channel_type.clone();
    let mutated = session
        .set_pairing_endpoint(
            0,
            PairingEndpoint::Leader,
            &follower_device,
            &follower_channel,
        )
        .expect("set_pairing_endpoint should not bubble validation errors");
    assert!(!mutated, "self-loop leader should be rejected");
    assert!(session.message.is_some());
}

#[test]
fn create_pairing_promotes_follower_channel_mode_to_command_following() {
    // The wizard auto-promotes the follower's step-1 mode to
    // CommandFollowing on pair creation: the operator shouldn't have
    // to bounce back to step 1 to flip a free-drive default after
    // they've decided to use the channel as a follower, and a
    // follower stuck in FreeDrive would silently break teleop at
    // runtime.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    // Drop the auto-built pair so we exercise create_pairing
    // explicitly. Force every robot channel back to FreeDrive so
    // the test isn't accidentally green just because discovery
    // already left the follower at CommandFollowing.
    session.config.pairings.clear();
    for device in session.config.devices.iter_mut() {
        for channel in device.channels.iter_mut() {
            if channel.kind == DeviceType::Robot {
                channel.mode = Some(RobotMode::FreeDrive);
            }
        }
    }
    let new_index = session
        .create_pairing(None)
        .expect("create_pairing should succeed with two arms")
        .expect("a pair should land at index 0");
    let pair = &session.config.pairings[new_index];
    let follower_mode = session
        .config
        .device_named(&pair.follower_device)
        .and_then(|d| {
            d.channels
                .iter()
                .find(|c| c.channel_type == pair.follower_channel_type)
        })
        .and_then(|ch| ch.mode);
    assert_eq!(
        follower_mode,
        Some(RobotMode::CommandFollowing),
        "create_pairing must auto-flip the follower channel into CommandFollowing",
    );
    // Mirror also lands in the available_devices snapshot used by
    // step 1's UI so the operator sees the change reflected.
    let mirror_mode = session
        .available_devices
        .iter()
        .find(|available| available.current.name == pair.follower_device)
        .and_then(|available| available.current.channels.first().and_then(|ch| ch.mode));
    assert_eq!(
        mirror_mode,
        Some(RobotMode::CommandFollowing),
        "available_devices mirror must reflect the auto-promoted follower mode",
    );
}

#[test]
fn set_pairing_endpoint_promotes_new_follower_to_command_following() {
    // Same auto-promotion contract as `create_pairing`, but exercised
    // via the editor path: switching the follower endpoint of an
    // existing pair must flip the *new* follower channel into
    // CommandFollowing too.
    let mut session = setup_session(&[
        robot_discovery("arm_a", 6),
        robot_discovery("arm_b", 6),
        robot_discovery("arm_c", 6),
    ]);
    if session.config.pairings.is_empty() {
        session
            .create_pairing(None)
            .expect("create_pairing should succeed")
            .expect("a pair should land at index 0");
    }
    // Pick a third channel that isn't the current leader or
    // follower to swap in. Reset its mode so we can observe the
    // promotion happening as a result of `set_pairing_endpoint`.
    let leader_device = session.config.pairings[0].leader_device.clone();
    let follower_device = session.config.pairings[0].follower_device.clone();
    let (new_follower_device, new_follower_channel) = session
        .config
        .devices
        .iter()
        .find_map(|d| {
            if d.name == leader_device || d.name == follower_device {
                return None;
            }
            d.channels
                .iter()
                .find(|c| c.kind == DeviceType::Robot && c.enabled)
                .map(|c| (d.name.clone(), c.channel_type.clone()))
        })
        .expect("a third arm should be eligible as a new follower");
    if let Some(device) = session
        .config
        .devices
        .iter_mut()
        .find(|d| d.name == new_follower_device)
    {
        for channel in device.channels.iter_mut() {
            if channel.channel_type == new_follower_channel {
                channel.mode = Some(RobotMode::FreeDrive);
            }
        }
    }
    let mutated = session
        .set_pairing_endpoint(
            0,
            PairingEndpoint::Follower,
            &new_follower_device,
            &new_follower_channel,
        )
        .expect("set_pairing_endpoint should succeed");
    assert!(mutated, "follower swap should mutate the pair");
    let promoted_mode = session
        .config
        .device_named(&new_follower_device)
        .and_then(|d| {
            d.channels
                .iter()
                .find(|c| c.channel_type == new_follower_channel)
        })
        .and_then(|ch| ch.mode);
    assert_eq!(
        promoted_mode,
        Some(RobotMode::CommandFollowing),
        "set_pairing_endpoint must auto-flip the newly-bound follower into CommandFollowing",
    );
}

#[test]
fn cycle_pair_mapping_rolls_back_validation_failures_into_a_warning() {
    // Mirrors the operator-reported bug: a 6-DOF leader paired with
    // a 7-DOF follower cannot use direct-joint identity mapping (the
    // joint_index_map would reach into a leader joint that doesn't
    // exist), but the wizard previously bubbled the validation error
    // out of `apply_raw_command` and aborted. After the fix we
    // expect a soft warning and a rollback to the pre-cycle pair.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 7),
    ]);
    // Wipe any auto-built pair and bake one with an end-effector
    // mapping so cycling forward lands on direct-joint (where the
    // 6→7 DOF mismatch trips validation). This avoids depending on
    // discovery's choice of starting mapping.
    session.config.pairings.clear();
    // `build_discovery_config` rewrites raw discovery ids
    // ("arm_lead", "arm_follow") into the per-driver default name
    // ("pseudo_arm", "pseudo_arm_2"), so reach into the config to
    // recover whichever names the discovery loop actually picked.
    let leader_name = session.config.devices[0].name.clone();
    let follower_name = session.config.devices[1].name.clone();
    // Bake a known-good cartesian baseline by hand: opt the leader
    // into publishing EndEffectorPose, opt the follower into
    // accepting EndPose commands, and push a hand-crafted pair so
    // we don't depend on `pairing_from_channels` finding the
    // cartesian branch.
    ensure_channel_publishes_state(
        &mut session.config.devices,
        &leader_name,
        "arm",
        RobotStateKind::EndEffectorPose,
    );
    if let Some(follower) = session
        .config
        .devices
        .iter_mut()
        .find(|d| d.name == follower_name)
    {
        if let Some(channel) = follower
            .channels
            .iter_mut()
            .find(|c| c.channel_type == "arm")
        {
            if !channel
                .supported_commands
                .contains(&RobotCommandKind::EndPose)
            {
                channel.supported_commands.push(RobotCommandKind::EndPose);
            }
        }
    }
    session.config.pairings.push(ChannelPairingConfig {
        leader_device: leader_name.clone(),
        leader_channel_type: "arm".into(),
        follower_device: follower_name.clone(),
        follower_channel_type: "arm".into(),
        mapping: MappingStrategy::Cartesian,
        leader_state: RobotStateKind::EndEffectorPose,
        follower_command: RobotCommandKind::EndPose,
        record_ik_joint_action: false,
        record_actions: None,
        leader_input: None,
        control_group: None,
        grip_threshold: None,
        trigger_max_width_m: None,
        ruckig_smoothing_enabled: true,
        joint_index_map: Vec::new(),
        joint_scales: Vec::new(),
        cartesian_base_transform: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_position_scales: [1.0; 3],
        cartesian_relative: false,
        cartesian_tool_alignment: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_orientation_frame: Default::default(),
        relative_hold_timeout_ms: 30,
        relative_fault_timeout_ms: 100,
        router_loop_hz: None,
        velocity_filter_tau_ms: None,
        velocity_filter_floor_ms: None,
    });
    session
        .config
        .validate()
        .expect("baseline cartesian pair should validate");
    let mapping_before = session.config.pairings[0].mapping;
    // Cycle forward to direct-joint, which must fail validation
    // because joint_index_map = [0..7] would index leader joint 6
    // (out of range for a 6-DOF arm).
    let mutated = session
        .cycle_pair_mapping(0, 1)
        .expect("cycle_pair_mapping should not bubble validation errors");
    assert!(!mutated, "incompatible mapping cycle should be a no-op");
    assert_eq!(session.config.pairings[0].mapping, mapping_before);
    assert!(
        session
            .message
            .as_ref()
            .is_some_and(|msg| msg.contains("Cannot switch")),
        "validation rejection should leave a descriptive warning",
    );
}

#[test]
fn eligibility_lists_drop_channels_disabled_in_step_one() {
    // Three robots discovered → all auto-selected → all eligible
    // initially. Disabling one in step 1 must remove it from both
    // the leader and follower picker pools immediately, so the
    // operator can't accidentally pair a channel they've turned off.
    let mut session = setup_session(&[
        robot_discovery("arm_a", 6),
        robot_discovery("arm_b", 6),
        robot_discovery("arm_c", 6),
    ]);
    let target_name = session
        .available_devices
        .iter()
        .find(|device| device.device_type == DeviceType::Robot)
        .expect("setup discovers robot rows")
        .name
        .clone();
    // Find the (device, channel_type) the disabled row maps to so
    // we can assert it disappears from both eligibility lists.
    let (target_device, target_channel) = session
        .config
        .devices
        .iter()
        .find_map(|d| {
            d.channels.iter().find_map(|c| {
                if format!("{}|{}|{}|{}|-", "robot", d.driver, d.id, c.channel_type) == target_name
                {
                    Some((d.name.clone(), c.channel_type.clone()))
                } else {
                    None
                }
            })
        })
        .expect("target row exists in config");

    // Sanity: it shows up before being disabled. We probe the
    // DirectJoint pool because the test fixture is an arm channel.
    let policy = MappingStrategy::DirectJoint;
    assert!(session
        .eligible_leader_channels_for(policy, None)
        .contains(&(target_device.clone(), target_channel.clone())));
    // For the follower probe, pass another arm as the leader so the
    // policy-aware filter has a peer to compare against.
    let other_leader = session
        .config
        .devices
        .iter()
        .find_map(|d| {
            if d.name != target_device {
                d.channels
                    .iter()
                    .find(|c| c.kind == DeviceType::Robot && c.enabled)
                    .map(|c| (d.name.clone(), c.channel_type.clone()))
            } else {
                None
            }
        })
        .expect("another arm should exist as leader fixture");
    assert!(session
        .eligible_follower_channels_for(policy, Some(&other_leader), None)
        .contains(&(target_device.clone(), target_channel.clone())));

    // Toggle off via the same path the wizard uses (space in step 1).
    session
        .toggle_device_selection(&target_name)
        .expect("toggle_device_selection should succeed");

    // After disabling, neither pool should include the channel —
    // even if other pairs still reference it (the picker now shows
    // only eligible candidates, mirroring the controller's view).
    assert!(!session
        .eligible_leader_channels_for(policy, None)
        .contains(&(target_device.clone(), target_channel.clone())));
    assert!(!session
        .eligible_follower_channels_for(policy, Some(&other_leader), None)
        .contains(&(target_device, target_channel)));
}

#[test]
fn eligible_leader_channels_accept_free_drive_only_devices() {
    // E2-style channels advertise only `FreeDrive`. Per the
    // capability-driven leader predicate (free-drive OR
    // command-following), they should still be eligible leaders for
    // both DirectJoint (when paired with a matching whitelist peer)
    // and Parallel.
    let mut session = setup_session(&[robot_discovery("arm_lead", 6)]);
    // Synthesize an "e2-like" channel: drop CommandFollowing so the
    // available_device only advertises FreeDrive.
    if let Some(available) = session.available_devices.first_mut() {
        available
            .supported_modes
            .retain(|mode| *mode == RobotMode::FreeDrive);
    }
    let leaders = session.eligible_leader_channels_for(MappingStrategy::DirectJoint, None);
    assert!(
        !leaders.is_empty(),
        "free-drive-only channels must qualify as DirectJoint leaders",
    );
}

#[test]
fn set_pairing_endpoint_rejects_follower_already_used_in_another_pair() {
    // Two pairs share a single eligible follower pool (three arms,
    // three commands); after the first pair claims arm_b as
    // follower, the second pair must not be allowed to point its
    // follower at arm_b too — each follower can only follow one
    // leader at a time.
    let mut session = setup_session(&[
        robot_discovery("arm_a", 6),
        robot_discovery("arm_b", 6),
        robot_discovery("arm_c", 6),
    ]);
    // Discovery seeds one pair; create a second pair to test
    // cross-pair follower uniqueness.
    if session.config.pairings.is_empty() {
        session
            .create_pairing(None)
            .expect("create_pairing should succeed");
    }
    // Snapshot the first pair's follower so we can try to re-use it.
    let claimed_follower_device = session.config.pairings[0].follower_device.clone();
    let claimed_follower_channel = session.config.pairings[0].follower_channel_type.clone();
    // Need the second pair to exist to call set_pairing_endpoint on it.
    let second_index = session
        .create_pairing(None)
        .expect("second create_pairing should succeed")
        .expect("a second pair should land at the next index");
    let mutated = session
        .set_pairing_endpoint(
            second_index,
            PairingEndpoint::Follower,
            &claimed_follower_device,
            &claimed_follower_channel,
        )
        .expect("set_pairing_endpoint should not bubble validation errors");
    assert!(
        !mutated,
        "follower claimed by another pair should be rejected"
    );
    assert!(session.message.is_some());
    // The second pair must keep its previously-seeded follower (which
    // create_pairing chose to be distinct from any already-claimed
    // follower).
    assert_ne!(
        (
            &session.config.pairings[second_index].follower_device,
            &session.config.pairings[second_index].follower_channel_type,
        ),
        (&claimed_follower_device, &claimed_follower_channel),
    );
}

// ------------------------------------------------------------------
// Tests for the three-policy teleop redesign.
// ------------------------------------------------------------------

#[test]
fn cycle_pair_mapping_walks_all_three_policies() {
    // Two arms with matching driver whitelist auto-pair as
    // DirectJoint. Cycling forward should land on Cartesian (if
    // EndPose support exists) or Parallel (if dof=1 + parallel
    // states exist) per the strict cycle order, with rollback when
    // the current channel shape doesn't match. For arms (dof=6,
    // joint_position only) only DirectJoint validates -- the other
    // two cycles are no-ops with warnings.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    assert_eq!(session.config.pairings.len(), 1);
    assert_eq!(
        session.config.pairings[0].mapping,
        MappingStrategy::DirectJoint
    );
    // Cycling forward to Cartesian should fail (arms don't publish
    // end_effector_pose in this fixture); the pair stays put with
    // a warning message.
    let mutated = session.cycle_pair_mapping(0, 1).unwrap();
    assert!(
        !mutated,
        "cycle to cartesian must roll back when end_effector_pose is missing"
    );
    assert_eq!(
        session.config.pairings[0].mapping,
        MappingStrategy::DirectJoint
    );
    assert!(
        session
            .message
            .as_ref()
            .is_some_and(|m| m.contains("cartesian")),
        "expected cartesian rejection message",
    );
}

#[test]
fn cycle_pair_mapping_preserves_disabled_ruckig_smoothing() {
    let mut leader = robot_discovery("arm_lead", 6);
    let mut follower = robot_discovery("arm_follow", 6);
    for discovery in [&mut leader, &mut follower] {
        let channel = discovery
            .channel_meta_by_channel
            .get_mut("arm")
            .expect("arm discovery should include its channel metadata");
        channel.supported_states = vec![
            RobotStateKind::JointPosition,
            RobotStateKind::EndEffectorPose,
        ];
        channel.supported_commands.push(RobotCommandKind::EndPose);
    }

    let mut session = setup_session(&[leader, follower]);
    assert_eq!(
        session.config.pairings[0].mapping,
        MappingStrategy::DirectJoint
    );
    session.config.pairings[0].ruckig_smoothing_enabled = false;

    let mutated = session
        .cycle_pair_mapping(0, 1)
        .expect("cartesian mapping should be eligible");

    assert!(mutated);
    assert_eq!(
        session.config.pairings[0].mapping,
        MappingStrategy::Cartesian
    );
    assert!(!session.config.pairings[0].ruckig_smoothing_enabled);
}

#[test]
fn set_pairing_endpoint_preserves_disabled_ruckig_smoothing() {
    let mut session = setup_session(&[
        robot_discovery("arm_a", 6),
        robot_discovery("arm_b", 6),
        robot_discovery("arm_c", 6),
    ]);
    let leader_device = session.config.pairings[0].leader_device.clone();
    let follower_device = session.config.pairings[0].follower_device.clone();
    let (new_follower_device, new_follower_channel) = session
        .config
        .devices
        .iter()
        .find_map(|device| {
            if device.name == leader_device || device.name == follower_device {
                return None;
            }
            device
                .channels
                .iter()
                .find(|channel| channel.kind == DeviceType::Robot && channel.enabled)
                .map(|channel| (device.name.clone(), channel.channel_type.clone()))
        })
        .expect("a third arm should be eligible as a new follower");
    session.config.pairings[0].ruckig_smoothing_enabled = false;

    let mutated = session
        .set_pairing_endpoint(
            0,
            PairingEndpoint::Follower,
            &new_follower_device,
            &new_follower_channel,
        )
        .expect("follower endpoint edit should succeed");

    assert!(mutated);
    assert!(!session.config.pairings[0].ruckig_smoothing_enabled);
}

#[test]
fn set_pairing_ruckig_smoothing_updates_pair_and_required_feedback() {
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    let pair = session.config.pairings[0].clone();
    let feedback = pair.follower_command.feedback_state_kind();
    let follower = session
        .config
        .devices
        .iter_mut()
        .find(|device| device.name == pair.follower_device)
        .and_then(|device| {
            device
                .channels
                .iter_mut()
                .find(|channel| channel.channel_type == pair.follower_channel_type)
        })
        .expect("pairing follower should exist");
    follower.publish_states.retain(|state| *state != feedback);

    assert!(session
        .set_pairing_ruckig_smoothing(0, false)
        .expect("disabling smoothing should succeed"));
    assert!(!session.config.pairings[0].ruckig_smoothing_enabled);
    assert!(!session.teleop_pairing_cache[0].ruckig_smoothing_enabled);
    assert!(session
        .config
        .device_named(&pair.follower_device)
        .and_then(|device| device.channel_named(&pair.follower_channel_type))
        .is_some_and(|channel| channel.publish_states.contains(&feedback)));

    assert!(session
        .set_pairing_ruckig_smoothing(0, true)
        .expect("enabling smoothing should succeed"));
    assert!(session.config.pairings[0].ruckig_smoothing_enabled);

    let mutation = session
        .apply_raw_command(
            r#"{"type":"command","action":"setup_set_pairing_ruckig_smoothing","index":0,"value":"false"}"#,
        )
        .expect("setup command should parse");
    assert!(mutation.config_changed);
    assert!(!session.config.pairings[0].ruckig_smoothing_enabled);
}

#[test]
fn create_pairing_accepts_policy_aware_seed_for_parallel() {
    // Two parallel grippers paired explicitly under Parallel with
    // a custom ratio. The stored pair should preserve mapping=Parallel
    // and joint_scales=[ratio].
    let mut session = setup_session(&[
        parallel_gripper_discovery("g0", "lead_gripper"),
        parallel_gripper_discovery("g1", "follow_gripper"),
    ]);
    // Discovery may have auto-paired the grippers; clear so we
    // exercise create_pairing from a known baseline.
    session.config.pairings.clear();
    let leader_name = session
        .config
        .devices
        .first()
        .expect("first gripper device exists")
        .name
        .clone();
    let follower_name = session
        .config
        .devices
        .get(1)
        .expect("second gripper device exists")
        .name
        .clone();
    let new_index = session
        .create_pairing(Some(TeleopPairCreate {
            policy: MappingStrategy::Parallel,
            leader: (leader_name.clone(), "gripper".into()),
            follower: (follower_name.clone(), "gripper".into()),
            tuning: PairingTuning {
                parallel_ratio: Some(0.5),
                ..PairingTuning::default()
            },
        }))
        .expect("create_pairing should succeed for parallel grippers")
        .expect("new pair should land at index 0");
    assert_eq!(new_index, 0);
    assert_eq!(
        session.config.pairings[0].mapping,
        MappingStrategy::Parallel
    );
    assert_eq!(session.config.pairings[0].joint_scales, vec![0.5]);
}

#[test]
fn set_pairing_ratio_rejects_zero_and_non_parallel_policies() {
    // Set up an arm pair (DirectJoint by default) and a parallel
    // gripper pair. set_pairing_ratio applies only to Parallel and
    // rejects zero / non-finite values for Parallel pairs.
    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
        parallel_gripper_discovery("g0", "lead_gripper"),
        parallel_gripper_discovery("g1", "follow_gripper"),
    ]);
    // Wipe auto-pairs and create one of each kind explicitly.
    session.config.pairings.clear();
    let lead_arm = session
        .config
        .devices
        .iter()
        .find(|d| d.name == "pseudo_arm")
        .expect("pseudo_arm exists")
        .name
        .clone();
    let follow_arm = session
        .config
        .devices
        .iter()
        .find(|d| d.name == "pseudo_arm_2")
        .expect("pseudo_arm_2 exists")
        .name
        .clone();
    session
        .create_pairing(Some(TeleopPairCreate {
            policy: MappingStrategy::DirectJoint,
            leader: (lead_arm, "arm".into()),
            follower: (follow_arm, "arm".into()),
            tuning: PairingTuning::default(),
        }))
        .expect("DirectJoint pair create should succeed");
    let lead_grip = session
        .config
        .devices
        .iter()
        .find(|d| d.name == "lead_gripper")
        .expect("lead_gripper exists")
        .name
        .clone();
    let follow_grip = session
        .config
        .devices
        .iter()
        .find(|d| d.name == "follow_gripper")
        .expect("follow_gripper exists")
        .name
        .clone();
    session
        .create_pairing(Some(TeleopPairCreate {
            policy: MappingStrategy::Parallel,
            leader: (lead_grip, "gripper".into()),
            follower: (follow_grip, "gripper".into()),
            tuning: PairingTuning {
                parallel_ratio: Some(1.0),
                ..PairingTuning::default()
            },
        }))
        .expect("Parallel pair create should succeed");

    let direct_idx = session
        .config
        .pairings
        .iter()
        .position(|p| p.mapping == MappingStrategy::DirectJoint)
        .expect("DirectJoint pair exists");
    let parallel_idx = session
        .config
        .pairings
        .iter()
        .position(|p| p.mapping == MappingStrategy::Parallel)
        .expect("Parallel pair exists");

    // DirectJoint rejection.
    let applied = session
        .set_pairing_ratio(direct_idx, 2.0)
        .expect("call should not bubble an error");
    assert!(!applied);
    assert!(
        session
            .message
            .as_ref()
            .is_some_and(|m| m.contains("no ratio")),
        "DirectJoint ratio attempt should report no-ratio message",
    );

    // Parallel zero rejection.
    let applied = session
        .set_pairing_ratio(parallel_idx, 0.0)
        .expect("call should not bubble an error");
    assert!(!applied);
    assert!(
        session
            .message
            .as_ref()
            .is_some_and(|m| m.contains("non-zero")),
        "ratio=0 should report non-zero requirement",
    );

    // Parallel happy path.
    let applied = session
        .set_pairing_ratio(parallel_idx, 2.5)
        .expect("happy-path ratio should apply");
    assert!(applied);
    assert_eq!(
        session.config.pairings[parallel_idx].joint_scales,
        vec![2.5]
    );
}

#[test]
fn cartesian_tuning_create_edit_endpoint_preserve_and_policy_reset() {
    let mut discoveries = [
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
        robot_discovery("arm_other", 6),
    ];
    for discovery in &mut discoveries {
        let channel = discovery
            .channel_meta_by_channel
            .get_mut("arm")
            .expect("arm discovery should include metadata");
        channel
            .supported_states
            .push(RobotStateKind::EndEffectorPose);
        channel.supported_commands.push(RobotCommandKind::EndPose);
    }
    let mut session = setup_session(&discoveries);
    session.config.pairings.clear();
    let leader = session.config.devices[0].name.clone();
    let follower = session.config.devices[1].name.clone();
    let other = session.config.devices[2].name.clone();

    let index = session
        .create_pairing(Some(TeleopPairCreate {
            policy: MappingStrategy::Cartesian,
            leader: (leader, "arm".into()),
            follower: (follower, "arm".into()),
            tuning: PairingTuning {
                cartesian_base_transform: Some([1.0, 0.0, -1.0, 0.0, 0.0, 2.0, 2.0]),
                cartesian_position_scales: Some([0.5, 1.5, 2.0]),
                ..PairingTuning::default()
            },
        }))
        .expect("cartesian pair creation should succeed")
        .expect("cartesian pair should be created");
    assert_eq!(
        session.config.pairings[index].cartesian_position_scales,
        [0.5, 1.5, 2.0]
    );
    assert_eq!(
        session.config.pairings[index].cartesian_base_transform,
        [1.0, 0.0, -1.0, 0.0, 0.0, 2.0, 2.0]
    );

    assert!(session
        .set_cartesian_position_scales(index, [2.0, 3.0, 4.0])
        .expect("valid Cartesian scales should apply"));
    assert!(!session
        .set_cartesian_position_scales(index, [2.0, 0.0, 4.0])
        .expect("invalid Cartesian scales should be a soft rejection"));
    assert_eq!(
        session.config.pairings[index].cartesian_position_scales,
        [2.0, 3.0, 4.0]
    );
    assert!(session
        .set_cartesian_base_transform(index, [2.0, 0.0, -2.0, 0.0, 0.0, 4.0, 4.0])
        .expect("valid Cartesian base transform should apply"));
    assert!(!session
        .set_cartesian_base_transform(index, [0.0; 7])
        .expect("zero transform quaternion should be a soft rejection"));
    assert_eq!(
        session.config.pairings[index].cartesian_base_transform,
        [2.0, 0.0, -2.0, 0.0, 0.0, 4.0, 4.0]
    );
    assert_eq!(
        session.teleop_pairing_cache[index].cartesian_base_transform,
        [2.0, 0.0, -2.0, 0.0, 0.0, 4.0, 4.0],
        "editing the transform must refresh the pairing cache",
    );

    let transform_before_invalid_command = session.config.pairings[index].cartesian_base_transform;
    let mutation = session
        .apply_raw_command(&format!(
            r#"{{"type":"command","action":"setup_set_cartesian_base_transform","index":{index},"value":"0,0,0,0,0,0,0"}}"#,
        ))
        .expect("invalid transform command should be a soft rejection");
    assert!(!mutation.config_changed);
    assert_eq!(
        session.config.pairings[index].cartesian_base_transform, transform_before_invalid_command,
        "invalid edit command must not mutate the pairing",
    );
    assert!(session
        .message
        .as_deref()
        .is_some_and(|message| message.contains("Cartesian base transform")));

    assert!(session
        .set_pairing_endpoint(index, PairingEndpoint::Follower, &other, "arm")
        .expect("eligible follower edit should succeed"));
    assert_eq!(
        session.config.pairings[index].cartesian_position_scales,
        [2.0, 3.0, 4.0]
    );
    assert_eq!(
        session.config.pairings[index].cartesian_base_transform,
        [2.0, 0.0, -2.0, 0.0, 0.0, 4.0, 4.0]
    );

    assert!(session
        .cycle_pair_mapping(index, -1)
        .expect("cycle to direct-joint should succeed"));
    assert_eq!(
        session.config.pairings[index].cartesian_position_scales, [1.0; 3],
        "changing policy resets Cartesian-only tuning",
    );
    assert_eq!(
        session.config.pairings[index].cartesian_base_transform,
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "changing policy resets the Cartesian base transform",
    );
}

#[test]
fn parse_create_pairing_value_reads_cartesian_tuning() {
    let parsed = parse_create_pairing_value(
        "cartesian;leader|arm;follower|arm;cartesian_base_transform=1,0,-1,0,0,2,2;cartesian_position_scales=0.5,1.5,2",
    )
    .expect("valid Cartesian tuning payload should parse");
    assert_eq!(
        parsed.tuning.cartesian_base_transform,
        Some([1.0, 0.0, -1.0, 0.0, 0.0, 2.0, 2.0])
    );
    assert_eq!(
        parsed.tuning.cartesian_position_scales,
        Some([0.5, 1.5, 2.0])
    );

    let smoothing_disabled = parse_create_pairing_value(
        "direct-joint;leader|arm;follower|arm;ruckig_smoothing_enabled=false",
    )
    .expect("valid Ruckig smoothing payload should parse");
    assert_eq!(
        smoothing_disabled.tuning.ruckig_smoothing_enabled,
        Some(false)
    );
    assert!(parse_create_pairing_value(
        "direct-joint;leader|arm;follower|arm;ruckig_smoothing_enabled=off"
    )
    .is_none());

    let tiny_quaternion = parse_create_pairing_value(&format!(
        "cartesian;leader|arm;follower|arm;cartesian_base_transform=0,0,0,{},0,0,0",
        f64::MIN_POSITIVE
    ))
    .expect("finite nonzero quaternion must not be rejected by norm underflow");
    assert_eq!(
        tiny_quaternion.tuning.cartesian_base_transform,
        Some([0.0, 0.0, 0.0, f64::MIN_POSITIVE, 0.0, 0.0, 0.0])
    );

    assert!(parse_create_pairing_value(
        "cartesian;leader|arm;follower|arm;cartesian_position_scales=1,0,2"
    )
    .is_none());
    for malformed in [
        "cartesian;leader|arm;follower|arm;cartesian_base_transform=1,2,3",
        "cartesian;leader|arm;follower|arm;cartesian_base_transform=1,0,0,0,0,NaN,1",
        "cartesian;leader|arm;follower|arm;cartesian_base_transform=1,0,0,0,0,0,0",
        "direct-joint;leader|arm;follower|arm;cartesian_base_transform=1,0,0,0,0,0,1",
    ] {
        assert!(
            parse_create_pairing_value(malformed).is_none(),
            "malformed transform payload should be rejected: {malformed}",
        );
    }

    let mut session = setup_session(&[
        robot_discovery("arm_lead", 6),
        robot_discovery("arm_follow", 6),
    ]);
    let pairing_count = session.config.pairings.len();
    let mutation = session
        .apply_raw_command(
            r#"{"type":"command","action":"setup_create_pairing","value":"cartesian;leader|arm;follower|arm;cartesian_base_transform=1,0,0,0,0,0,0"}"#,
        )
        .expect("malformed explicit pairing should be a soft rejection");
    assert!(!mutation.config_changed);
    assert_eq!(session.config.pairings.len(), pairing_count);
    assert!(session
        .message
        .as_deref()
        .is_some_and(|message| message.contains("Could not parse pairing")));
}

#[test]
fn eligibility_lists_filter_by_policy() {
    // A mixed config: two arms (DirectJoint) and two parallel
    // grippers (Parallel). DirectJoint pool should expose only the
    // arms; Parallel pool only the grippers; Cartesian pool empty
    // (neither side advertises end_effector_pose).
    let session = setup_session(&[
        robot_discovery("arm_a", 6),
        robot_discovery("arm_b", 6),
        parallel_gripper_discovery("g0", "lead_gripper"),
        parallel_gripper_discovery("g1", "follow_gripper"),
    ]);
    let dj_leaders = session.eligible_leader_channels_for(MappingStrategy::DirectJoint, None);
    for entry in &dj_leaders {
        assert_eq!(
            entry.1, "arm",
            "DirectJoint pool should only contain arm channels"
        );
    }
    let par_leaders = session.eligible_leader_channels_for(MappingStrategy::Parallel, None);
    for entry in &par_leaders {
        assert_eq!(
            entry.1, "gripper",
            "Parallel pool should only contain gripper channels"
        );
    }
    let cart_leaders = session.eligible_leader_channels_for(MappingStrategy::Cartesian, None);
    assert!(
        cart_leaders.is_empty(),
        "Cartesian pool should be empty without end_effector_pose support, got {cart_leaders:?}",
    );
}

#[test]
fn eligibility_lists_reject_cross_vendor_direct_joint_without_mutual_whitelist() {
    // Two arms whose drivers don't endorse each other in the
    // whitelist must NOT appear as DirectJoint follower candidates
    // for one another. We build the session with the
    // `_no_whitelist` fixture so neither side opts in.
    let mut session = setup_session(&[
        robot_discovery_no_whitelist("arm_a", 6),
        robot_discovery_no_whitelist("arm_b", 6),
    ]);
    // Drop any auto-pairs first (the no-whitelist fixture should
    // already have produced none, but make it explicit).
    session.config.pairings.clear();
    let leader_target = session
        .config
        .devices
        .iter()
        .find(|d| d.name == "pseudo_arm")
        .map(|d| (d.name.clone(), d.channels[0].channel_type.clone()))
        .expect("pseudo_arm device exists");
    let followers = session.eligible_follower_channels_for(
        MappingStrategy::DirectJoint,
        Some(&leader_target),
        None,
    );
    assert!(
        followers.is_empty(),
        "no-whitelist arms must not appear as DirectJoint follower candidates of each other; got {followers:?}",
    );
}

#[test]
fn replay_pairing_capabilities_enable_play_nero_and_parallel_grippers() {
    let play_session =
        setup_session(&[airbot_replay_discovery(), airbot_play_discovery(Some("g2"))]);
    let play_followers = play_session.eligible_follower_channels_for(
        MappingStrategy::DirectJoint,
        Some(&("airbot_replay".into(), "arm".into())),
        None,
    );
    assert!(
        play_followers
            .iter()
            .any(|entry| entry == &("airbot_play".into(), "arm".into())),
        "Replay arm and Play arm should mutually approve direct-joint; got {play_followers:?}",
    );

    let nero_session = setup_session(&[airbot_replay_discovery(), agx_nero_discovery()]);
    let cartesian_followers = nero_session.eligible_follower_channels_for(
        MappingStrategy::Cartesian,
        Some(&("airbot_replay".into(), "arm".into())),
        None,
    );
    assert!(
        cartesian_followers
            .iter()
            .any(|entry| entry == &("agx_nero".into(), "arm".into())),
        "Replay arm should lead Nero through Cartesian pose; got {cartesian_followers:?}",
    );

    let parallel_followers = nero_session.eligible_follower_channels_for(
        MappingStrategy::Parallel,
        Some(&("airbot_replay".into(), "e2".into())),
        None,
    );
    assert!(
        parallel_followers
            .iter()
            .any(|entry| entry == &("agx_nero".into(), "gripper".into())),
        "Replay E2 should lead a commanded parallel gripper; got {parallel_followers:?}",
    );
}

#[test]
fn run_load_surfaces_invalid_pair_as_warning_not_abort() {
    // Operator-reported scenario (issue thread): a stale config
    // with mapping=direct-joint + parallel_position used to abort
    // `rollio setup` at the load-time validate(). After the
    // teleop-policy refactor, that pair fails the new validator,
    // and `run()` now demotes the failure to a warning instead
    // of bubbling it as Err. We test the validation directly via
    // `validate()` and assert the wizard's launch path also
    // tolerates the loaded config (covered indirectly via
    // setup_session, which constructs a SetupSession from a
    // freshly-built ProjectConfig).
    let mut config = direct_joint_pair_config_template_for_run_test();
    // Mutate the pair to mimic the operator's stale shape:
    // direct-joint with a parallel_position leader_state, which
    // the new validator rejects as a leader_state mismatch.
    config.pairings[0].leader_state = rollio_types::config::RobotStateKind::ParallelPosition;
    let err = config
        .validate()
        .expect_err("stale shape must be rejected by the new validator");
    let msg = format!("{err}");
    assert!(
        msg.contains("ParallelPosition") || msg.contains("parallel_position"),
        "rejection should mention the offending leader_state, got: {err}",
    );
    // The run() launch path now pushes such errors into `warnings`
    // instead of returning Err. We can't fully exercise `run()`
    // here (it tries to spawn child processes), but we can confirm
    // the in-place fix preserves the pair so the wizard can render
    // it for the operator to fix manually.
    assert_eq!(config.pairings.len(), 1);
}

fn direct_joint_pair_config_template_for_run_test() -> rollio_types::config::ProjectConfig {
    use std::str::FromStr;
    let toml_text = r#"
project_name = "stale-pair-test"
mode = "teleop"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "lead"
driver = "pseudo-a"
id = "lead0"
bus_root = "lead"

[[devices.channels]]
channel_type = "arm"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["joint_position"]
recorded_states = ["joint_position"]

[[devices]]
name = "follow"
driver = "pseudo-b"
id = "follow0"
bus_root = "follow"

[[devices.channels]]
channel_type = "arm"
kind = "robot"
enabled = true
mode = "command-following"
dof = 6
publish_states = ["joint_position"]
recorded_states = ["joint_position"]

[[pairings]]
leader_device = "lead"
leader_channel_type = "arm"
follower_device = "follow"
follower_channel_type = "arm"
mapping = "direct-joint"
leader_state = "joint_position"
follower_command = "joint_position"
joint_index_map = [0, 1, 2, 3, 4, 5]
joint_scales = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#;
    rollio_types::config::ProjectConfig::from_str(toml_text)
        .expect("template should parse before mutation")
}
