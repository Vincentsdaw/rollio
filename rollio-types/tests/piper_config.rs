use rollio_types::config::{ProjectConfig, RobotStateKind};

#[test]
fn piper_read_only_project_uses_generic_device_schema() {
    let config: ProjectConfig = include_str!("../../config/piper-read-only.toml")
        .parse()
        .expect("PiPER project config parses and validates");
    assert_eq!(config.devices.len(), 1);
    let device = &config.devices[0];
    assert_eq!(device.driver, "piper");
    assert_eq!(device.executable.as_deref(), Some("rollio-device-piper"));
    assert_eq!(device.channels.len(), 2);
    assert_eq!(device.channels[0].dof, Some(6));
    assert_eq!(device.channels[1].dof, Some(1));
    assert_eq!(
        device.channels[0].publish_states,
        vec![RobotStateKind::JointPosition]
    );
    assert_eq!(
        device.channels[1].publish_states,
        vec![RobotStateKind::ParallelPosition]
    );
}

#[test]
fn piper_xrobot_group_routes_match_device_endpoints() {
    let config: ProjectConfig = include_str!("../../config/xrobot-piper.toml")
        .parse()
        .expect("PiPER teleop project parses and validates");
    let groups = config.teleop_control_group_runtime_configs_v2();
    assert_eq!(groups.len(), 1);
    assert!(groups[0].toggle_disabled_following);
    assert_eq!(groups[0].members.len(), 2);
    let routes = config.teleop_runtime_configs_v2();
    assert_eq!(routes.len(), 2);
    assert!(routes[0].cartesian_relative);
    assert_eq!(
        routes[0].follower_command_topic,
        "piper/arm/commands/end_pose"
    );
    assert_eq!(
        routes[1].follower_command_topic,
        "piper/gripper/commands/parallel_position"
    );
    assert!(routes
        .iter()
        .all(|route| !route.ruckig_smoothing_enabled && route.control_rate_hz == 200.0));
}

#[test]
fn dual_piper_uses_one_episode_controller_and_independent_hand_routes() {
    let text = include_str!("../../config/xrobot-piper-dual.toml");
    let project: ProjectConfig = text.parse().unwrap();
    let groups = project.teleop_control_group_runtime_configs_v2();
    assert_eq!(groups.len(), 1);
    let group = &groups[0];
    assert_eq!(group.members.len(), 4);
    assert_eq!(group.routes.len(), 4);
    assert_eq!(
        group.episode_controller_input_topic,
        "xrobot/left_controller/states/input"
    );
    assert_eq!(
        group.mode_controller_input_topic,
        "xrobot/right_controller/states/input"
    );
    let config = project.assembler_runtime_config_v2(text.into());
    config.validate().unwrap();
    assert_eq!(config.observations.len(), 6);
    assert_eq!(config.actions.len(), 10);
    for (index, side) in ["left", "right"].iter().enumerate() {
        let root = format!("piper_{side}");
        for route in &group.routes[2 * index..2 * index + 2] {
            assert_eq!(
                route.controller_input_topic,
                format!("xrobot/{side}_controller/states/input")
            );
        }
        assert_eq!(
            config.actions[5 * index + 1].command_topic,
            format!("{root}/arm/actions/joint_position_sent")
        );
        assert_eq!(
            config.actions[5 * index + 3].command_topic,
            format!("{root}/gripper/actions/parallel_position_sent")
        );
        let gripper = &config.actions[5 * index + 4];
        assert_eq!(
            gripper.command_topic,
            format!("{root}/gripper/actions/parallel_width_and_enable")
        );
        assert_eq!(gripper.value_len, 2);
        assert!(gripper.training);
    }
}

#[test]
fn two_motion_drivers_cannot_share_one_piper_can_bus() {
    let text = include_str!("../../config/xrobot-piper-dual.toml").replace("can1", "can0");
    assert!(text
        .parse::<ProjectConfig>()
        .unwrap_err()
        .to_string()
        .contains("multiple motion-enabled PiPER"));
}

#[test]
fn collection_profiles_use_generic_actions_and_rgb_camera_channels() {
    for (text, width, camera_count) in [
        (include_str!("../../config/xrobot-piper.toml"), 8, 0),
        (include_str!("../../config/xrobot-piper-dual.toml"), 16, 3),
        (include_str!("../../config/xrobot-nero.toml"), 8, 2),
    ] {
        let project: ProjectConfig = text.parse().unwrap();
        let runtime = project.assembler_runtime_config_v2(text.into());
        runtime.validate().unwrap();
        assert_eq!(
            runtime
                .actions
                .iter()
                .filter(|a| a.training)
                .map(|a| a.value_len)
                .sum::<u32>(),
            width
        );
        assert_eq!(runtime.cameras.len(), camera_count);
        assert!(runtime
            .cameras
            .iter()
            .all(|c| c.channel_id.ends_with("/color")
                && c.width == 640
                && c.height == 480
                && c.fps == 30));
        assert!(runtime.actions.iter().any(|a| a.retain_previous_sample));
        assert!(runtime
            .actions
            .iter()
            .filter(|a| a.command_kind == rollio_types::config::RobotCommandKind::EndPose)
            .all(|a| !a.training));
    }
    // The original Nero reference retains its existing recording semantics.
    let text = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let project: ProjectConfig = text.parse().unwrap();
    let runtime = project.assembler_runtime_config_v2(text.into());
    assert!(runtime.actions.iter().all(|a| a.training));
    assert!(runtime
        .actions
        .iter()
        .any(|a| a.record_name() == "joint_position_ik"));
}

#[test]
fn explicit_recording_overrides_legacy_without_duplicate_streams() {
    let text = include_str!("../../config/xrobot-piper.toml");
    let project: ProjectConfig = text.parse().unwrap();
    let runtime = project.assembler_runtime_config_v2(text.into());
    assert_eq!(runtime.actions.len(), 5);
    // Selection no longer depends on the specific spelling of the action topic.
    let renamed = text.replace("joint_position_target", "custom_target");
    let project: ProjectConfig = renamed.parse().unwrap();
    let runtime = project.assembler_runtime_config_v2(renamed.clone());
    assert!(runtime
        .actions
        .iter()
        .any(|a| a.record_name() == "custom_target" && a.training && a.retain_previous_sample));
    let bad = text.replace("name = \"end_pose\"", "name = \"wrong\"");
    assert!(bad.parse::<ProjectConfig>().is_err());
    assert!(text
        .replace("value_len = 2", "value_len = 3")
        .parse::<ProjectConfig>()
        .is_err());
}

#[test]
fn old_piper_projects_keep_sent_action_training_selection() {
    let mut raw: toml::Value = include_str!("../../config/xrobot-piper-dual.toml")
        .parse()
        .unwrap();
    for pairing in raw["pairings"].as_array_mut().unwrap() {
        pairing.as_table_mut().unwrap().remove("record_actions");
    }
    let text = toml::to_string(&raw).unwrap();
    let project: ProjectConfig = text.parse().unwrap();
    let config = project.assembler_runtime_config_v2(text);
    assert_eq!(
        config
            .actions
            .iter()
            .filter(|a| a.training)
            .map(|a| a.value_len)
            .sum::<u32>(),
        14
    );
    assert!(config
        .actions
        .iter()
        .filter(|a| a.command_kind == rollio_types::config::RobotCommandKind::EndPose)
        .all(|a| !a.training));
    assert!(config.actions.iter().any(|a| a.retain_previous_sample));
}
