use rollio_types::config::*;
use rollio_types::messages::PixelFormat;
use rollio_types::schema::build_config_schema;
use std::str::FromStr;

#[test]
fn airbot_replay_example_configs_parse_and_validate() {
    for (name, text) in [
        (
            "Replay to Play",
            include_str!("../../config/airbot-replay-to-play.toml"),
        ),
        (
            "Replay to Nero",
            include_str!("../../config/airbot-replay-to-nero.toml"),
        ),
        (
            "Replay E2 to Nero gripper",
            include_str!("../../config/airbot-replay-e2-to-nero-gripper.toml"),
        ),
    ] {
        ProjectConfig::from_str(text)
            .unwrap_or_else(|error| panic!("{name} example should validate: {error}"));
    }
}

#[test]
fn xrobot_nero_collection_records_cartesian_and_ik_joint_actions() {
    let text = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let config = ProjectConfig::from_str(text).expect("collection config should validate");
    let assembler = config.assembler_runtime_config_v2(text.to_string());
    assembler
        .validate()
        .expect("collection assembler runtime should validate");

    let end_pose = assembler
        .actions
        .iter()
        .find(|action| action.channel_id == "nero/arm" && action.record_name() == "end_pose")
        .expect("original Cartesian action should remain recorded");
    assert_eq!(end_pose.command_kind, RobotCommandKind::EndPose);
    assert_eq!(end_pose.command_topic, "nero/arm/commands/end_pose");

    let ik = assembler
        .actions
        .iter()
        .find(|action| {
            action.channel_id == "nero/arm" && action.record_name() == "joint_position_ik"
        })
        .expect("derived IK joint action should be recorded");
    assert_eq!(ik.command_kind, RobotCommandKind::JointPosition);
    assert_eq!(ik.command_topic, "nero/arm/actions/joint_position_ik");
    assert_eq!(ik.value_len, 7);

    let schema = build_config_schema();
    let field = schema
        .sections
        .iter()
        .find(|section| section.name == "pairings")
        .and_then(|section| {
            section
                .fields
                .iter()
                .find(|field| field.name == "record_ik_joint_action")
        })
        .expect("pairings schema should expose the IK action recording opt-in");
    assert_eq!(field.type_name, "boolean");
    assert_eq!(field.default, Some(toml::Value::Boolean(false)));
}

#[test]
fn parse_example_project_config() {
    let toml_text = include_str!("../../config/config.example.toml");
    let config = ProjectConfig::from_str(toml_text).expect("config.example.toml should parse");
    assert_eq!(config.project_name, "default");
    assert_eq!(config.mode, CollectionMode::Teleop);
    assert_eq!(config.devices.len(), 4);
    assert_eq!(config.pairings.len(), 1);
    assert_eq!(config.episode.fps, 30);
    assert_eq!(config.episode.format, EpisodeFormat::LeRobotV2_1);
    // Per-channel record config: first camera channel should have H264 video codec
    let first_cam = config.devices[0]
        .channels
        .iter()
        .find(|c| c.kind == DeviceType::Camera)
        .expect("should have a camera channel");
    let record_cfg = first_cam
        .record
        .as_ref()
        .map(|r| r.resolve())
        .unwrap_or_default();
    assert_eq!(record_cfg.video_codec, EncoderCodec::H264);
    assert_eq!(record_cfg.depth_codec, EncoderCodec::Rvl);
    assert_eq!(config.storage.queue_size, 32);
    assert_eq!(config.visualizer.port, 19090);
    assert_eq!(config.controller.shutdown_timeout_ms, 3000);
    assert_eq!(
        config.ui_runtime_config().preview_websocket_url.as_deref(),
        Some("ws://127.0.0.1:19090")
    );
    assert!(
        config.ui_runtime_config().control_websocket_url.is_none(),
        "control_websocket_url is filled in by the controller at runtime"
    );

    let cameras = config.resolved_camera_channels();
    assert_eq!(cameras.len(), 2);
    assert_eq!(cameras[0].channel_id, "camera_top/color");
    assert_eq!(cameras[0].frame_topic, "camera_top/color/frames");
    assert_eq!(cameras[0].pixel_format, PixelFormat::H264AnnexB);

    let robots = config.resolved_robot_channels();
    assert_eq!(robots.len(), 2);
    assert_eq!(robots[0].channel_id, "leader_arm/arm");
    assert_eq!(
        robots[0].state_topics[0].1,
        "leader_arm/arm/states/joint_position"
    );

    let encoder_configs = config.encoder_runtime_configs_v2();
    // Each preview-enabled camera produces both a recording-role and
    // a preview-role encoder runtime; 2 cameras * 2 roles = 4 configs.
    assert_eq!(encoder_configs.len(), 4);
    let recording = encoder_configs
        .iter()
        .filter(|cfg| cfg.role == EncoderRole::Recording)
        .collect::<Vec<_>>();
    let preview = encoder_configs
        .iter()
        .filter(|cfg| cfg.role == EncoderRole::Preview)
        .collect::<Vec<_>>();
    assert_eq!(recording.len(), 2);
    assert_eq!(preview.len(), 2);
    assert_eq!(recording[0].channel_id, "camera_top/color");
    assert_eq!(recording[0].frame_topic, "camera_top/color/frames");
    assert!(recording[0].recording.is_some());
    assert!(preview[0].preview.is_some());

    let teleop_configs = config.teleop_runtime_configs_v2();
    assert_eq!(teleop_configs.len(), 1);
    assert_eq!(
        teleop_configs[0].leader_state_topic,
        "leader_arm/arm/states/joint_position"
    );
    assert_eq!(
        teleop_configs[0].follower_command_topic,
        "follower_arm/arm/commands/joint_position"
    );
    // The follower publishes joint_position state, so the controller must
    // have wired the optional follower-state fields so the teleop router can
    // seed ruckig from the follower's current pose and bound how far the
    // command leads the live follower.
    assert_eq!(
        teleop_configs[0].follower_state_kind,
        Some(RobotStateKind::JointPosition)
    );
    assert_eq!(
        teleop_configs[0].follower_state_topic.as_deref(),
        Some("follower_arm/arm/states/joint_position"),
    );
    assert_eq!(teleop_configs[0].follower_mode_info_topic.as_deref(), None,);
    // No per-pairing router_loop_hz, so the router loop rate falls back to
    // the follower channel's control_frequency_hz (60 Hz in the example).
    assert_eq!(teleop_configs[0].control_rate_hz, 60.0);

    let assembler_runtime = config.assembler_runtime_config_v2(toml_text.to_string());
    assert_eq!(assembler_runtime.cameras.len(), 2);
    assert_eq!(assembler_runtime.observations.len(), 6);
    assert_eq!(assembler_runtime.actions.len(), 1);
    assert_eq!(assembler_runtime.staging_slots, 4);

    let storage_runtime = config.storage_runtime_config();
    // config.example.toml uses format = "lerobot-v2.1" + backend = "local",
    // which dispatches to the merging lerobot-specific storage binary.
    assert_eq!(storage_runtime.process_id, "storage-local-lerobot");
    assert_eq!(storage_runtime.queue_size, 32);
    assert_eq!(storage_runtime.state_id.as_deref(), Some("default"));
}

#[test]
fn pose_robot_state_publishes_pose_topic() {
    let config = ProjectConfig::from_str(
        r#"
project_name = "controller-pose"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "xrobot"
driver = "xrobot"
id = "local"
bus_root = "xrobot"

[[devices.channels]]
channel_type = "right_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose"]
recorded_states = ["pose"]

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#,
    )
    .expect("pose controller config should parse");

    let channels = config.resolved_robot_channels();
    assert_eq!(channels.len(), 1);
    assert_eq!(
        channels[0].state_topics,
        vec![(
            RobotStateKind::Pose,
            "xrobot/right_controller/states/pose".to_string(),
        )],
    );
}

#[test]
fn controller_input_state_publishes_input_topic() {
    let config = ProjectConfig::from_str(
        r#"
project_name = "controller-input"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "xrobot"
driver = "xrobot"
id = "local"
bus_root = "xrobot"

[[devices.channels]]
channel_type = "right_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["input"]
recorded_states = ["input"]

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#,
    )
    .expect("controller input config should parse");

    assert_eq!(
        config.resolved_robot_channels()[0].state_topics,
        vec![(
            RobotStateKind::ControllerInput,
            "xrobot/right_controller/states/input".to_string(),
        )],
    );
}

#[test]
fn explicit_empty_recorded_states_excludes_pose_from_assembler() {
    let config = ProjectConfig::from_str(
        r#"
project_name = "controller-pose-live-only"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "xrobot"
driver = "xrobot"
id = "local"
bus_root = "xrobot"

[[devices.channels]]
channel_type = "right_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose"]
recorded_states = []

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#,
    )
    .expect("live-only pose controller config should parse");

    assert_eq!(
        config.resolved_robot_channels()[0].state_topics,
        vec![(
            RobotStateKind::Pose,
            "xrobot/right_controller/states/pose".to_string(),
        )],
    );
    assert!(
        config
            .assembler_runtime_config_v2("project_name = 'test'".to_string())
            .observations
            .is_empty(),
        "explicit empty recorded_states must not fall back to publish_states",
    );
}

#[test]
fn controller_control_group_derives_private_routes_without_recording_input() {
    let config = ProjectConfig::from_str(
        r#"
project_name = "xrobot-nero"
mode = "teleop"

[episode]
format = "mcap"
fps = 30

[[devices]]
name = "xrobot"
driver = "xrobot"
id = "local"
bus_root = "xrobot"

[[devices.channels]]
channel_type = "left_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose", "input"]
recorded_states = []

[[devices.channels]]
channel_type = "right_controller"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["pose", "input"]
recorded_states = []

[[devices]]
name = "nero"
driver = "agx-nero"
id = "can0"
bus_root = "nero"

[[devices.channels]]
channel_type = "arm"
kind = "robot"
enabled = true
mode = "command-following"
dof = 7
publish_states = ["end_effector_pose"]

[[devices.channels]]
channel_type = "gripper"
kind = "robot"
enabled = true
mode = "command-following"
dof = 1
publish_states = ["parallel_position"]

[[control_groups]]
id = "xrobot_nero"
mode_controller = { device = "xrobot", channel_type = "right_controller" }
episode_controller = { device = "xrobot", channel_type = "left_controller" }
members = [
  { device = "nero", channel_type = "arm", disabled_settle_ms = 3000 },
  { device = "nero", channel_type = "gripper" },
]

[[pairings]]
leader_device = "xrobot"
leader_channel_type = "right_controller"
follower_device = "nero"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "pose"
leader_input = "grip"
control_group = "xrobot_nero"
grip_threshold = 0.7
follower_command = "end_pose"
cartesian_relative = true
ruckig_smoothing_enabled = false
relative_hold_timeout_ms = 30
relative_fault_timeout_ms = 100

[[pairings]]
leader_device = "xrobot"
leader_channel_type = "right_controller"
follower_device = "nero"
follower_channel_type = "gripper"
mapping = "parallel"
leader_state = "pose"
leader_input = "trigger"
control_group = "xrobot_nero"
trigger_max_width_m = 0.07
follower_command = "parallel_position"
joint_scales = [1.0]

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#,
    )
    .expect("controller group config should parse");

    assert!(
        !config
            .assembler_runtime_config_v2("project_name = 'test'".to_string())
            .observations
            .iter()
            .any(|observation| observation.state_topic.starts_with("xrobot/")),
        "explicit empty recorded_states keeps controller topics live-only",
    );

    let groups = config.teleop_control_group_runtime_configs_v2();
    assert_eq!(groups.len(), 1);
    assert_eq!(groups[0].permit_topic, "teleop/xrobot_nero/permit");
    assert_eq!(groups[0].routes.len(), 2);
    assert_eq!(
        groups[0].routes[0].controller_input_topic,
        "xrobot/right_controller/states/input"
    );

    let routes = config.teleop_runtime_configs_v2();
    assert_eq!(routes.len(), 2);
    let arm = routes
        .iter()
        .find(|route| route.follower_channel_id == "nero/arm")
        .expect("arm route should exist");
    assert_eq!(arm.leader_state_kind, RobotStateKind::Pose);
    assert_eq!(
        arm.leader_gate_topic.as_deref(),
        Some("teleop/xrobot_nero/routes/nero-arm/gate")
    );
    assert_eq!(arm.control_group_id.as_deref(), Some("xrobot_nero"));

    let gripper = routes
        .iter()
        .find(|route| route.follower_channel_id == "nero/gripper")
        .expect("gripper route should exist");
    assert_eq!(gripper.leader_state_kind, RobotStateKind::ParallelPosition);
    assert_eq!(
        gripper.leader_state_topic,
        "teleop/xrobot_nero/routes/nero-gripper/parallel_position"
    );
    assert_eq!(
        gripper.group_permit_topic.as_deref(),
        Some("teleop/xrobot_nero/permit")
    );
    for route in &routes {
        route
            .validate()
            .expect("derived controller route should satisfy runtime contract");
    }
}

#[test]
fn pairing_velocity_filter_defaults_and_propagates() {
    let toml_text = include_str!("../../config/config.example.toml");
    let mut config = ProjectConfig::from_str(toml_text).expect("example should parse");

    // No knobs set -> runtime config uses the auto/default filter.
    let default_runtime = config.teleop_runtime_configs_v2();
    assert_eq!(default_runtime[0].velocity_filter.time_constant_ms, None);
    assert_eq!(
        default_runtime[0].velocity_filter.floor_ms,
        DEFAULT_VELOCITY_FILTER_FLOOR_MS,
    );

    // Operator knobs flow through to the runtime config the router consumes.
    config.pairings[0].velocity_filter_tau_ms = Some(30.0);
    config.pairings[0].velocity_filter_floor_ms = Some(40.0);
    let runtime = config.teleop_runtime_configs_v2();
    assert_eq!(runtime[0].velocity_filter.time_constant_ms, Some(30.0));
    assert_eq!(runtime[0].velocity_filter.floor_ms, 40.0);

    // Non-positive values are rejected by validation.
    config.pairings[0].velocity_filter_tau_ms = Some(0.0);
    let err = config
        .validate()
        .expect_err("non-positive velocity_filter_tau_ms must be rejected");
    assert!(
        format!("{err}").contains("velocity_filter_tau_ms"),
        "rejection should mention the field, got: {err}",
    );
}

#[test]
fn pairing_velocity_filter_parses_from_toml() {
    let pairing: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
leader_state = "joint_position"
follower_command = "joint_position"
velocity_filter_tau_ms = 25.0
velocity_filter_floor_ms = 60.0
"#,
    )
    .expect("pairing TOML should parse");
    assert_eq!(pairing.velocity_filter_tau_ms, Some(25.0));
    assert_eq!(pairing.velocity_filter_floor_ms, Some(60.0));

    // Omitting the knobs leaves them None (auto/default at runtime).
    let bare: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
leader_state = "joint_position"
follower_command = "joint_position"
"#,
    )
    .expect("bare pairing TOML should parse");
    assert_eq!(bare.velocity_filter_tau_ms, None);
    assert_eq!(bare.velocity_filter_floor_ms, None);
}

#[test]
fn cartesian_position_scales_default_and_parse_per_axis() {
    let identity: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
"#,
    )
    .expect("cartesian pairing without scales should parse");
    assert_eq!(identity.cartesian_position_scales, [1.0, 1.0, 1.0]);

    let scaled: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
cartesian_position_scales = [0.5, 1.5, 2.0]
"#,
    )
    .expect("per-axis cartesian scales should parse");
    assert_eq!(scaled.cartesian_position_scales, [0.5, 1.5, 2.0]);

    let identity_toml = toml::to_string(&identity).expect("identity pairing should serialize");
    assert!(!identity_toml.contains("cartesian_position_scales"));

    let wrong_length = toml::from_str::<ChannelPairingConfig>(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
cartesian_position_scales = [1.0, 2.0]
"#,
    );
    assert!(
        wrong_length.is_err(),
        "scale array must contain exactly 3 values"
    );
}

#[test]
fn cartesian_position_scales_validate_and_propagate() {
    let toml_text = include_str!("../../config/config.example.toml");
    let mut config = ProjectConfig::from_str(toml_text).expect("example should parse");

    let pairing = &mut config.pairings[0];
    pairing.mapping = MappingStrategy::Cartesian;
    pairing.leader_state = RobotStateKind::EndEffectorPose;
    pairing.follower_command = RobotCommandKind::EndPose;
    pairing.joint_index_map.clear();
    pairing.joint_scales.clear();
    pairing.cartesian_position_scales = [0.5, 1.5, 2.0];

    let leader_device = pairing.leader_device.clone();
    let leader_channel_type = pairing.leader_channel_type.clone();
    let leader = config
        .devices
        .iter_mut()
        .find(|device| device.name == leader_device)
        .and_then(|device| {
            device
                .channels
                .iter_mut()
                .find(|channel| channel.channel_type == leader_channel_type)
        })
        .expect("leader channel should exist");
    if !leader
        .publish_states
        .contains(&RobotStateKind::EndEffectorPose)
    {
        leader.publish_states.push(RobotStateKind::EndEffectorPose);
    }

    config
        .validate()
        .expect("positive cartesian scales should validate");
    let runtime = config.teleop_runtime_configs_v2();
    assert_eq!(runtime[0].cartesian_position_scales, [0.5, 1.5, 2.0]);

    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        config.pairings[0].cartesian_position_scales = [1.0, invalid, 1.0];
        let error = config
            .validate()
            .expect_err("non-positive or non-finite scale must be rejected");
        assert!(format!("{error}").contains("cartesian_position_scales"));
    }

    config.pairings[0].mapping = MappingStrategy::DirectJoint;
    config.pairings[0].leader_state = RobotStateKind::JointPosition;
    config.pairings[0].follower_command = RobotCommandKind::JointPosition;
    config.pairings[0].joint_index_map = (0..6).collect();
    config.pairings[0].joint_scales = vec![1.0; 6];
    config.pairings[0].cartesian_position_scales = [2.0, 1.0, 1.0];
    let error = config
        .validate()
        .expect_err("non-cartesian mapping must reject non-identity cartesian scales");
    assert!(format!("{error}").contains("only valid for cartesian mapping"));
}

#[test]
fn cartesian_relative_requires_group_grip_input() {
    let toml_text = include_str!("../../config/config.example.toml");
    let mut config = ProjectConfig::from_str(toml_text).expect("example should parse");
    let pairing = &mut config.pairings[0];
    pairing.mapping = MappingStrategy::Cartesian;
    pairing.leader_state = RobotStateKind::EndEffectorPose;
    pairing.follower_command = RobotCommandKind::EndPose;
    pairing.joint_index_map.clear();
    pairing.joint_scales.clear();
    pairing.cartesian_relative = true;
    pairing.ruckig_smoothing_enabled = false;

    let leader_device = pairing.leader_device.clone();
    let leader_channel_type = pairing.leader_channel_type.clone();
    let leader = config
        .devices
        .iter_mut()
        .find(|device| device.name == leader_device)
        .and_then(|device| {
            device
                .channels
                .iter_mut()
                .find(|channel| channel.channel_type == leader_channel_type)
        })
        .expect("leader channel should exist");
    if !leader
        .publish_states
        .contains(&RobotStateKind::EndEffectorPose)
    {
        leader.publish_states.push(RobotStateKind::EndEffectorPose);
    }

    let error = config
        .validate()
        .expect_err("relative teleop without a control-group Grip route must be rejected");
    assert!(format!("{error}").contains("cartesian_relative requires leader_input=grip"));

    config.pairings[0].leader_input = Some(ControllerInputKind::Grip);
    let error = config
        .validate()
        .expect_err("a Grip route without control_group must be rejected");
    assert!(format!("{error}").contains("controller-input pairing requires control_group"));
}

#[test]
fn cartesian_relative_runtime_requires_control_group() {
    let current = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let config = ProjectConfig::from_str(current).expect("current config should parse");
    let mut runtime = config
        .teleop_runtime_configs_v2()
        .into_iter()
        .find(|runtime| runtime.cartesian_relative)
        .expect("arm relative runtime");
    runtime.control_group_id = None;
    runtime.route_health_topic = None;

    let error = runtime
        .validate()
        .expect_err("relative runtime without a control group must be rejected");
    assert!(format!("{error}").contains("control_group_id"));
}

#[test]
fn cartesian_relative_runtime_rejects_ruckig_smoothing() {
    let current = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let config = ProjectConfig::from_str(current).expect("current config should parse");
    let mut runtime = config
        .teleop_runtime_configs_v2()
        .into_iter()
        .find(|runtime| runtime.cartesian_relative)
        .expect("arm relative runtime");
    runtime.ruckig_smoothing_enabled = true;

    let error = runtime
        .validate()
        .expect_err("relative runtime with ruckig smoothing must be rejected");
    assert!(format!("{error}").contains("ruckig_smoothing_enabled=false"));
}

#[test]
fn cartesian_relative_project_rejects_ruckig_smoothing() {
    let current = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let unsupported = current.replacen(
        "ruckig_smoothing_enabled = false",
        "ruckig_smoothing_enabled = true",
        1,
    );

    let error = ProjectConfig::from_str(&unsupported)
        .expect_err("relative project route with ruckig smoothing must be rejected");
    assert!(format!("{error}").contains("ruckig_smoothing_enabled=false"));
}

#[test]
fn removed_cartesian_relative_constraints_are_rejected_in_project_toml() {
    let current = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let legacy = current.replace(
        "cartesian_orientation_frame = \"base\"",
        "cartesian_orientation_frame = \"base\"\n\n[pairings.cartesian_relative_constraints]\nmax_translation_m = 0.20\norientation_enabled = true",
    );

    let error = ProjectConfig::from_str(&legacy)
        .expect_err("removed relative constraints must not be silently ignored");
    assert!(format!("{error}").contains("unknown field `cartesian_relative_constraints`"));
}

#[test]
fn removed_cartesian_relative_constraints_are_rejected_in_runtime_toml() {
    let current = include_str!("../../config/xrobot-nero-paxini-dual-rgb-collect.toml");
    let config = ProjectConfig::from_str(current).expect("current config should parse");
    let runtime = config
        .teleop_runtime_configs_v2()
        .into_iter()
        .find(|runtime| runtime.cartesian_relative)
        .expect("arm relative runtime");
    let mut legacy = toml::to_string(&runtime).expect("runtime should serialize");
    legacy.push_str(
        "\n[cartesian_relative_constraints]\nmax_translation_m = 0.20\norientation_enabled = true\n",
    );

    let error = TeleopRuntimeConfigV2::from_str(&legacy)
        .expect_err("removed runtime constraints must not be silently ignored");
    assert!(format!("{error}").contains("unknown field `cartesian_relative_constraints`"));
}

#[test]
fn cartesian_base_transform_defaults_parses_and_omits_identity() {
    let identity: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
"#,
    )
    .expect("Cartesian pairing without a base transform should parse");
    assert_eq!(
        identity.cartesian_base_transform,
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    );

    let transformed: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
cartesian_base_transform = [1.0, 2.0, 3.0, 0.0, 0.0, 2.0, 2.0]
"#,
    )
    .expect("explicit Cartesian base transform should parse");
    assert_eq!(
        transformed.cartesian_base_transform,
        [1.0, 2.0, 3.0, 0.0, 0.0, 2.0, 2.0]
    );

    let identity_toml = toml::to_string(&identity).expect("identity pairing should serialize");
    assert!(!identity_toml.contains("cartesian_base_transform"));
    let transformed_toml =
        toml::to_string(&transformed).expect("transformed pairing should serialize");
    assert!(transformed_toml.contains("cartesian_base_transform"));

    let wrong_length = toml::from_str::<ChannelPairingConfig>(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
mapping = "cartesian"
leader_state = "end_effector_pose"
follower_command = "end_pose"
cartesian_base_transform = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
"#,
    );
    assert!(
        wrong_length.is_err(),
        "transform must contain exactly 7 values"
    );
}

#[test]
fn cartesian_base_transform_validates_and_propagates() {
    let mut config = ProjectConfig::from_str(include_str!("../../config/config.example.toml"))
        .expect("example should parse");

    let pairing = &mut config.pairings[0];
    pairing.mapping = MappingStrategy::Cartesian;
    pairing.leader_state = RobotStateKind::EndEffectorPose;
    pairing.follower_command = RobotCommandKind::EndPose;
    pairing.joint_index_map.clear();
    pairing.joint_scales.clear();
    pairing.cartesian_base_transform = [1.0, 2.0, 3.0, 0.0, 0.0, 2.0, 2.0];

    let leader_device = pairing.leader_device.clone();
    let leader_channel_type = pairing.leader_channel_type.clone();
    let leader = config
        .devices
        .iter_mut()
        .find(|device| device.name == leader_device)
        .and_then(|device| {
            device
                .channels
                .iter_mut()
                .find(|channel| channel.channel_type == leader_channel_type)
        })
        .expect("leader channel should exist");
    if !leader
        .publish_states
        .contains(&RobotStateKind::EndEffectorPose)
    {
        leader.publish_states.push(RobotStateKind::EndEffectorPose);
    }

    config
        .validate()
        .expect("finite transform with nonzero quaternion should validate");
    let runtime = config.teleop_runtime_configs_v2();
    assert_eq!(
        runtime[0].cartesian_base_transform,
        [1.0, 2.0, 3.0, 0.0, 0.0, 2.0, 2.0]
    );

    config.pairings[0].cartesian_base_transform = [0.0, 0.0, 0.0, f64::MIN_POSITIVE, 0.0, 0.0, 0.0];
    config
        .validate()
        .expect("every finite, mathematically nonzero quaternion is valid");

    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        config.pairings[0].cartesian_base_transform = [1.0, 2.0, invalid, 0.0, 0.0, 0.0, 1.0];
        let error = config
            .validate()
            .expect_err("non-finite transform value must be rejected");
        assert!(format!("{error}").contains("cartesian_base_transform"));
    }

    config.pairings[0].cartesian_base_transform = [0.0; 7];
    let error = config
        .validate()
        .expect_err("zero transform quaternion must be rejected");
    assert!(format!("{error}").contains("nonzero quaternion"));

    config.pairings[0].mapping = MappingStrategy::DirectJoint;
    config.pairings[0].leader_state = RobotStateKind::JointPosition;
    config.pairings[0].follower_command = RobotCommandKind::JointPosition;
    config.pairings[0].joint_index_map = (0..6).collect();
    config.pairings[0].joint_scales = vec![1.0; 6];
    config.pairings[0].cartesian_base_transform = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    let error = config
        .validate()
        .expect_err("non-Cartesian mapping must reject a nonidentity base transform");
    assert!(format!("{error}").contains("only valid for cartesian mapping"));
}

#[test]
fn ruckig_smoothing_defaults_true_and_explicit_false_serializes() {
    let default_project = direct_joint_pair_config_template();
    assert!(default_project.pairings[0].ruckig_smoothing_enabled);

    let explicit_false: ChannelPairingConfig = toml::from_str(
        r#"
leader_device = "leader_arm"
leader_channel_type = "arm"
follower_device = "follower_arm"
follower_channel_type = "arm"
leader_state = "joint_position"
follower_command = "joint_position"
ruckig_smoothing_enabled = false
"#,
    )
    .expect("pairing with disabled smoothing should parse");
    assert!(!explicit_false.ruckig_smoothing_enabled);

    let serialized = toml::to_string(&explicit_false).expect("pairing should serialize");
    assert!(
        serialized.contains("ruckig_smoothing_enabled = false"),
        "explicit false must survive serialization, got:\n{serialized}",
    );
}

#[test]
fn runtime_ruckig_smoothing_defaults_true_and_pairing_value_propagates() {
    let legacy_runtime: TeleopRuntimeConfigV2 = toml::from_str(
        r#"
process_id = "leader-to-follower"
leader_channel_id = "leader/arm"
follower_channel_id = "follower/arm"
leader_state_kind = "joint_position"
leader_state_topic = "leader/arm/states/joint_position"
follower_command_kind = "joint_position"
follower_command_topic = "follower/arm/commands/joint_position"
"#,
    )
    .expect("legacy runtime TOML should parse without the smoothing flag");
    assert!(legacy_runtime.ruckig_smoothing_enabled);
    assert_eq!(
        legacy_runtime.cartesian_base_transform,
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    );
    legacy_runtime
        .validate()
        .expect("enabled smoothing must keep optional follower feedback behavior");

    let mut project = ProjectConfig::from_str(include_str!("../../config/config.example.toml"))
        .expect("example project should parse");
    project.pairings[0].ruckig_smoothing_enabled = false;
    let runtime = project.teleop_runtime_configs_v2();
    assert!(!runtime[0].ruckig_smoothing_enabled);

    let serialized = toml::to_string(&runtime[0]).expect("runtime should serialize");
    assert!(
        serialized.contains("ruckig_smoothing_enabled = false"),
        "runtime must retain explicit false, got:\n{serialized}",
    );
}

#[test]
fn schema_exposes_pairing_smoothing_and_cartesian_tuning() {
    let schema = build_config_schema();
    let pairings = schema
        .sections
        .iter()
        .find(|section| section.name == "pairings")
        .expect("pairings schema section should exist");
    let field = pairings
        .fields
        .iter()
        .find(|field| field.name == "ruckig_smoothing_enabled")
        .expect("pairings schema should expose ruckig_smoothing_enabled");

    assert_eq!(field.type_name, "boolean");
    assert_eq!(field.default, Some(toml::Value::Boolean(true)));
    assert!(!field.required);

    let scales = pairings
        .fields
        .iter()
        .find(|field| field.name == "cartesian_position_scales")
        .expect("pairings schema should expose Cartesian position scales");
    assert_eq!(scales.type_name, "float[3]");
    assert_eq!(
        scales.default,
        Some(toml::Value::Array(vec![
            toml::Value::Float(1.0),
            toml::Value::Float(1.0),
            toml::Value::Float(1.0),
        ]))
    );
    assert_eq!(scales.applies_to, Some(vec!["cartesian"]));

    let transform = pairings
        .fields
        .iter()
        .find(|field| field.name == "cartesian_base_transform")
        .expect("pairings schema should expose the Cartesian base transform");
    assert_eq!(transform.type_name, "float[7]");
    assert_eq!(
        transform.default,
        Some(toml::Value::Array(vec![
            toml::Value::Float(0.0),
            toml::Value::Float(0.0),
            toml::Value::Float(0.0),
            toml::Value::Float(0.0),
            toml::Value::Float(0.0),
            toml::Value::Float(0.0),
            toml::Value::Float(1.0),
        ]))
    );
    assert_eq!(transform.applies_to, Some(vec!["cartesian"]));
}

#[test]
fn disabled_ruckig_smoothing_requires_follower_feedback_in_project() {
    let mut config = direct_joint_pair_config_template();
    config.devices[1].channels[0].publish_states = vec![RobotStateKind::JointVelocity];
    config.devices[1].channels[0].recorded_states = Some(vec![RobotStateKind::JointVelocity]);

    config
        .validate()
        .expect("enabled smoothing must preserve the existing optional-feedback behavior");

    config.pairings[0].ruckig_smoothing_enabled = false;
    let error = config
        .validate()
        .expect_err("disabled smoothing must require matching follower feedback");
    let message = error.to_string();
    assert!(message.contains("ruckig_smoothing_enabled=false"));
    assert!(message.contains("joint_position"));
}

#[test]
fn mapping_legality_precedes_disabled_smoothing_feedback_validation() {
    let mut config = direct_joint_pair_config_template();
    config.pairings[0].ruckig_smoothing_enabled = false;
    config.pairings[0].follower_command = RobotCommandKind::EndPose;

    let error = config
        .validate()
        .expect_err("an invalid direct-joint command must be rejected");
    assert!(
        error
            .to_string()
            .contains("direct-joint mapping requires follower_command=joint_position"),
        "policy legality should be reported before feedback availability: {error}",
    );
}

#[test]
fn robot_command_feedback_state_mapping_covers_every_command_kind() {
    for (command, expected_state) in [
        (
            RobotCommandKind::JointPosition,
            RobotStateKind::JointPosition,
        ),
        (RobotCommandKind::JointMit, RobotStateKind::JointPosition),
        (
            RobotCommandKind::ParallelPosition,
            RobotStateKind::ParallelPosition,
        ),
        (
            RobotCommandKind::ParallelMit,
            RobotStateKind::ParallelPosition,
        ),
        (RobotCommandKind::EndPose, RobotStateKind::EndEffectorPose),
    ] {
        assert_eq!(command.feedback_state_kind(), expected_state);
    }
}

#[test]
fn disabled_ruckig_smoothing_runtime_requires_both_feedback_fields() {
    let mut runtime = ProjectConfig::from_str(include_str!("../../config/config.example.toml"))
        .expect("example project should parse")
        .teleop_runtime_configs_v2()
        .remove(0);
    runtime.ruckig_smoothing_enabled = false;

    let mut missing_kind = runtime.clone();
    missing_kind.follower_state_kind = None;
    let error = missing_kind
        .validate()
        .expect_err("disabled smoothing must require follower_state_kind");
    assert!(error
        .to_string()
        .contains("follower_state_kind and follower_state_topic"));

    let mut missing_topic = runtime.clone();
    missing_topic.follower_state_topic = None;
    let error = missing_topic
        .validate()
        .expect_err("disabled smoothing must require follower_state_topic");
    assert!(error
        .to_string()
        .contains("follower_state_kind and follower_state_topic"));

    let mut blank_topic = runtime;
    blank_topic.follower_state_topic = Some("   ".into());
    let error = blank_topic
        .validate()
        .expect_err("disabled smoothing must reject a blank follower_state_topic");
    assert!(error
        .to_string()
        .contains("follower_state_kind and follower_state_topic"));
}

#[test]
fn disabled_ruckig_smoothing_runtime_rejects_mismatched_feedback_kind() {
    let mut runtime = ProjectConfig::from_str(include_str!("../../config/config.example.toml"))
        .expect("example project should parse")
        .teleop_runtime_configs_v2()
        .remove(0);
    runtime.ruckig_smoothing_enabled = false;
    runtime.follower_state_kind = Some(RobotStateKind::ParallelPosition);

    let error = runtime
        .validate()
        .expect_err("follower feedback kind must match the follower command");
    let message = error.to_string();
    assert!(message.contains("follower_state_kind"));
    assert!(message.contains("joint_position"));
}

#[test]
fn nv12_camera_profile_requires_even_dimensions() {
    let toml_text = r#"
name = "cora_cam"
driver = "camera-cora"
id = "cora-head"
bus_root = "cora_cam"

[[channels]]
channel_type = "left_raw"
kind = "camera"
enabled = true

[channels.profile]
width = 641
height = 480
fps = 25
pixel_format = "nv12"
"#;
    let err = BinaryDeviceConfig::from_str(toml_text)
        .expect_err("odd-width nv12 profile should be rejected");
    assert!(err
        .to_string()
        .contains("nv12 camera profile requires even"));
}

#[test]
fn camera_cora_convert_to_bgr8_field_parses() {
    let toml_text = r#"
name = "cora_cam"
driver = "camera-cora"
id = "cora-head"
bus_root = "cora_cam"

[[channels]]
channel_type = "left_raw"
kind = "camera"
enabled = true
convert_to_bgr8 = true

[channels.profile]
width = 640
height = 480
fps = 25
pixel_format = "bgr24"
"#;
    let parsed = BinaryDeviceConfig::from_str(toml_text).expect("bgr8 conversion config parses");
    assert!(parsed.channels[0].convert_to_bgr8);
}

#[test]
fn dataloop_storage_can_start_without_runtime_credentials() {
    let toml_text = include_str!("../../config/config.example.toml");
    let mut config = ProjectConfig::from_str(toml_text).expect("example should parse");
    config.storage.backend = StorageBackend::Dataloop;
    config.storage.endpoint = None;
    config.storage.dataloop_project_id = None;
    config.storage.dataloop_token = None;

    config
        .validate()
        .expect("dataloop runtime credentials are configured through the state sidecar");
}

#[test]
fn assembler_staging_slots_defaults_and_validates() {
    // Default surfaces when the field is omitted from TOML.
    let omitted: AssemblerConfig = toml::from_str("").expect("empty [assembler] parses");
    assert_eq!(
        omitted.staging_slots, 4,
        "omitted staging_slots must default to 4",
    );

    let explicit: AssemblerConfig =
        toml::from_str("staging_slots = 8").expect("explicit staging_slots parses");
    assert_eq!(explicit.staging_slots, 8);

    // Validation is exercised through ProjectConfig::validate (which runs the
    // private per-section validators), mirroring the pattern used for other
    // section-level rules in this file.
    let toml_text = include_str!("../../config/config.example.toml");
    let mut config = ProjectConfig::from_str(toml_text).expect("example should parse");
    config.assembler.staging_slots = 0;
    let err = config
        .validate()
        .expect_err("staging_slots = 0 must be rejected");
    assert!(
        format!("{err}").contains("staging_slots"),
        "rejection should mention staging_slots, got: {err}",
    );

    config.assembler.staging_slots = 65;
    let err = config
        .validate()
        .expect_err("staging_slots > 64 must be rejected");
    assert!(
        format!("{err}").contains("staging_slots"),
        "rejection should mention staging_slots, got: {err}",
    );

    config.assembler.staging_slots = 64;
    config
        .validate()
        .expect("staging_slots = 64 is the inclusive upper bound");
}

/// The wizard binds `rollio-web-gateway` (HTTP) to all interfaces by default so a
/// fresh project can be opened from another machine on the LAN without
/// hand-editing the TOML. Operators that want loopback-only access can
/// edit the field in the wizard's settings step.
#[test]
fn ui_runtime_config_defaults_to_all_interfaces() {
    assert_eq!(UiRuntimeConfig::default().http_host, "0.0.0.0");
    let config = ProjectConfig::draft_setup_template();
    assert_eq!(config.ui.http_host, "0.0.0.0");
    assert!(config.cora_bridge.publish_episode_state);
    let serialized = toml::to_string_pretty(&config).expect("draft config should serialize");
    assert!(serialized.contains("[cora_bridge]"));
    assert!(serialized.contains("publish-episode-state = true"));
}

/// Per-codec backends should default to inheriting the legacy global
/// `backend` field so loading an older TOML produces the same encoder
/// configuration. Reading a TOML with explicit per-codec backends must
/// override the shared default.
#[test]
fn encoder_config_inherits_backend_per_codec_for_legacy_configs() {
    let inherited: EncoderConfig = toml::from_str(
        r#"
video_codec = "h264"
depth_codec = "rvl"
backend = "nvidia"
"#,
    )
    .expect("legacy encoder config should parse");
    assert_eq!(inherited.video_backend, EncoderBackend::Nvidia);
    // RVL has no GPU acceleration path; the migration path must downgrade
    // depth_backend to CPU rather than emit an invalid Nvidia/RVL pair.
    assert_eq!(inherited.depth_backend, EncoderBackend::Cpu);

    let explicit: EncoderConfig = toml::from_str(
        r#"
video_codec = "av1"
depth_codec = "h265"
backend = "auto"
video_backend = "vaapi"
depth_backend = "nvidia"
"#,
    )
    .expect("encoder config with per-codec backends should parse");
    assert_eq!(explicit.video_backend, EncoderBackend::Vaapi);
    assert_eq!(explicit.depth_backend, EncoderBackend::Nvidia);
}

/// `EncoderRuntimeConfigV2` is what the controller hands to each encoder
/// child process. Its `backend` field must come from the per-codec
/// `video_backend` / `depth_backend` selection instead of the shared
/// fallback so an operator that picked, e.g., NVIDIA AV1 for color and
/// CPU RVL for depth gets each encoder bound to the right device.
#[test]
fn encoder_runtime_configs_v2_use_per_pixel_format_backend() {
    let toml_text = r#"
project_name = "mixed-backends"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "rs"
driver = "realsense"
id = "332322071743"
bus_root = "rs"

[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[devices.channels.record]
video_codec = "av1"
video_backend = "nvidia"
depth_codec = "rvl"
depth_backend = "cpu"

[[devices.channels]]
channel_type = "depth"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "depth16" }

[devices.channels.record]
video_codec = "av1"
video_backend = "nvidia"
depth_codec = "rvl"
depth_backend = "cpu"

[storage]
backend = "local"
output_path = "./out"

[visualizer]
port = 19090
"#;
    let config = ProjectConfig::from_str(toml_text).expect("config should parse");
    let encoders = config.encoder_runtime_configs_v2();
    let color_recording = encoders
        .iter()
        .find(|cfg| cfg.channel_id == "rs/color" && cfg.role == EncoderRole::Recording)
        .expect("color recording encoder runtime should be derived");
    let color_rec = color_recording
        .recording
        .as_ref()
        .expect("recording role implies recording block");
    assert_eq!(color_rec.codec, EncoderCodec::Av1);
    assert_eq!(color_rec.backend, EncoderBackend::Nvidia);
    let depth_recording = encoders
        .iter()
        .find(|cfg| cfg.channel_id == "rs/depth" && cfg.role == EncoderRole::Recording)
        .expect("depth recording encoder runtime should be derived");
    let depth_rec = depth_recording
        .recording
        .as_ref()
        .expect("recording role implies recording block");
    assert_eq!(depth_rec.codec, EncoderCodec::Rvl);
    assert_eq!(depth_rec.backend, EncoderBackend::Cpu);
}

#[test]
fn h264_annex_b_preview_uses_fixed_source_passthrough() {
    let toml_text = r#"
project_name = "h264-preview"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "cam"
driver = "pseudo"
id = "pseudo_camera_0"
bus_root = "cam"

[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "h264-annex-b" }

[devices.channels.record]
video_codec = "h264"
depth_codec = "rvl"

[devices.channels.preview_config]
output_mode = "encoded"
width = 320
height = 240
fps = 15

[storage]
backend = "local"
output_path = "./out"

[visualizer]
port = 19090
"#;
    let config = ProjectConfig::from_str(toml_text).expect("config should parse");
    let preview = config
        .encoder_runtime_configs_v2()
        .into_iter()
        .find(|cfg| cfg.channel_id == "cam/color" && cfg.role == EncoderRole::Preview)
        .and_then(|cfg| cfg.preview)
        .expect("preview encoder should be derived");
    assert_eq!(preview.resize_policy, PreviewResizePolicy::FixedSource);
    assert_eq!(preview.backend, EncoderBackend::Passthrough);
    assert_eq!((preview.width, preview.height), (640, 480));

    let visualizer = config.visualizer_runtime_config_v2();
    assert_eq!(
        visualizer.camera_sources[0].preview_resize_policy,
        PreviewResizePolicy::FixedSource
    );
    assert_eq!(visualizer.camera_sources[0].source_width, Some(640));
    assert_eq!(visualizer.camera_sources[0].source_height, Some(480));
}

#[test]
fn passthrough_idr_synthesis_defaults_false_and_propagates() {
    let base = r#"
project_name = "idr-synth"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "cam"
driver = "pseudo"
id = "pseudo_camera_0"
bus_root = "cam"

[[devices.channels]]
channel_type = "color"
kind = "camera"
{flag}profile = { width = 640, height = 480, fps = 30, pixel_format = "h264-annex-b" }

[devices.channels.record]
video_codec = "h264"

[devices.channels.preview_config]
output_mode = "encoded"

[storage]
backend = "local"
output_path = "./out"

[visualizer]
port = 19090
"#;

    // Default: omitted -> false on both recording and preview runtime configs.
    let off = ProjectConfig::from_str(&base.replace("{flag}", "")).expect("config parses");
    let off_encoders = off.encoder_runtime_configs_v2();
    let off_record = off_encoders
        .iter()
        .find(|c| c.channel_id == "cam/color" && c.role == EncoderRole::Recording)
        .and_then(|c| c.recording.as_ref())
        .expect("recording encoder");
    let off_preview = off_encoders
        .iter()
        .find(|c| c.channel_id == "cam/color" && c.role == EncoderRole::Preview)
        .and_then(|c| c.preview.as_ref())
        .expect("preview encoder");
    assert!(!off_record.passthrough_idr_synthesis);
    assert!(!off_preview.passthrough_idr_synthesis);

    // Enabled at the channel level -> true on both runtime configs.
    let on = ProjectConfig::from_str(&base.replace("{flag}", "passthrough_idr_synthesis = true\n"))
        .expect("config parses");
    let on_encoders = on.encoder_runtime_configs_v2();
    let on_record = on_encoders
        .iter()
        .find(|c| c.channel_id == "cam/color" && c.role == EncoderRole::Recording)
        .and_then(|c| c.recording.as_ref())
        .expect("recording encoder");
    let on_preview = on_encoders
        .iter()
        .find(|c| c.channel_id == "cam/color" && c.role == EncoderRole::Preview)
        .and_then(|c| c.preview.as_ref())
        .expect("preview encoder");
    assert!(on_record.passthrough_idr_synthesis);
    assert!(on_preview.passthrough_idr_synthesis);
}

#[test]
fn h264_annex_b_preview_rejects_jpeg_mode() {
    let toml_text = r#"
project_name = "bad-h264-preview"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "cam"
driver = "pseudo"
id = "pseudo_camera_0"
bus_root = "cam"

[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "h264-annex-b" }

[devices.channels.preview_config]
output_mode = "jpeg"

[storage]
backend = "local"
output_path = "./out"
"#;
    let err = ProjectConfig::from_str(toml_text).expect_err("jpeg preview should be rejected");
    assert!(
        err.to_string().contains("h264-annex-b previews require"),
        "unexpected error: {err}"
    );
}

// The `rvl + (Nvidia|Vaapi) → error` validation test that lived here
// was removed when the encoder crate split depth and color into
// separate backend traits (see `encoder/src/backend/{color,depth}`).
// Depth codecs flow through `DepthBackendRegistry`, which never sees
// `EncoderBackend`, so the pairing isn't representable at runtime —
// nothing for config validation to catch. The `depth_backend` field
// still exists in `EncoderConfig` for forward compatibility but has
// no effect on RVL today.

#[test]
fn visualizer_runtime_config_v2_derives_sources_from_enabled_channels() {
    let config = include_str!("../../config/config.example.toml")
        .parse::<ProjectConfig>()
        .expect("example config should parse");
    let visualizer = config.visualizer_runtime_config_v2();
    assert_eq!(visualizer.camera_sources.len(), 2);
    assert_eq!(visualizer.robot_sources.len(), 8);
    assert_eq!(visualizer.camera_sources[0].bus_root, "camera_top");
    assert_eq!(visualizer.camera_sources[0].channel_type, "color");
}

/// The Phase 1 tactile layout (25 points / 5×5) is fixed in the driver and
/// no longer written into the generated channel config. The visualizer must
/// still derive that fixed grid so it can decode and forward tactile samples
/// — leaving `tactile_point_count`/`tactile_grid` unset made the visualizer
/// IPC reader drop every tactile sample (blank preview). Default to the fixed
/// layout when the config omits it.
#[test]
fn visualizer_sensor_source_defaults_tactile_grid_when_config_omits_it() {
    let toml_text = r#"
project_name = "tactile-default"
mode = "teleop"

[episode]
format = "mcap"
fps = 30

[[devices]]
name = "tac0"
driver = "tactile-cora"
id = "robot__tactile__t0"
bus_root = "tac0"
[[devices.channels]]
channel_type = "tactile"
kind = "sensor"
enabled = true
preview_enabled = true
record_enabled = true
publish_sensors = ["tactile_point_cloud2"]
cora_topic = "/robot/tactile/t0/points"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#;
    let config = ProjectConfig::from_str(toml_text).expect("tactile config should parse");
    let visualizer = config.visualizer_runtime_config_v2();
    let tactile = visualizer
        .sensor_sources
        .iter()
        .find(|s| s.sensor_kind == SensorStateKind::TactilePointCloud2)
        .expect("tactile sensor source present");
    assert_eq!(tactile.tactile_point_count, Some(25));
    assert_eq!(tactile.tactile_grid, Some([5, 5]));
}

/// `MAX_PREVIEW_CAMERAS` only constrains the per-row tile count in the
/// UI — the visualizer must still subscribe to every enabled camera so
/// the operator sees all configured streams (overflow wraps onto a
/// second row in the UI). Earlier behaviour silently dropped extra
/// cameras from the preview, leaving the operator wondering why a
/// configured stream looked offline.
#[test]
fn visualizer_runtime_config_v2_subscribes_to_every_enabled_camera() {
    let toml_text = r#"
project_name = "many-cameras"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "cam_a"
driver = "pseudo"
id = "pseudo_camera_a"
bus_root = "cam_a"
[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[[devices]]
name = "cam_b"
driver = "pseudo"
id = "pseudo_camera_b"
bus_root = "cam_b"
[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[[devices]]
name = "cam_c"
driver = "pseudo"
id = "pseudo_camera_c"
bus_root = "cam_c"
[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[[devices]]
name = "cam_d"
driver = "pseudo"
id = "pseudo_camera_d"
bus_root = "cam_d"
[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[[devices]]
name = "cam_e"
driver = "pseudo"
id = "pseudo_camera_e"
bus_root = "cam_e"
[[devices.channels]]
channel_type = "color"
kind = "camera"
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./out"

[visualizer]
port = 19090
"#;
    let config = ProjectConfig::from_str(toml_text).expect("config should parse");
    // Sanity check: every camera is still in the encoder pipeline so they
    // all get recorded — the cap only affects the preview tiles. With
    // the role split, each preview-enabled camera produces both a
    // recording- and a preview-role encoder runtime, so 5 cameras *
    // 2 roles = 10 configs.
    let encoders = config.encoder_runtime_configs_v2();
    let recording = encoders
        .iter()
        .filter(|cfg| cfg.role == EncoderRole::Recording)
        .count();
    assert_eq!(recording, 5, "every camera should still be recorded");
    assert_eq!(encoders.len(), 10);

    let visualizer = config.visualizer_runtime_config_v2();
    assert_eq!(
        visualizer.camera_sources.len(),
        5,
        "visualizer should subscribe to every enabled camera, not silently drop tiles past MAX_PREVIEW_CAMERAS"
    );
    let preview_names: Vec<_> = visualizer
        .camera_sources
        .iter()
        .map(|source| source.channel_id.as_str())
        .collect();
    assert_eq!(
        preview_names,
        vec![
            "cam_a/color",
            "cam_b/color",
            "cam_c/color",
            "cam_d/color",
            "cam_e/color",
        ]
    );
    // Sanity: the per-row constant is still imported and meaningful as a
    // *layout* hint for the UI grid (number of tiles per row), so leave
    // it in scope here so a future refactor renaming/removing it would
    // catch this test too.
    let _per_row: usize = MAX_PREVIEW_CAMERAS;
}

#[test]
fn pairings_require_existing_robot_channels() {
    let toml_text = r#"
project_name = "demo"
mode = "teleop"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "cam"
driver = "pseudo"
id = "pseudo_camera_0"
bus_root = "cam"

[[devices.channels]]
channel_type = "color"
kind = "camera"
enabled = true
profile = { width = 640, height = 480, fps = 30, pixel_format = "rgb24" }

[[pairings]]
leader_device = "cam"
leader_channel_type = "color"
follower_device = "cam"
follower_channel_type = "color"
mapping = "direct-joint"
leader_state = "joint_position"
follower_command = "joint_position"

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./out"
"#;
    let err = ProjectConfig::from_str(toml_text).expect_err("camera pairing should fail");
    assert!(
        err.to_string().contains("must target robot channels"),
        "unexpected error: {err}"
    );
}

/// Regression: when `depth_codec=rvl` and a camera channel publishes
/// `gray8` frames (e.g. RealSense infrared), the encoder must use the
/// video codec instead. RVL is depth-only and physically rejects
/// non-`Depth16` frames, so without the fallback the infrared encoder
/// process exits at episode start with `rvl requires depth16 frames,
/// got Gray8`.
#[test]
fn gray8_infrared_falls_back_to_video_codec_when_depth_codec_is_rvl() {
    let encoder = EncoderConfig {
        video_codec: EncoderCodec::H264,
        depth_codec: EncoderCodec::Rvl,
        ..EncoderConfig::default()
    };

    assert_eq!(
        encoder.codec_for_pixel_format(PixelFormat::Depth16),
        EncoderCodec::Rvl,
        "depth16 still routes to depth_codec",
    );
    assert_eq!(
        encoder.codec_for_pixel_format(PixelFormat::Gray8),
        EncoderCodec::H264,
        "gray8 must fall back to video_codec when depth_codec=rvl",
    );
    assert_eq!(
        encoder.codec_for_pixel_format(PixelFormat::Rgb24),
        EncoderCodec::H264,
    );
}

/// When the operator picks a depth codec that *can* encode grayscale
/// frames (any libav-backed codec), `gray8` should keep using it so that
/// infrared streams stay grouped with depth in the produced artifacts.
#[test]
fn gray8_infrared_uses_depth_codec_when_depth_codec_supports_it() {
    let encoder = EncoderConfig {
        video_codec: EncoderCodec::H264,
        depth_codec: EncoderCodec::H265,
        ..EncoderConfig::default()
    };

    assert_eq!(
        encoder.codec_for_pixel_format(PixelFormat::Gray8),
        EncoderCodec::H265,
    );
}

/// `value_limits` are no longer persisted in TOML: the controller refreshes
/// them from a fresh `query` invocation on every startup and feeds them into
/// the in-memory channel config before downstream consumers (visualizer)
/// build their runtime configs. This test confirms that
/// 1) the field is silently ignored if it appears in older configs (no parse
///    error), and 2) once populated programmatically, the visualizer runtime
///    config still surfaces the per-source value envelopes.
#[test]
fn value_limits_are_runtime_only() {
    let toml_text = r#"
project_name = "limits"
mode = "intervention"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "arm"
driver = "pseudo"
id = "pseudo_robot_0_dof_6"
bus_root = "arm"

[[devices.channels]]
channel_type = "arm"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 6
publish_states = ["joint_position", "joint_velocity"]

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./out"

[visualizer]
port = 19090
"#;
    let mut config = ProjectConfig::from_str(toml_text).expect("config should parse");
    let channel = &mut config.devices[0].channels[0];
    assert!(
        channel.value_limits.is_empty(),
        "fresh load should carry no value_limits until the controller refreshes them",
    );

    // Simulate the controller injecting the latest driver-reported limits
    // into the in-memory config (this happens after the device `query`).
    channel.value_limits = vec![
        StateValueLimitsEntry::new(
            RobotStateKind::JointPosition,
            vec![-3.14, -2.96, -0.087, -3.01, -1.76, -3.01],
            vec![2.094, 0.174, 3.14, 3.01, 1.76, 3.01],
        ),
        StateValueLimitsEntry::symmetric(RobotStateKind::JointVelocity, 3.14, 6),
    ];

    // The visualizer runtime config exposes per-source value envelopes so
    // the WebSocket payload can carry them to the UI bars.
    let visualizer = config.visualizer_runtime_config_v2();
    let position_source = visualizer
        .robot_sources
        .iter()
        .find(|source| source.state_kind == RobotStateKind::JointPosition)
        .expect("joint_position source should be present");
    assert_eq!(position_source.value_min[0], -3.14);
    assert_eq!(position_source.value_max[0], 2.094);

    // Re-serializing must NOT include value_limits, even if we just populated
    // the in-memory copy.
    let serialized = toml::to_string(&config).expect("config should re-serialize");
    assert!(
        !serialized.contains("value_limits"),
        "serialized TOML must omit value_limits; got:\n{serialized}",
    );
}

#[test]
fn schema_export_is_v2_and_includes_nested_sections() {
    let schema = build_config_schema();
    assert_eq!(schema.format, "rollio-config-schema");
    assert_eq!(schema.version, 2);

    let section_ids = schema
        .sections
        .iter()
        .map(|section| section.name)
        .collect::<Vec<_>>();
    assert!(section_ids.contains(&"devices"));
    assert!(section_ids.contains(&"devices.channels"));
    assert!(section_ids.contains(&"pairings"));
}

// -----------------------------------------------------------------------
// Teleop policy validator tests (introduced with the three-policy redesign).
// -----------------------------------------------------------------------

fn parallel_pair_config_template() -> ProjectConfig {
    let toml_text = r#"
project_name = "parallel-test"
mode = "teleop"

[episode]
format = "lerobot-v2.1"
fps = 30

[[devices]]
name = "lead"
driver = "pseudo"
id = "lead0"
bus_root = "lead"

[[devices.channels]]
channel_type = "gripper"
kind = "robot"
enabled = true
mode = "free-drive"
dof = 1
publish_states = ["parallel_position"]
recorded_states = ["parallel_position"]

[[devices]]
name = "follow"
driver = "pseudo"
id = "follow0"
bus_root = "follow"

[[devices.channels]]
channel_type = "gripper"
kind = "robot"
enabled = true
mode = "command-following"
dof = 1
publish_states = ["parallel_position"]
recorded_states = ["parallel_position"]

[[pairings]]
leader_device = "lead"
leader_channel_type = "gripper"
follower_device = "follow"
follower_channel_type = "gripper"
mapping = "parallel"
leader_state = "parallel_position"
follower_command = "parallel_position"
joint_index_map = []
joint_scales = [1.0]

[encoder]
video_codec = "h264"
depth_codec = "rvl"

[storage]
backend = "local"
output_path = "./output"

[visualizer]
port = 19090
"#;
    ProjectConfig::from_str(toml_text).expect("parallel template should parse")
}

#[test]
fn parallel_pairing_requires_dof_one_and_parallel_position() {
    let mut config = parallel_pair_config_template();

    // Baseline: dof=1 + parallel_position both sides + ratio=1.0 validates.
    config
        .validate()
        .expect("baseline parallel pair should validate");

    // dof != 1 on the leader trips the dof-1 predicate.
    config.devices[0].channels[0].dof = Some(2);
    let err = config
        .validate()
        .expect_err("dof=2 leader must be rejected for parallel mapping");
    assert!(
        format!("{err}").contains("requires dof=1"),
        "rejection should name the dof requirement, got: {err}",
    );

    // Restore dof + replace parallel_position with joint_position in
    // publish_states: parallel mapping should reject because the leader
    // no longer publishes the kind it requires.
    config.devices[0].channels[0].dof = Some(1);
    config.devices[0].channels[0].publish_states = vec![RobotStateKind::JointPosition];
    config.devices[0].channels[0].recorded_states = Some(vec![RobotStateKind::JointPosition]);
    let err = config
        .validate()
        .expect_err("missing parallel_position must be rejected");
    assert!(
        format!("{err}").to_lowercase().contains("parallelposition")
            || format!("{err}").contains("parallel_position"),
        "rejection should mention parallel_position, got: {err}",
    );
}

#[test]
fn parallel_pairing_rejects_zero_and_non_finite_ratio() {
    let mut config = parallel_pair_config_template();

    config.pairings[0].joint_scales = vec![0.0];
    let err = config.validate().expect_err("ratio=0 must be rejected");
    assert!(
        format!("{err}").contains("non-zero"),
        "ratio=0 rejection should mention non-zero, got: {err}",
    );

    config.pairings[0].joint_scales = vec![f64::NAN];
    let err = config.validate().expect_err("ratio=NaN must be rejected");
    assert!(
        format!("{err}").contains("finite"),
        "NaN rejection should mention finite, got: {err}",
    );
}

fn direct_joint_pair_config_template() -> ProjectConfig {
    let toml_text = r#"
project_name = "direct-joint-test"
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
    ProjectConfig::from_str(toml_text).expect("direct-joint template should parse")
}

#[test]
fn direct_joint_requires_two_sided_whitelist() {
    let mut config = direct_joint_pair_config_template();

    // Without any whitelist entries the validator skips the whitelist
    // check (loaded TOML can't carry the runtime field). Round-trip OK.
    config
        .validate()
        .expect("baseline (no whitelist) should validate");

    // Now opt the leader's `can_lead` in but leave the follower's
    // `can_follow` empty -- expect the two-sided check to reject.
    config.devices[0].channels[0]
        .direct_joint_compatibility
        .can_lead = vec![DirectJointCompatibilityPeer {
        driver: "pseudo-b".into(),
        channel_type: "arm".into(),
    }];
    let err = config
        .validate()
        .expect_err("one-sided whitelist must be rejected");
    let msg = format!("{err}");
    assert!(
        msg.contains("can_follow") && msg.contains("pseudo-b"),
        "rejection should name the missing follower endorsement, got: {err}",
    );

    // Symmetric opt-in: the pair becomes valid again.
    config.devices[1].channels[0]
        .direct_joint_compatibility
        .can_follow = vec![DirectJointCompatibilityPeer {
        driver: "pseudo-a".into(),
        channel_type: "arm".into(),
    }];
    config
        .validate()
        .expect("two-sided whitelist match should validate");

    // Drop the leader endorsement: rejected again, this time naming
    // the missing leader-side entry.
    config.devices[0].channels[0]
        .direct_joint_compatibility
        .can_lead
        .clear();
    let err = config
        .validate()
        .expect_err("removing leader endorsement must re-reject");
    assert!(
        format!("{err}").contains("can_lead"),
        "rejection should name the missing leader endorsement, got: {err}",
    );
}

#[test]
fn assembler_runtime_v2_sensors_round_trip() {
    let original = AssemblerRuntimeConfigV2 {
        lerobot: None,
        process_id: "assembler-mcap".into(),
        format: EpisodeFormat::Mcap,
        fps: 30,
        chunk_size: 1000,
        missing_eos_timeout_ms: 5000,
        staging_dir: "/tmp/rollio-sensor-test".into(),
        staging_slots: 4,
        cameras: vec![AssemblerCameraRuntimeConfigV2 {
            channel_id: "head/color".into(),
            width: 640,
            height: 480,
            fps: 30,
            pixel_format: PixelFormat::H264AnnexB,
            codec: EncoderCodec::H264,
            recording_packet_topic: "head/color/recording-packets".into(),
        }],
        observations: Vec::new(),
        actions: Vec::new(),
        sensors: vec![
            AssemblerSensorRuntimeConfigV2 {
                channel_id: "imu_left/imu".into(),
                sensor_kind: SensorStateKind::ImuAccelGyro,
                sensor_topic: "imu_left/imu/samples/imu_accel_gyro".into(),
            },
            AssemblerSensorRuntimeConfigV2 {
                channel_id: "tactile_finger/tactile".into(),
                sensor_kind: SensorStateKind::TactilePointCloud2,
                sensor_topic: "tactile_finger/tactile/samples/tactile_point_cloud2".into(),
            },
        ],
        embedded_config_toml: "stub".into(),
    };

    let serialized = toml::to_string(&original).expect("serialize");
    let parsed = AssemblerRuntimeConfigV2::from_str(&serialized).expect("parse");

    assert_eq!(parsed.sensors.len(), 2);
    assert_eq!(parsed.sensors[0].channel_id, "imu_left/imu");
    assert_eq!(parsed.sensors[0].sensor_kind, SensorStateKind::ImuAccelGyro);
    assert_eq!(
        parsed.sensors[0].sensor_topic,
        "imu_left/imu/samples/imu_accel_gyro"
    );
    assert_eq!(
        parsed.sensors[1].sensor_kind,
        SensorStateKind::TactilePointCloud2
    );
    assert_eq!(
        parsed.sensors[1].sensor_topic,
        "tactile_finger/tactile/samples/tactile_point_cloud2"
    );
}

#[test]
fn assembler_runtime_v2_validate_rejects_empty_sensor_topic() {
    let config = AssemblerRuntimeConfigV2 {
        lerobot: None,
        process_id: "assembler-mcap".into(),
        format: EpisodeFormat::Mcap,
        fps: 30,
        chunk_size: 1000,
        missing_eos_timeout_ms: 5000,
        staging_dir: "/tmp/rollio-sensor-test".into(),
        staging_slots: 4,
        cameras: vec![AssemblerCameraRuntimeConfigV2 {
            channel_id: "head/color".into(),
            width: 640,
            height: 480,
            fps: 30,
            pixel_format: PixelFormat::H264AnnexB,
            codec: EncoderCodec::H264,
            recording_packet_topic: "head/color/recording-packets".into(),
        }],
        observations: Vec::new(),
        actions: Vec::new(),
        sensors: vec![AssemblerSensorRuntimeConfigV2 {
            channel_id: "imu_left/imu".into(),
            sensor_kind: SensorStateKind::ImuAccelGyro,
            sensor_topic: String::new(),
        }],
        embedded_config_toml: "stub".into(),
    };

    let err = config
        .validate()
        .expect_err("empty sensor_topic must be rejected");
    let msg = format!("{err}");
    assert!(
        msg.contains("sensor_topic"),
        "expected sensor_topic mention in error, got: {msg}"
    );
}

#[test]
fn assembler_runtime_v2_sensor_only_session_validates() {
    // Sensor-only sessions (cora imu/tactile/gripper, no camera) are valid:
    // the runtime EOS gate tolerates zero cameras, so validate must not reject.
    let config = AssemblerRuntimeConfigV2 {
        lerobot: None,
        process_id: "assembler-mcap".into(),
        format: EpisodeFormat::Mcap,
        fps: 30,
        chunk_size: 1000,
        missing_eos_timeout_ms: 5000,
        staging_dir: "/tmp/rollio-sensor-only".into(),
        staging_slots: 4,
        cameras: Vec::new(),
        observations: Vec::new(),
        actions: Vec::new(),
        sensors: vec![AssemblerSensorRuntimeConfigV2 {
            channel_id: "imu_left/imu".into(),
            sensor_kind: SensorStateKind::ImuAccelGyro,
            sensor_topic: "imu_left/imu/samples/imu_accel_gyro".into(),
        }],
        embedded_config_toml: "stub".into(),
    };
    config
        .validate()
        .expect("sensor-only session (no camera) must validate");
}

#[test]
fn assembler_runtime_v2_validate_rejects_nothing_to_record() {
    // No cameras, sensors, or actions: nothing to record, must be rejected.
    let config = AssemblerRuntimeConfigV2 {
        lerobot: None,
        process_id: "assembler-mcap".into(),
        format: EpisodeFormat::Mcap,
        fps: 30,
        chunk_size: 1000,
        missing_eos_timeout_ms: 5000,
        staging_dir: "/tmp/rollio-empty".into(),
        staging_slots: 4,
        cameras: Vec::new(),
        observations: Vec::new(),
        actions: Vec::new(),
        sensors: Vec::new(),
        embedded_config_toml: "stub".into(),
    };
    config
        .validate()
        .expect_err("session with no recordable streams must be rejected");
}

#[test]
fn assembler_runtime_v2_no_sensors_section_parses() {
    // Pre-existing assembler config TOMLs on disk have no [[sensors]] table;
    // the new field must default to empty so deployments roll forward cleanly.
    let toml_text = r#"
process_id = "assembler-mcap"
format = "mcap"
fps = 30
chunk_size = 1000
missing_eos_timeout_ms = 5000
staging_dir = "/tmp/rollio-sensor-test"
staging_slots = 4
embedded_config_toml = "stub"

[[cameras]]
channel_id = "head/color"
width = 640
height = 480
fps = 30
pixel_format = "h264-annex-b"
codec = "h264"
recording_packet_topic = "head/color/recording-packets"
"#;
    let parsed = AssemblerRuntimeConfigV2::from_str(toml_text).expect("legacy TOML must parse");
    assert!(parsed.sensors.is_empty());
    assert_eq!(parsed.cameras.len(), 1);
}

#[test]
fn assembler_runtime_v2_accepts_nv12_camera_format() {
    let toml_text = r#"
process_id = "assembler-mcap"
format = "mcap"
fps = 30
chunk_size = 1000
missing_eos_timeout_ms = 5000
staging_dir = "/tmp/rollio-nv12-test"
staging_slots = 4
embedded_config_toml = "stub"

[[cameras]]
channel_id = "cora/left_raw"
width = 640
height = 480
fps = 25
pixel_format = "nv12"
codec = "h264"
recording_packet_topic = "cora/left_raw/recording-packets"
"#;
    let parsed = AssemblerRuntimeConfigV2::from_str(toml_text).expect("nv12 TOML must parse");
    assert_eq!(parsed.cameras.len(), 1);
    assert_eq!(parsed.cameras[0].pixel_format, PixelFormat::Nv12);
}

/// Role-marked non-sample sensor channels (button-cora emits `EpisodeCommand`,
/// metadata-cora emits latched `RecordingMetadata`) reuse the Sensor channel
/// plumbing but produce no sample stream, hence `publish_sensors = []`. The
/// `enabled && publish_sensors.is_empty()` rejection must be skipped for
/// `role = "episode"` / `role = "metadata"`, while a real sample sensor that
/// merely forgot `publish_sensors` must still be rejected.
#[test]
fn role_marked_sensor_channels_validate_without_publish_sensors() {
    let device_toml = |channel_body: &str| -> String {
        format!(
            r#"
name = "cora_aux"
driver = "button-cora"
id = "cora-aux"
bus_root = "cora_aux"

[[channels]]
channel_type = "signal"
kind = "sensor"
enabled = true
{channel_body}
"#
        )
    };

    // Parse without validating (TOML only), then validate explicitly so the
    // error-path cases can assert on `validate` itself.
    let parse = |body: &str| -> BinaryDeviceConfig {
        toml::from_str(&device_toml(body)).expect("device TOML must parse")
    };

    parse("role = \"episode\"")
        .validate()
        .expect("episode-role sensor channel with empty publish_sensors should validate");

    parse("role = \"metadata\"")
        .validate()
        .expect("metadata-role sensor channel with empty publish_sensors should validate");

    // No role: a real sample sensor that forgot publish_sensors still errors.
    parse("")
        .validate()
        .expect_err("enabled sensor channel with empty publish_sensors must be rejected");

    // Unrecognized role: not exempt, still errors.
    parse("role = \"bogus\"")
        .validate()
        .expect_err("unrecognized role must not exempt empty publish_sensors");
}

#[test]
fn aligned_piper_export_configuration_is_explicit_and_validated() {
    let text = include_str!("../../config/xrobot-piper-dual.toml");
    let project: ProjectConfig = text.parse().unwrap();
    let mut runtime = project.assembler_runtime_config_v2(text.into());
    runtime.validate().unwrap();
    assert_eq!(
        runtime.actions.iter().filter(|action| action.training)
            .map(|action| action.value_len).sum::<u32>(),
        16
    );
    let options = runtime.lerobot.as_mut().unwrap();
    assert_eq!(
        options.state_fields,
        vec![
            "piper_left/arm/joint_position",
            "piper_left/gripper/parallel_position",
            "piper_right/arm/joint_position",
            "piper_right/gripper/parallel_position"
        ]
    );
    options
        .state_fields
        .push("nonexistent/arm/joint_position".into());
    assert!(runtime
        .validate()
        .unwrap_err()
        .to_string()
        .contains("unknown training state"));
}
