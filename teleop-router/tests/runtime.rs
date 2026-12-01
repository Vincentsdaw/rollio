use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_SERVICE, STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS,
    STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    ChannelCommandDefaults, LeaderVelocityFilterConfig, MappingStrategy, MotionLimits,
    RobotCommandKind, RobotStateKind, TeleopRuntimeConfigV2,
};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, JointVector15, Pose7, TeleopRouteHealth, TeleopRouteState,
};
use std::process::{Child, Command, Stdio};
use std::sync::{Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

// ---------------------------------------------------------------------------
// End-to-end tests for the ruckig-based teleop router.
//
// The router runs a fixed-rate online trajectory generator: it seeds from the
// follower's reported state, then interpolates sparse leader targets into a
// smooth, jerk-limited high-rate follower command stream. These tests drive
// the router binary over real iceoryx2 joint topics and assert:
//   1. a sparse (low-rate) leader target produces a high-rate command stream
//      whose per-tick deltas respect the velocity limit and converges, and
//   2. a wedged (stuck) follower freezes the command within the tracking
//      error instead of letting it run away toward the leader.
// ---------------------------------------------------------------------------

type JointPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>;
type JointSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>;
type ControlPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, ControlEvent, ()>;
type ModePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;
type PosePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, Pose7, ()>;
type HealthSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopRouteHealth, ()>;

const CONTROL_RATE_HZ: f64 = 200.0;
const MAX_VELOCITY: f64 = 1.0;

struct JointTestPorts {
    _node: Node<ipc::Service>,
    leader_state_publisher: JointPublisher,
    follower_state_publisher: JointPublisher,
    follower_mode_publisher: Option<ModePublisher>,
    command_subscriber: JointSubscriber,
    control_publisher: ControlPublisher,
}

struct RelativeGroupTestPorts {
    _node: Node<ipc::Service>,
    leader_pose_publisher: PosePublisher,
    follower_pose_publisher: PosePublisher,
    health_subscriber: HealthSubscriber,
    control_publisher: ControlPublisher,
}

#[test]
fn relative_group_route_reports_healthy_after_pose_feedback() {
    let _guard = test_guard();
    let id = unique_id("relative_group_health");
    let config = relative_group_config(&id);
    let ports = create_relative_group_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let deadline = Instant::now() + Duration::from_secs(1);
    let mut timestamp_us = 1_u64;
    let mut healthy = false;
    while Instant::now() < deadline && !healthy {
        let pose = Pose7 {
            timestamp_us,
            values: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        };
        ports
            .leader_pose_publisher
            .send_copy(pose)
            .expect("leader pose publish");
        ports
            .follower_pose_publisher
            .send_copy(pose)
            .expect("follower pose publish");
        while let Some(sample) = ports
            .health_subscriber
            .receive()
            .expect("route health receive")
        {
            healthy |= sample.payload().state == TeleopRouteState::Healthy;
        }
        timestamp_us += 1;
        thread::sleep(Duration::from_millis(20));
    }

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));

    assert!(healthy, "relative group route never reported Healthy");
}

#[test]
fn router_interpolates_sparse_joint_targets_into_smooth_stream() {
    let _guard = test_guard();
    let id = unique_id("ruckig_smooth");
    // Huge tracking error -> the wedged-follower guard never trips, so the
    // trajectory is free to converge to the leader target.
    let config = joint_config(
        &id,
        MotionLimits::uniform(1, MAX_VELOCITY, 5.0, 50.0, 1000.0),
    );
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let mut next_ts = monotonic_ts();

    // Seed: follower reports the origin.
    publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
        .expect("follower seed publish");
    thread::sleep(Duration::from_millis(50));

    // One sparse leader target far from the follower.
    let target = 0.5_f64;
    publish_joint(&ports.leader_state_publisher, next_ts(), &[target])
        .expect("leader target publish");

    // Collect the command stream for ~1.2 s while keeping the follower sample
    // fresh (still at the origin; with a huge tracking error this does not
    // gate the trajectory) and re-publishing the leader target so the router
    // does not enter the stale deceleration path.
    let mut commands = Vec::new();
    let deadline = Instant::now() + Duration::from_millis(1200);
    let mut last_follower_refresh = Instant::now();
    let mut last_leader_refresh = Instant::now();
    while Instant::now() < deadline {
        while let Ok(Some(sample)) = ports.command_subscriber.receive() {
            commands.push(sample.payload().values[0]);
        }
        if last_follower_refresh.elapsed() >= Duration::from_millis(50) {
            publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
                .expect("follower refresh publish");
            last_follower_refresh = Instant::now();
        }
        if last_leader_refresh.elapsed() >= Duration::from_millis(200) {
            publish_joint(&ports.leader_state_publisher, next_ts(), &[target])
                .expect("leader refresh publish");
            last_leader_refresh = Instant::now();
        }
        thread::sleep(Duration::from_millis(2));
    }

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));

    // High-rate: a single 0.5 s collection at 200 Hz yields far more commands
    // than the one leader sample we published.
    assert!(
        commands.len() > 100,
        "expected a high-rate command stream, got {} samples",
        commands.len()
    );

    // Smoothness: every consecutive step respects the velocity limit (with a
    // small margin for the discrete control period and scheduling jitter).
    let dt = 1.0 / CONTROL_RATE_HZ;
    let max_step = MAX_VELOCITY * dt * 1.5 + 1e-3;
    for window in commands.windows(2) {
        let step = (window[1] - window[0]).abs();
        assert!(
            step <= max_step,
            "per-tick step {step} exceeded smooth bound {max_step}"
        );
    }

    // Convergence: the last command must have reached the leader target.
    let last = *commands.last().expect("at least one command");
    assert!(
        (last - target).abs() < 1e-2,
        "command did not converge to target: {last} vs {target}"
    );

    // Monotonic-ish approach: the stream should start near 0 and rise toward
    // the target without overshooting it meaningfully.
    let first = commands[0];
    assert!(
        first < 0.1,
        "stream should start near the follower seed: {first}"
    );
    let max_seen = commands.iter().cloned().fold(f64::MIN, f64::max);
    assert!(
        max_seen <= target + 1e-2,
        "command overshot the target: {max_seen}"
    );
}

#[test]
fn router_reseeds_from_follower_after_free_drive_transition() {
    let _guard = test_guard();
    let id = unique_id("ruckig_mode_reseed");
    let mut config = joint_config(&id, MotionLimits::uniform(1, MAX_VELOCITY, 5.0, 50.0, 0.02));
    config.follower_mode_info_topic = Some(format!("robot/{id}/follower/mode_info"));
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mode_publisher = ports
        .follower_mode_publisher
        .as_ref()
        .expect("mode publisher should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let mut next_ts = monotonic_ts();
    mode_publisher
        .send_copy(DeviceChannelMode::CommandFollowing)
        .expect("command-following mode publish");
    thread::sleep(Duration::from_millis(30));
    publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
        .expect("initial follower seed publish");
    publish_joint(&ports.leader_state_publisher, next_ts(), &[0.5])
        .expect("initial leader target publish");

    let initial_deadline = Instant::now() + Duration::from_millis(250);
    let mut saw_initial_command = false;
    while Instant::now() < initial_deadline {
        while let Some(sample) = ports
            .command_subscriber
            .receive()
            .expect("initial command receive")
        {
            saw_initial_command = true;
            let _ = sample;
        }
        publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
            .expect("initial follower refresh publish");
        publish_joint(&ports.leader_state_publisher, next_ts(), &[0.5])
            .expect("initial leader refresh publish");
        thread::sleep(Duration::from_millis(20));
    }
    assert!(
        saw_initial_command,
        "router never entered the initial trajectory"
    );

    mode_publisher
        .send_copy(DeviceChannelMode::FreeDrive)
        .expect("free-drive mode publish");
    thread::sleep(Duration::from_millis(40));
    drain_joint_commands(&ports.command_subscriber);

    // Simulate manually moving the arm while both fresh follower samples and
    // stale policy targets continue to arrive. Neither may update or escape
    // the router while the follower reports free-drive.
    let free_drive_deadline = Instant::now() + Duration::from_millis(150);
    while Instant::now() < free_drive_deadline {
        publish_joint(&ports.follower_state_publisher, next_ts(), &[1.0])
            .expect("free-drive follower publish");
        publish_joint(&ports.leader_state_publisher, next_ts(), &[0.5])
            .expect("free-drive stale leader publish");
        thread::sleep(Duration::from_millis(10));
        assert!(
            ports
                .command_subscriber
                .receive()
                .expect("free-drive command receive")
                .is_none(),
            "router published a command while follower was in free-drive"
        );
    }

    mode_publisher
        .send_copy(DeviceChannelMode::CommandFollowing)
        .expect("command-following re-entry publish");
    thread::sleep(Duration::from_millis(40));
    publish_joint(&ports.follower_state_publisher, next_ts(), &[1.0])
        .expect("post-transition follower seed publish");
    thread::sleep(Duration::from_millis(30));
    assert!(
        ports
            .command_subscriber
            .receive()
            .expect("pre-target command receive")
            .is_none(),
        "router reused a target from before command-following re-entry"
    );

    // The first post-transition target is intentionally farther from the
    // follower than max_tracking_error. That limit guards live trajectory
    // tracking; it must not reject a legitimate task target at mode re-entry.
    publish_joint(&ports.leader_state_publisher, next_ts(), &[0.5])
        .expect("post-transition target publish");
    let command_deadline = Instant::now() + Duration::from_millis(300);
    let first_command = loop {
        if let Some(sample) = ports
            .command_subscriber
            .receive()
            .expect("post-transition command receive")
        {
            break sample.payload().values[0];
        }
        assert!(
            Instant::now() < command_deadline,
            "router did not resume after fresh follower and leader samples"
        );
        thread::sleep(Duration::from_millis(1));
    };

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));

    assert!(
        (first_command - 1.0).abs() <= 0.01,
        "first command {first_command} did not start from the manually moved follower position"
    );
}

#[test]
fn router_halts_after_leader_stops() {
    let _guard = test_guard();
    let id = unique_id("ruckig_stale");
    let config = joint_config(
        &id,
        MotionLimits::uniform(1, MAX_VELOCITY, 5.0, 50.0, 1000.0),
    );
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let base_ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64;

    publish_joint(&ports.follower_state_publisher, base_ts, &[0.0]).expect("follower seed publish");
    thread::sleep(Duration::from_millis(50));

    // Simulate a moving leader, then stop publishing (policy disconnect).
    publish_joint(&ports.leader_state_publisher, base_ts, &[0.0]).expect("leader target publish");
    publish_joint(&ports.leader_state_publisher, base_ts + 250_000, &[0.05])
        .expect("leader target publish");
    publish_joint(&ports.leader_state_publisher, base_ts + 500_000, &[0.10])
        .expect("leader target publish");

    let mut tail = Vec::new();
    let deadline = Instant::now() + Duration::from_millis(1500);
    let mut last_follower_refresh = Instant::now();
    while Instant::now() < deadline {
        while let Ok(Some(sample)) = ports.command_subscriber.receive() {
            tail.push(sample.payload().values[0]);
            if tail.len() > 80 {
                tail.remove(0);
            }
        }
        if last_follower_refresh.elapsed() >= Duration::from_millis(50) {
            publish_joint(
                &ports.follower_state_publisher,
                base_ts + last_follower_refresh.elapsed().as_micros() as u64,
                &[0.0],
            )
            .expect("follower refresh publish");
            last_follower_refresh = Instant::now();
        }
        thread::sleep(Duration::from_millis(2));
    }

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));

    assert!(
        tail.len() >= 50,
        "expected enough tail samples, got {}",
        tail.len()
    );
    let tail_min = tail.iter().copied().fold(f64::INFINITY, f64::min);
    let tail_max = tail.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        tail_max - tail_min < 1e-2,
        "command kept drifting after leader stopped: span {}",
        tail_max - tail_min
    );
}

#[test]
fn router_freezes_command_for_wedged_follower() {
    let _guard = test_guard();
    let id = unique_id("ruckig_wedge");
    let tracking_error = 0.05_f64;
    let config = joint_config(
        &id,
        MotionLimits::uniform(1, MAX_VELOCITY, 5.0, 50.0, tracking_error),
    );
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let mut next_ts = monotonic_ts();

    // Seed and then keep the follower wedged at the origin.
    publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
        .expect("follower seed publish");
    thread::sleep(Duration::from_millis(50));

    // Leader jumps far away; the follower never moves.
    publish_joint(&ports.leader_state_publisher, next_ts(), &[1.0]).expect("leader target publish");

    let mut max_command = 0.0_f64;
    let deadline = Instant::now() + Duration::from_millis(1000);
    let mut last_follower_refresh = Instant::now();
    while Instant::now() < deadline {
        while let Ok(Some(sample)) = ports.command_subscriber.receive() {
            max_command = max_command.max(sample.payload().values[0]);
        }
        if last_follower_refresh.elapsed() >= Duration::from_millis(20) {
            publish_joint(&ports.follower_state_publisher, next_ts(), &[0.0])
                .expect("follower refresh publish");
            last_follower_refresh = Instant::now();
        }
        thread::sleep(Duration::from_millis(2));
    }

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));

    // The command must never lead the wedged follower (held at 0) by more than
    // the tracking error plus one control step.
    let bound = tracking_error + MAX_VELOCITY / CONTROL_RATE_HZ + 1e-2;
    assert!(
        max_command <= bound,
        "command ran away from wedged follower: {max_command} > {bound}"
    );
}

#[test]
fn disabled_smoothing_forwards_initially_close_target_immediately() {
    let _guard = test_guard();
    let id = unique_id("ruckig_direct_close");
    let mut config = joint_config(
        &id,
        MotionLimits::uniform(1, MAX_VELOCITY, 10.0, 100.0, 0.05),
    );
    config.ruckig_smoothing_enabled = false;
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let source_timestamp = 42_u64;
    publish_joint(&ports.leader_state_publisher, source_timestamp, &[0.1])
        .expect("leader target publish");
    thread::sleep(Duration::from_millis(20));
    assert!(
        ports
            .command_subscriber
            .receive()
            .expect("pre-feedback command receive")
            .is_none(),
        "router published before follower feedback arrived"
    );

    publish_joint(&ports.follower_state_publisher, 1, &[0.09]).expect("follower state publish");
    let deadline = Instant::now() + Duration::from_millis(200);
    let command = loop {
        if let Some(sample) = ports
            .command_subscriber
            .receive()
            .expect("direct command receive")
        {
            break *sample.payload();
        }
        assert!(
            Instant::now() < deadline,
            "initially-close target was not forwarded"
        );
        thread::sleep(Duration::from_millis(1));
    };
    assert_eq!(command.timestamp_us, source_timestamp);
    assert_eq!(command.values[0], 0.1);

    thread::sleep(Duration::from_millis(30));
    assert!(
        ports
            .command_subscriber
            .receive()
            .expect("idle command receive")
            .is_none(),
        "immediate direct path emitted a synthetic repeat"
    );

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));
}

#[test]
fn disabled_smoothing_aligns_then_forwards_fifo_without_repeats() {
    let _guard = test_guard();
    let id = unique_id("ruckig_hybrid");
    let mut config = joint_config(
        &id,
        MotionLimits::uniform(1, MAX_VELOCITY, 10.0, 100.0, 0.05),
    );
    config.ruckig_smoothing_enabled = false;
    let ports = create_joint_ports(&config).expect("ports should be created");
    let mut child = spawn_router(&config);
    thread::sleep(Duration::from_millis(250));

    let mut follower_ts = monotonic_ts();
    publish_joint(&ports.follower_state_publisher, follower_ts(), &[0.0])
        .expect("follower seed publish");

    let target = 0.5_f64;
    let mut leader_ts = 100_u64;
    publish_joint(&ports.leader_state_publisher, leader_ts, &[target])
        .expect("leader target publish");

    let deadline = Instant::now() + Duration::from_secs(3);
    let mut last_follower_refresh = Instant::now();
    let mut last_leader_refresh = Instant::now();
    let mut follower_position = 0.0;
    let mut smoothed_commands = Vec::new();
    let transition_timestamp = 'transition: loop {
        while let Some(sample) = ports.command_subscriber.receive().expect("command receive") {
            let command = *sample.payload();
            if command.timestamp_us < 1_000_000 {
                break 'transition command.timestamp_us;
            }
            follower_position = command.values[0];
            smoothed_commands.push(command.values[0]);
        }

        assert!(
            Instant::now() < deadline,
            "router did not finish startup alignment"
        );
        if last_follower_refresh.elapsed() >= Duration::from_millis(10) {
            publish_joint(
                &ports.follower_state_publisher,
                follower_ts(),
                &[follower_position],
            )
            .expect("follower refresh publish");
            last_follower_refresh = Instant::now();
        }
        if last_leader_refresh.elapsed() >= Duration::from_millis(100) {
            leader_ts += 1;
            publish_joint(&ports.leader_state_publisher, leader_ts, &[target])
                .expect("leader refresh publish");
            last_leader_refresh = Instant::now();
        }
        thread::sleep(Duration::from_millis(2));
    };

    assert!((100..=leader_ts).contains(&transition_timestamp));
    assert!(
        smoothed_commands.len() > 100,
        "expected startup ruckig stream, got {} commands",
        smoothed_commands.len()
    );
    assert!(
        smoothed_commands.first().is_some_and(|value| *value < 0.1),
        "far startup target was forwarded without alignment"
    );

    // Drain any refresh that was published immediately before the transition
    // but had not yet reached the router, then require true quiescence.
    thread::sleep(Duration::from_millis(30));
    while ports
        .command_subscriber
        .receive()
        .expect("in-flight command receive")
        .is_some()
    {}
    thread::sleep(Duration::from_millis(30));
    assert!(
        ports
            .command_subscriber
            .receive()
            .expect("idle command receive")
            .is_none(),
        "direct phase emitted a synthetic repeat"
    );

    // A burst is forwarded in arrival order. Duplicate source timestamps are
    // suppressed even if their values differ.
    for (timestamp_us, value) in [(10_001, 1.5), (10_002, -0.2), (10_002, 9.9), (10_003, 0.75)] {
        publish_joint(&ports.leader_state_publisher, timestamp_us, &[value])
            .expect("direct target publish");
    }
    let mut direct = Vec::new();
    let direct_deadline = Instant::now() + Duration::from_secs(2);
    while direct.len() < 3 && Instant::now() < direct_deadline {
        while let Some(sample) = ports
            .command_subscriber
            .receive()
            .expect("direct command receive")
        {
            let command = *sample.payload();
            direct.push((command.timestamp_us, command.values[0]));
        }
        if direct.len() < 3 {
            thread::sleep(Duration::from_millis(2));
        }
    }
    assert_eq!(direct, vec![(10_001, 1.5), (10_002, -0.2), (10_003, 0.75)]);

    thread::sleep(Duration::from_millis(30));
    assert!(
        ports
            .command_subscriber
            .receive()
            .expect("post-burst command receive")
            .is_none(),
        "direct phase repeated the last target"
    );

    send_shutdown(&ports.control_publisher);
    wait_for_exit(&mut child, Duration::from_secs(2));
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn binary_path() -> &'static str {
    env!("CARGO_BIN_EXE_rollio-teleop-router")
}

fn test_guard() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: OnceLock<Mutex<()>> = OnceLock::new();
    LOCK.get_or_init(|| Mutex::new(()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn unique_id(prefix: &str) -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    format!("{prefix}_{nanos}")
}

/// Monotonic timestamp generator so each leader/follower publish is treated as
/// a distinct sample even within a single millisecond.
fn monotonic_ts() -> impl FnMut() -> u64 {
    let mut tick = 1u64;
    move || {
        let value = tick;
        tick += 1;
        value
    }
}

fn joint_config(id: &str, follower_motion_limits: MotionLimits) -> TeleopRuntimeConfigV2 {
    TeleopRuntimeConfigV2 {
        process_id: format!("teleop.{id}"),
        leader_channel_id: format!("leader_{id}"),
        follower_channel_id: format!("follower_{id}"),
        leader_state_kind: RobotStateKind::JointPosition,
        leader_state_topic: format!("robot/{id}/leader/joint_position"),
        follower_command_kind: RobotCommandKind::JointPosition,
        follower_command_topic: format!("robot/{id}/follower/joint_position_cmd"),
        ruckig_smoothing_enabled: true,
        follower_state_kind: Some(RobotStateKind::JointPosition),
        follower_state_topic: Some(format!("robot/{id}/follower/joint_position")),
        follower_motion_limits,
        control_rate_hz: CONTROL_RATE_HZ,
        mapping: MappingStrategy::DirectJoint,
        joint_index_map: Vec::new(),
        joint_scales: Vec::new(),
        cartesian_base_transform: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_position_scales: [1.0; 3],
        cartesian_relative: false,
        leader_gate_topic: None,
        group_permit_topic: None,
        group_permit_timeout_ms: None,
        control_group_id: None,
        route_health_topic: None,
        cartesian_tool_alignment: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_orientation_frame: Default::default(),
        relative_hold_timeout_ms: 30,
        relative_fault_timeout_ms: 100,
        follower_mode_info_topic: None,
        command_defaults: ChannelCommandDefaults::default(),
        velocity_filter: LeaderVelocityFilterConfig::default(),
    }
}

fn relative_group_config(id: &str) -> TeleopRuntimeConfigV2 {
    TeleopRuntimeConfigV2 {
        process_id: format!("teleop.{id}"),
        leader_channel_id: format!("leader_{id}"),
        follower_channel_id: format!("follower_{id}"),
        leader_state_kind: RobotStateKind::Pose,
        leader_state_topic: format!("robot/{id}/leader/pose"),
        follower_command_kind: RobotCommandKind::EndPose,
        follower_command_topic: format!("robot/{id}/follower/end_pose_cmd"),
        ruckig_smoothing_enabled: false,
        follower_state_kind: Some(RobotStateKind::EndEffectorPose),
        follower_state_topic: Some(format!("robot/{id}/follower/end_effector_pose")),
        follower_motion_limits: MotionLimits::default(),
        control_rate_hz: CONTROL_RATE_HZ,
        mapping: MappingStrategy::Cartesian,
        joint_index_map: Vec::new(),
        joint_scales: Vec::new(),
        cartesian_base_transform: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_position_scales: [1.0; 3],
        cartesian_relative: true,
        leader_gate_topic: Some(format!("teleop/{id}/route/gate")),
        group_permit_topic: None,
        group_permit_timeout_ms: None,
        control_group_id: Some(format!("group_{id}")),
        route_health_topic: Some(format!("teleop/{id}/route/health")),
        cartesian_tool_alignment: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        cartesian_orientation_frame: Default::default(),
        relative_hold_timeout_ms: 30,
        relative_fault_timeout_ms: 100,
        follower_mode_info_topic: Some(format!("robot/{id}/follower/mode_info")),
        command_defaults: ChannelCommandDefaults::default(),
        velocity_filter: LeaderVelocityFilterConfig::default(),
    }
}

fn create_relative_group_ports(
    config: &TeleopRuntimeConfigV2,
) -> Result<RelativeGroupTestPorts, Box<dyn std::error::Error>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let leader_service_name: ServiceName = config.leader_state_topic.as_str().try_into()?;
    let leader_service = node
        .service_builder(&leader_service_name)
        .publish_subscribe::<Pose7>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let leader_pose_publisher = leader_service.publisher_builder().create()?;

    let follower_topic = config
        .follower_state_topic
        .as_deref()
        .expect("follower state topic");
    let follower_service_name: ServiceName = follower_topic.try_into()?;
    let follower_service = node
        .service_builder(&follower_service_name)
        .publish_subscribe::<Pose7>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let follower_pose_publisher = follower_service.publisher_builder().create()?;

    let health_topic = config
        .route_health_topic
        .as_deref()
        .expect("route health topic");
    let health_service_name: ServiceName = health_topic.try_into()?;
    let health_service = node
        .service_builder(&health_service_name)
        .publish_subscribe::<TeleopRouteHealth>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let health_subscriber = health_service.subscriber_builder().create()?;

    let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let control_service = node
        .service_builder(&control_service_name)
        .publish_subscribe::<ControlEvent>()
        .open_or_create()?;
    let control_publisher = control_service.publisher_builder().create()?;

    Ok(RelativeGroupTestPorts {
        _node: node,
        leader_pose_publisher,
        follower_pose_publisher,
        health_subscriber,
        control_publisher,
    })
}

fn create_joint_ports(
    config: &TeleopRuntimeConfigV2,
) -> Result<JointTestPorts, Box<dyn std::error::Error>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let leader_service_name: ServiceName = config.leader_state_topic.as_str().try_into()?;
    let leader_service = node
        .service_builder(&leader_service_name)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let leader_state_publisher = leader_service.publisher_builder().create()?;

    let follower_topic = config
        .follower_state_topic
        .as_deref()
        .expect("follower state topic");
    let follower_service_name: ServiceName = follower_topic.try_into()?;
    let follower_service = node
        .service_builder(&follower_service_name)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let follower_state_publisher = follower_service.publisher_builder().create()?;

    let command_service_name: ServiceName = config.follower_command_topic.as_str().try_into()?;
    let command_service = node
        .service_builder(&command_service_name)
        .publish_subscribe::<JointVector15>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    let command_subscriber = command_service.subscriber_builder().create()?;

    let follower_mode_publisher = config
        .follower_mode_info_topic
        .as_deref()
        .map(
            |topic| -> Result<ModePublisher, Box<dyn std::error::Error>> {
                let service_name: ServiceName = topic.try_into()?;
                let service = node
                    .service_builder(&service_name)
                    .publish_subscribe::<DeviceChannelMode>()
                    .max_publishers(16)
                    .max_subscribers(16)
                    .max_nodes(16)
                    .open_or_create()?;
                Ok(service.publisher_builder().create()?)
            },
        )
        .transpose()?;

    let control_service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let control_service = node
        .service_builder(&control_service_name)
        .publish_subscribe::<ControlEvent>()
        .open_or_create()?;
    let control_publisher = control_service.publisher_builder().create()?;

    Ok(JointTestPorts {
        _node: node,
        leader_state_publisher,
        follower_state_publisher,
        follower_mode_publisher,
        command_subscriber,
        control_publisher,
    })
}

fn spawn_router(config: &TeleopRuntimeConfigV2) -> Child {
    let config_toml = toml::to_string(config).expect("v2 config should serialize");
    Command::new(binary_path())
        .arg("run")
        .arg("--config-inline")
        .arg(config_toml)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("teleop router should start")
}

fn publish_joint(
    publisher: &JointPublisher,
    timestamp_us: u64,
    values: &[f64],
) -> Result<(), Box<dyn std::error::Error>> {
    publisher.send_copy(JointVector15::from_slice(timestamp_us, values))?;
    Ok(())
}

fn drain_joint_commands(subscriber: &JointSubscriber) {
    while subscriber
        .receive()
        .expect("command drain should succeed")
        .is_some()
    {}
}

fn send_shutdown(publisher: &ControlPublisher) {
    publisher
        .send_copy(ControlEvent::Shutdown)
        .expect("shutdown event should publish");
}

fn wait_for_exit(child: &mut Child, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if child.try_wait().expect("wait should succeed").is_some() {
            return;
        }
        thread::sleep(Duration::from_millis(10));
    }
    let _ = child.kill();
    let _ = child.wait();
    panic!("child did not exit within {timeout:?}");
}
