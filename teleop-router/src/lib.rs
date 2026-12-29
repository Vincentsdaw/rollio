use clap::{Args, Parser, Subcommand};
use iceoryx2::node::NodeWaitFailure;
use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_SERVICE, STATE_BUFFER, STATE_MAX_NODES, STATE_MAX_PUBLISHERS,
    STATE_MAX_SUBSCRIBERS,
};
use rollio_types::config::{
    CartesianOrientationFrame, ChannelCommandDefaults, LeaderVelocityFilterConfig, MappingStrategy,
    MotionLimits, RobotCommandKind, RobotStateKind, TeleopControlGroupRuntimeConfigV2,
    TeleopRuntimeConfigV2, DEFAULT_VELOCITY_FILTER_FLOOR_MS,
};
pub mod coordinator;

use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, JointMitCommand15, JointVector15, ParallelMitCommand2,
    ParallelVector2, Pose7, TeleopGate, TeleopRouteHealth, MAX_DOF, MAX_PARALLEL,
};
use ruckig::{InputParameter, OutputParameter, Ruckig};
use std::error::Error;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use thiserror::Error;

// ---------------------------------------------------------------------------
// Fallback kinematic limits.
//
// Every robot channel is required to report `motion_limits` via its
// `query --json` (see `rollio_types::config::MotionLimits`), so in practice
// these defaults are never used. They exist only as a last-resort guard if a
// teleop config is hand-built without follower limits, so the router still
// produces *bounded* motion instead of panicking or moving unbounded.
// ---------------------------------------------------------------------------
const DEFAULT_MAX_VELOCITY: f64 = 1.0;
const DEFAULT_MAX_ACCELERATION: f64 = 10.0;
const DEFAULT_MAX_JERK: f64 = 100.0;
const DEFAULT_MAX_TRACKING_ERROR: f64 = 0.5;
const DEFAULT_CART_LINEAR_VELOCITY: f64 = 1.0;
const DEFAULT_CART_LINEAR_ACCELERATION: f64 = 10.0;
const DEFAULT_CART_LINEAR_JERK: f64 = 100.0;
const DEFAULT_CART_ANGULAR_VELOCITY: f64 = 2.0;
const DEFAULT_CART_ANGULAR_ACCELERATION: f64 = 20.0;
const DEFAULT_CART_ANGULAR_JERK: f64 = 200.0;
const DEFAULT_CART_LINEAR_TRACKING_ERROR: f64 = 0.1;
const DEFAULT_CART_ANGULAR_TRACKING_ERROR: f64 = 0.2;
/// After this long without a fresh leader sample, latch the ruckig target to
/// the current trajectory state and command a jerk-limited deceleration to
/// rest in place instead of continuing toward the last leader waypoint.
const LEADER_STALE_TIMEOUT: Duration = Duration::from_millis(500);
const FOLLOWER_STALE_TIMEOUT: Duration = Duration::from_millis(500);
const ALIGNMENT_DWELL: Duration = Duration::from_secs(1);
const DIRECT_POLL_PERIOD: Duration = Duration::from_millis(1);
const HYBRID_STATUS_POLL_PERIOD: Duration = Duration::from_millis(50);

/// Denominator floor for the instantaneous leader-velocity estimate. Guards
/// against sub-millisecond / bunched leader samples blowing up `dz / dt`.
const LEADER_DT_FLOOR_S: f64 = 1e-3;

/// EMA smoothing factor for the running estimate of the leader sample interval
/// (used to auto-resolve the velocity filter's time constant).
const LEADER_INTERVAL_EMA_BETA: f64 = 0.2;

type ControlSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;
type GateSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopGate, ()>;
type ModeSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, DeviceChannelMode, ()>;

struct RelativePorts {
    gate_subscriber: GateSubscriber,
    mode_subscriber: ModeSubscriber,
}

#[derive(Debug)]
struct FollowerModeGate {
    required: bool,
    mode: Option<DeviceChannelMode>,
}

impl FollowerModeGate {
    fn new(required: bool) -> Self {
        Self {
            required,
            mode: None,
        }
    }

    fn observe(&mut self, mode: DeviceChannelMode) -> bool {
        let changed = self.mode != Some(mode);
        self.mode = Some(mode);
        changed
    }

    fn permits_commands(&self) -> bool {
        !self.required
            || matches!(
                self.mode,
                Some(DeviceChannelMode::Enabled | DeviceChannelMode::CommandFollowing)
            )
    }
}

type PermitSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopGate, ()>;
type HealthPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, TeleopRouteHealth, ()>;

struct GroupPorts {
    permit_subscriber: Option<PermitSubscriber>,
    health_publisher: Option<HealthPublisher>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PermitTransition {
    Unchanged,
    Disarmed,
    Rearmed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TargetDecision {
    Suppress,
    Accept,
}

#[derive(Debug, Clone)]
pub struct PermitLatch {
    permitted: bool,
    last_permit_sequence: Option<u64>,
    last_permit_seen_at: Option<Instant>,
    permit_timeout: Duration,
    target_timestamp_boundary: Option<u64>,
}

impl PermitLatch {
    pub fn new(permit_timeout: Duration) -> Self {
        Self {
            permitted: false,
            last_permit_sequence: None,
            last_permit_seen_at: None,
            permit_timeout,
            target_timestamp_boundary: None,
        }
    }

    pub fn observe_permit(&mut self, gate: TeleopGate, now: Instant) -> PermitTransition {
        if self
            .last_permit_sequence
            .is_some_and(|last| gate.sequence <= last)
        {
            return PermitTransition::Unchanged;
        }
        self.last_permit_sequence = Some(gate.sequence);
        self.last_permit_seen_at = Some(now);
        let permitted = gate.permits_motion();
        let transition = match (self.permitted, permitted) {
            (false, true) => PermitTransition::Rearmed,
            (true, false) => PermitTransition::Disarmed,
            _ => PermitTransition::Unchanged,
        };
        if transition != PermitTransition::Unchanged {
            let sequence_boundary = self.last_permit_sequence;
            self.target_timestamp_boundary =
                match (self.target_timestamp_boundary, sequence_boundary) {
                    (Some(boundary), Some(sequence)) => Some(boundary.max(sequence)),
                    (None, value) => value,
                    (value, None) => value,
                };
        }
        self.permitted = permitted;
        transition
    }

    pub fn observe_target(&mut self, timestamp_us: u64) {
        self.target_timestamp_boundary = Some(
            self.target_timestamp_boundary
                .map_or(timestamp_us, |boundary| boundary.max(timestamp_us)),
        );
    }

    pub fn observe_discarded_target(&mut self, timestamp_us: u64) {
        self.observe_target(timestamp_us);
    }

    pub fn target_decision(&self, timestamp_us: u64) -> TargetDecision {
        if !self.permitted
            || self
                .target_timestamp_boundary
                .is_some_and(|boundary| timestamp_us <= boundary)
        {
            TargetDecision::Suppress
        } else {
            TargetDecision::Accept
        }
    }

    pub fn may_publish(&self, now: Instant) -> bool {
        self.permitted
            && self
                .last_permit_seen_at
                .is_some_and(|seen| now.duration_since(seen) < self.permit_timeout)
    }

    fn disarm_on_timeout(&mut self, now: Instant) -> bool {
        if self.permitted
            && self
                .last_permit_seen_at
                .is_none_or(|seen| now.duration_since(seen) >= self.permit_timeout)
        {
            self.permitted = false;
            return true;
        }
        false
    }
}

#[derive(Debug, Error)]
pub enum TeleopRouterError {
    #[error("leader state only exposes {available} values, required source index {requested}")]
    LeaderValueOutOfRange { requested: usize, available: usize },
    #[error("cartesian forwarding requires pose payloads on both sides")]
    InvalidCartesianRoute,
}

#[derive(Parser, Debug)]
#[command(name = "rollio-teleop-router")]
#[command(about = "Leader-to-follower teleop command forwarding")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    Run(RunArgs),
    Coordinate(RunArgs),
}

#[derive(Args, Debug)]
struct RunArgs {
    #[arg(long, value_name = "PATH", conflicts_with = "config_inline")]
    config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    config_inline: Option<String>,
}

enum LeaderStateSubscriber {
    JointVector15(iceoryx2::port::subscriber::Subscriber<ipc::Service, JointVector15, ()>),
    ParallelVector2(iceoryx2::port::subscriber::Subscriber<ipc::Service, ParallelVector2, ()>),
    Pose7(iceoryx2::port::subscriber::Subscriber<ipc::Service, Pose7, ()>),
}

enum FollowerCommandPublisher {
    JointVector15(iceoryx2::port::publisher::Publisher<ipc::Service, JointVector15, ()>),
    JointMitCommand15(iceoryx2::port::publisher::Publisher<ipc::Service, JointMitCommand15, ()>),
    ParallelVector2(iceoryx2::port::publisher::Publisher<ipc::Service, ParallelVector2, ()>),
    ParallelMitCommand2(
        iceoryx2::port::publisher::Publisher<ipc::Service, ParallelMitCommand2, ()>,
    ),
    Pose7(iceoryx2::port::publisher::Publisher<ipc::Service, Pose7, ()>),
}

#[derive(Debug, Clone)]
enum LeaderState {
    Vector { timestamp_us: u64, values: Vec<f64> },
    Pose(Pose7),
}

#[derive(Debug)]
enum HybridPhase {
    Awaiting,
    Aligning {
        within_limits_since: Option<Instant>,
    },
    Direct {
        last_leader_timestamp_us: Option<u64>,
    },
}

impl HybridPhase {
    fn aligning() -> Self {
        Self::Aligning {
            within_limits_since: None,
        }
    }

    /// Record whether fresh leader/follower samples are within the startup
    /// tracking envelope. Returns true exactly once, on transition to Direct.
    fn observe_alignment(&mut self, now: Instant, ready: bool, leader_timestamp_us: u64) -> bool {
        let Self::Aligning {
            within_limits_since,
        } = self
        else {
            return false;
        };

        if !ready {
            *within_limits_since = None;
            return false;
        }

        let since = within_limits_since.get_or_insert(now);
        if now.duration_since(*since) < ALIGNMENT_DWELL {
            return false;
        }

        *self = Self::Direct {
            last_leader_timestamp_us: Some(leader_timestamp_us),
        };
        true
    }

    fn wait_period(&self, status_poll_period: Duration) -> Duration {
        match self {
            Self::Direct { .. } => DIRECT_POLL_PERIOD,
            Self::Awaiting | Self::Aligning { .. } => status_poll_period,
        }
    }
}

#[derive(Debug, Default)]
struct TimestampTracker {
    last_timestamp_us: Option<u64>,
    last_wall_instant: Option<Instant>,
}

impl TimestampTracker {
    fn observe(&mut self, timestamp_us: u64, now: Instant) -> bool {
        if self.last_timestamp_us == Some(timestamp_us) {
            return false;
        }
        self.last_timestamp_us = Some(timestamp_us);
        self.last_wall_instant = Some(now);
        true
    }

    fn last_timestamp_us(&self) -> Option<u64> {
        self.last_timestamp_us
    }

    fn last_wall_instant(&self) -> Option<Instant> {
        self.last_wall_instant
    }
}

#[derive(Debug)]
struct HybridLoopTiming {
    smoothing_period: Duration,
    next_smoothing_tick: Instant,
}

impl HybridLoopTiming {
    fn new(start: Instant, smoothing_period: Duration) -> Self {
        Self {
            smoothing_period,
            next_smoothing_tick: start,
        }
    }

    fn poll_period(&self) -> Duration {
        self.smoothing_period.min(HYBRID_STATUS_POLL_PERIOD)
    }

    fn smoothing_tick_due(&mut self, now: Instant) -> bool {
        if now < self.next_smoothing_tick {
            return false;
        }
        self.next_smoothing_tick = now + self.smoothing_period;
        true
    }
}

fn samples_are_fresh(
    now: Instant,
    last_leader: Option<Instant>,
    last_follower: Option<Instant>,
) -> bool {
    last_leader.is_some_and(|seen| now.duration_since(seen) < LEADER_STALE_TIMEOUT)
        && last_follower.is_some_and(|seen| now.duration_since(seen) < FOLLOWER_STALE_TIMEOUT)
}

pub fn run_cli() -> Result<(), Box<dyn Error>> {
    let cli = Cli::parse();
    match cli.command {
        Command::Run(args) => {
            let config = load_runtime_config(&args)?;
            run_router(config)
        }
        Command::Coordinate(args) => {
            let config = load_coordinator_config(&args)?;
            coordinator::run_coordinator(config)
        }
    }
}

fn load_runtime_config(args: &RunArgs) -> Result<TeleopRuntimeConfigV2, Box<dyn Error>> {
    match (&args.config, &args.config_inline) {
        (Some(path), None) => Ok(TeleopRuntimeConfigV2::from_file(path)?),
        (None, Some(inline)) => Ok(inline.parse::<TeleopRuntimeConfigV2>()?),
        (None, None) => Err("teleop router requires --config or --config-inline".into()),
        (Some(_), Some(_)) => Err("teleop router config flags are mutually exclusive".into()),
    }
}

fn load_coordinator_config(
    args: &RunArgs,
) -> Result<TeleopControlGroupRuntimeConfigV2, Box<dyn Error>> {
    match (&args.config, &args.config_inline) {
        (Some(path), None) => Ok(toml::from_str(&std::fs::read_to_string(path)?)?),
        (None, Some(inline)) => Ok(toml::from_str(inline)?),
        (None, None) => Err("teleop coordinator requires --config or --config-inline".into()),
        (Some(_), Some(_)) => Err("teleop coordinator config flags are mutually exclusive".into()),
    }
}

pub fn run_router(config: TeleopRuntimeConfigV2) -> Result<(), Box<dyn Error>> {
    config.validate()?;
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;

    let leader_state_subscriber =
        create_state_subscriber(&node, &config.leader_state_topic, config.leader_state_kind)?;
    let follower_state_subscriber = match (
        config.follower_state_kind,
        config.follower_state_topic.as_deref(),
    ) {
        (Some(kind), Some(topic)) => Some(create_state_subscriber(&node, topic, kind)?),
        _ => None,
    };
    let follower_command_publisher = create_command_publisher(
        &node,
        &config.follower_command_topic,
        config.follower_command_kind,
    )?;
    let control_subscriber = create_control_subscriber(&node)?;
    let relative_ports = if config.cartesian_relative {
        Some(create_relative_ports(&node, &config)?)
    } else {
        None
    };
    let follower_mode_subscriber = if !config.cartesian_relative && config.ruckig_smoothing_enabled
    {
        create_follower_mode_subscriber(&node, &config)?
    } else {
        None
    };
    let group_ports = create_group_ports(&node, &config)?;

    let rate_hz = if config.control_rate_hz.is_finite() && config.control_rate_hz > 0.0 {
        config.control_rate_hz
    } else {
        rollio_types::config::DEFAULT_TELEOP_CONTROL_RATE_HZ
    };
    let dt = 1.0 / rate_hz;
    let period = Duration::from_secs_f64(dt);

    eprintln!(
        "rollio-teleop-router: {} forwarding {} -> {} with {:?} (ruckig smoothing: {}, control rate: {:.1} Hz, follower seed: {}, follower mode gate: {})",
        config.process_id,
        config.leader_channel_id,
        config.follower_channel_id,
        config.mapping,
        config.ruckig_smoothing_enabled,
        rate_hz,
        follower_state_subscriber.is_some(),
        follower_mode_subscriber.is_some() || config.cartesian_relative,
    );

    if config.cartesian_relative {
        let follower_state_subscriber = follower_state_subscriber
            .as_ref()
            .ok_or("relative Cartesian teleop requires follower pose feedback")?;
        let relative_ports = relative_ports
            .as_ref()
            .ok_or("relative Cartesian teleop requires gate and mode topics")?;
        run_relative_direct_loop(
            &node,
            &config,
            &leader_state_subscriber,
            follower_state_subscriber,
            &follower_command_publisher,
            &control_subscriber,
            relative_ports,
            &group_ports,
            period,
        )?;
    } else if config.ruckig_smoothing_enabled {
        run_continuous_loop(
            &node,
            &config,
            &leader_state_subscriber,
            follower_state_subscriber.as_ref(),
            follower_mode_subscriber.as_ref(),
            &follower_command_publisher,
            &control_subscriber,
            &group_ports,
            dt,
            period,
        )?;
    } else {
        run_hybrid_loop(
            &node,
            &config,
            &leader_state_subscriber,
            follower_state_subscriber.as_ref(),
            &follower_command_publisher,
            &control_subscriber,
            &group_ports,
            dt,
            period,
        )?;
    }

    eprintln!(
        "rollio-teleop-router: {} shutdown complete",
        config.process_id
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_continuous_loop(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
    leader_state_subscriber: &LeaderStateSubscriber,
    follower_state_subscriber: Option<&LeaderStateSubscriber>,
    follower_mode_subscriber: Option<&ModeSubscriber>,
    follower_command_publisher: &FollowerCommandPublisher,
    control_subscriber: &ControlSubscriber,
    group_ports: &GroupPorts,
    dt: f64,
    period: Duration,
) -> Result<(), Box<dyn Error>> {
    let mut smoother = Smoother::new(config, dt);
    let mut follower_state: Option<LeaderState> = None;
    let mut last_leader_timestamp_us: Option<u64> = None;
    let mut last_leader_wall_instant: Option<Instant> = None;
    let mut mode_gate = FollowerModeGate::new(follower_mode_subscriber.is_some());
    let mut permit_latch = PermitLatch::new(Duration::from_millis(
        config.group_permit_timeout_ms.unwrap_or(100),
    ));
    let mut route_health = coordinator::RouteHealthTracker::new(LEADER_STALE_TIMEOUT);
    let mut health_sequence = 0u64;
    let mut health_due = Instant::now();

    loop {
        if drain_control_events(control_subscriber)? {
            break;
        }

        let now = Instant::now();
        let mode_changed = drain_follower_mode(follower_mode_subscriber, &mut mode_gate)?;
        if mode_changed {
            eprintln!(
                "rollio-teleop-router: {} follower mode -> {}; resetting trajectory state",
                config.process_id,
                mode_gate
                    .mode
                    .map(DeviceChannelMode::as_str)
                    .unwrap_or("unknown"),
            );
        }
        let permit_transition = drain_group_permit(
            group_ports.permit_subscriber.as_ref(),
            &mut permit_latch,
            now,
        )?;
        let permit_changed = matches!(
            permit_transition,
            PermitTransition::Disarmed | PermitTransition::Rearmed
        );
        if mode_changed || permit_changed {
            smoother = Smoother::new(config, dt);
            follower_state = None;
            last_leader_timestamp_us = None;
            last_leader_wall_instant = None;
            while let Some(state) = receive_state(leader_state_subscriber)? {
                if group_ports.health_publisher.is_some() {
                    route_health.observe_leader(now);
                }
                if permit_changed {
                    permit_latch.observe_discarded_target(state_timestamp_us(&state));
                }
            }
            if let Some(subscriber) = follower_state_subscriber {
                while let Some(_state) = receive_state(subscriber)? {
                    if group_ports.health_publisher.is_some() {
                        route_health.observe_follower(now);
                    }
                }
            }
            publish_route_health(
                group_ports.health_publisher.as_ref(),
                &route_health,
                now,
                &mut health_sequence,
                &mut health_due,
            )?;
            match node.wait(period) {
                Ok(()) => {}
                Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
            }
            continue;
        }
        if !mode_gate.permits_commands() {
            while let Some(_state) = receive_state(leader_state_subscriber)? {
                if group_ports.health_publisher.is_some() {
                    route_health.observe_leader(now);
                }
            }
            if let Some(subscriber) = follower_state_subscriber {
                while let Some(_state) = receive_state(subscriber)? {
                    if group_ports.health_publisher.is_some() {
                        route_health.observe_follower(now);
                    }
                }
            }
            publish_route_health(
                group_ports.health_publisher.as_ref(),
                &route_health,
                now,
                &mut health_sequence,
                &mut health_due,
            )?;
            match node.wait(period) {
                Ok(()) => {}
                Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
            }
            continue;
        }
        // Always keep the freshest follower sample for ruckig seeding and the
        // wedged-follower guard.
        if let Some(subscriber) = follower_state_subscriber {
            if let Some(state) = drain_latest_state(subscriber)? {
                if group_ports.health_publisher.is_some() {
                    route_health.observe_follower(now);
                }
                follower_state = Some(state);
            }
        }
        if !smoother.seeded() {
            if let Some(state) = follower_state.as_ref() {
                smoother.seed(state);
            }
        }

        // Update the ruckig target whenever the leader publishes a new sample.
        if let Some(state) = drain_latest_state(leader_state_subscriber)? {
            let timestamp_us = state_timestamp_us(&state);
            if group_ports.health_publisher.is_some() {
                route_health.observe_leader(now);
            }
            if last_leader_timestamp_us != Some(timestamp_us) {
                last_leader_timestamp_us = Some(timestamp_us);
                last_leader_wall_instant = Some(Instant::now());
                let target_allowed = config.group_permit_topic.is_none()
                    || permit_latch.target_decision(timestamp_us) == TargetDecision::Accept;
                if target_allowed {
                    permit_latch.observe_target(timestamp_us);
                }
                if target_allowed {
                    if let Some(forwarded) = map_leader_state(config, &state)? {
                        smoother.set_target(&forwarded, timestamp_us);
                    }
                }
            }
        }
        if last_leader_wall_instant.is_some_and(|t| t.elapsed() >= LEADER_STALE_TIMEOUT) {
            smoother.decelerate_to_stop();
        }

        // Run one control step and publish the interpolated command.
        let may_publish = config.group_permit_topic.is_none() || permit_latch.may_publish(now);
        if may_publish && smoother.ready() {
            if let Some(command) = smoother.tick(follower_state.as_ref()) {
                publish_command(follower_command_publisher, command)?;
            }
        }
        publish_route_health(
            group_ports.health_publisher.as_ref(),
            &route_health,
            now,
            &mut health_sequence,
            &mut health_due,
        )?;

        match node.wait(period) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
        }
    }

    Ok(())
}

#[derive(Debug, Default, PartialEq, Eq)]
struct RelativeGateEffect {
    stop: bool,
}

#[derive(Debug, Default)]
struct RelativeSampleEffect {
    target: Option<Pose7>,
    stop: bool,
}

/// Direct relative output deliberately has no velocity filter or trajectory
/// generator. It forwards the mapped relative target unchanged and
/// uses the latest follower pose as the stop/hold target.
#[derive(Debug, Default)]
struct RelativeDirectOutput {
    last_target: Option<Pose7>,
}

impl RelativeDirectOutput {
    fn forward_target(&mut self, target: Pose7) -> Pose7 {
        self.last_target = Some(target);
        target
    }

    fn hold(&mut self, follower: Option<Pose7>) -> Option<Pose7> {
        let target = follower.filter(pose_is_valid).or(self.last_target)?;
        self.last_target = Some(target);
        Some(target)
    }
}

#[derive(Clone, Copy)]
struct RelativeMappingOptions<'a> {
    alignment: &'a [f64; 7],
    orientation_frame: CartesianOrientationFrame,
    position_scales: &'a [f64; 3],
}

/// Clutch state for relative Cartesian teleoperation. Pose/gate matching uses
/// publisher timestamps, so a gate can never authorize a pose from another
/// SDK frame.
#[derive(Debug, Default)]
struct RelativeMapper {
    latest_pose: Option<Pose7>,
    latest_gate: Option<TeleopGate>,
    last_gate_sequence: Option<u64>,
    last_pair_timestamp_us: Option<u64>,
    last_pair_wall_instant: Option<Instant>,
    leader_anchor: Option<Pose7>,
    follower_anchor: Option<Pose7>,
    was_engaged: bool,
    requires_release: bool,
    stale_stop_issued: bool,
}

impl RelativeMapper {
    fn observe_pose(&mut self, pose: Pose7) {
        self.latest_pose = Some(pose);
    }

    fn observe_gate(&mut self, gate: TeleopGate) -> RelativeGateEffect {
        self.latest_gate = Some(gate);
        if self.last_gate_sequence == Some(gate.sequence) {
            return RelativeGateEffect::default();
        }
        self.last_gate_sequence = Some(gate.sequence);

        let mut effect = RelativeGateEffect::default();
        if gate.tracking_valid == 0 || gate.filter_valid == 0 {
            self.disarm();
            effect.stop = true;
        }
        effect
    }

    fn permits_command_publication(&self, follower_mode: Option<DeviceChannelMode>) -> bool {
        !self.requires_release
            && self.was_engaged
            && self.leader_anchor.is_some()
            && self.follower_anchor.is_some()
            && self.latest_gate.is_some_and(|gate| gate.permits_motion())
            && follower_mode == Some(DeviceChannelMode::CommandFollowing)
    }

    fn take_matching_sample(
        &mut self,
        follower: Option<Pose7>,
        follower_fresh: bool,
        follower_mode: Option<DeviceChannelMode>,
        mapping: RelativeMappingOptions<'_>,
        now: Instant,
    ) -> RelativeSampleEffect {
        let (Some(pose), Some(gate)) = (self.latest_pose, self.latest_gate) else {
            return RelativeSampleEffect::default();
        };
        if pose.timestamp_us != gate.timestamp_us
            || self.last_pair_timestamp_us == Some(pose.timestamp_us)
        {
            return RelativeSampleEffect::default();
        }

        self.last_pair_timestamp_us = Some(pose.timestamp_us);
        self.last_pair_wall_instant = Some(now);
        self.stale_stop_issued = false;

        if gate.tracking_valid == 0 || gate.filter_valid == 0 {
            self.disarm();
            return RelativeSampleEffect {
                target: None,
                stop: true,
            };
        }

        if !gate.permits_motion() {
            let stop = self.was_engaged;
            self.was_engaged = false;
            self.leader_anchor = None;
            self.follower_anchor = None;
            // A healthy disengaged frame acknowledges release after a fault.
            if gate.engaged == 0 {
                self.requires_release = false;
            }
            return RelativeSampleEffect { target: None, stop };
        }

        if self.requires_release {
            return RelativeSampleEffect::default();
        }
        if follower_mode != Some(DeviceChannelMode::CommandFollowing) {
            let stop = self.was_engaged;
            if gate.engaged != 0 {
                // A mode transition while grip remains held must not
                // silently re-arm teleop when command-following returns.
                self.disarm();
            } else {
                self.was_engaged = false;
                self.leader_anchor = None;
                self.follower_anchor = None;
            }
            return RelativeSampleEffect { target: None, stop };
        }
        if !follower_fresh || follower.is_none() {
            self.disarm();
            return RelativeSampleEffect {
                target: None,
                stop: true,
            };
        }

        let follower = follower.expect("follower checked above");
        if !pose_is_valid(&pose) || !pose_is_valid(&follower) {
            self.disarm();
            return RelativeSampleEffect {
                target: None,
                stop: true,
            };
        }

        if !self.was_engaged {
            self.leader_anchor = Some(pose);
            self.follower_anchor = Some(follower);
            self.was_engaged = true;
            let mut target = follower;
            target.timestamp_us = pose.timestamp_us;
            return RelativeSampleEffect {
                target: Some(target),
                stop: false,
            };
        }

        let (Some(leader_anchor), Some(follower_anchor)) =
            (self.leader_anchor, self.follower_anchor)
        else {
            self.disarm();
            return RelativeSampleEffect {
                target: None,
                stop: true,
            };
        };
        RelativeSampleEffect {
            target: Some(relative_cartesian_target(
                &leader_anchor,
                &pose,
                &follower_anchor,
                mapping.alignment,
                mapping.orientation_frame,
                mapping.position_scales,
            )),
            stop: false,
        }
    }

    fn stale_effect(
        &mut self,
        now: Instant,
        hold_timeout: Duration,
        fault_timeout: Duration,
    ) -> bool {
        let Some(last) = self.last_pair_wall_instant else {
            return false;
        };
        let age = now.duration_since(last);
        if age >= fault_timeout {
            self.disarm();
        }
        if age >= hold_timeout && !self.stale_stop_issued {
            self.stale_stop_issued = true;
            return true;
        }
        false
    }

    fn force_fault(&mut self) -> bool {
        let should_stop = self.was_engaged || !self.requires_release;
        self.disarm();
        should_stop
    }

    fn disarm(&mut self) {
        self.was_engaged = false;
        self.requires_release = true;
        self.leader_anchor = None;
        self.follower_anchor = None;
    }
}

#[allow(clippy::too_many_arguments)]
fn run_relative_direct_loop(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
    leader_state_subscriber: &LeaderStateSubscriber,
    follower_state_subscriber: &LeaderStateSubscriber,
    follower_command_publisher: &FollowerCommandPublisher,
    control_subscriber: &ControlSubscriber,
    ports: &RelativePorts,
    group_ports: &GroupPorts,
    period: Duration,
) -> Result<(), Box<dyn Error>> {
    let mut mapper = RelativeMapper::default();
    let mut output = RelativeDirectOutput::default();
    let mut follower_state: Option<LeaderState> = None;
    let mut follower_tracker = TimestampTracker::default();
    let mut follower_mode: Option<DeviceChannelMode> = None;
    let hold_timeout = Duration::from_millis(config.relative_hold_timeout_ms);
    let fault_timeout = Duration::from_millis(config.relative_fault_timeout_ms);
    let mut route_health = coordinator::RouteHealthTracker::new(LEADER_STALE_TIMEOUT);
    let mut health_sequence = 0u64;
    let mut health_due = Instant::now();

    loop {
        if drain_control_events(control_subscriber)? {
            break;
        }
        let now = Instant::now();
        let mut stop_requested = false;

        if let Some(state) = drain_latest_state(follower_state_subscriber)? {
            if group_ports.health_publisher.is_some() {
                route_health.observe_follower(now);
            }
            if follower_tracker.observe(state_timestamp_us(&state), now) {
                follower_state = Some(state);
            }
        }
        while let Some(sample) = ports.mode_subscriber.receive()? {
            follower_mode = Some(*sample.payload());
        }
        while let Some(sample) = ports.gate_subscriber.receive()? {
            let effect = mapper.observe_gate(*sample.payload());
            stop_requested |= effect.stop;
        }
        if let Some(LeaderState::Pose(pose)) = drain_latest_state(leader_state_subscriber)? {
            if group_ports.health_publisher.is_some() {
                route_health.observe_leader(now);
            }
            mapper.observe_pose(pose);
        }

        let follower_fresh = follower_tracker
            .last_wall_instant()
            .is_some_and(|seen| now.duration_since(seen) < fault_timeout);
        let follower_pose = follower_pose(follower_state.as_ref());
        let effect = mapper.take_matching_sample(
            follower_pose,
            follower_fresh,
            follower_mode,
            RelativeMappingOptions {
                alignment: &config.cartesian_tool_alignment,
                orientation_frame: config.cartesian_orientation_frame,
                position_scales: &config.cartesian_position_scales,
            },
            now,
        );
        stop_requested |= effect.stop;
        if let Some(target) = effect.target {
            if mapper.permits_command_publication(follower_mode) {
                let target = output.forward_target(target);
                publish_command(
                    follower_command_publisher,
                    ForwardedCommand::EndPose(target),
                )?;
            }
        }

        if mapper.stale_effect(now, hold_timeout, fault_timeout) {
            stop_requested = true;
        }
        if follower_tracker
            .last_wall_instant()
            .is_some_and(|seen| now.duration_since(seen) >= fault_timeout)
            && mapper.force_fault()
        {
            stop_requested = true;
        }

        let should_hold =
            stop_requested && follower_mode == Some(DeviceChannelMode::CommandFollowing);
        if should_hold {
            if let Some(target) = output.hold(follower_pose) {
                publish_command(
                    follower_command_publisher,
                    ForwardedCommand::EndPose(target),
                )?;
            }
        }

        publish_route_health(
            group_ports.health_publisher.as_ref(),
            &route_health,
            now,
            &mut health_sequence,
            &mut health_due,
        )?;

        match node.wait(period) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_hybrid_loop(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
    leader_state_subscriber: &LeaderStateSubscriber,
    follower_state_subscriber: Option<&LeaderStateSubscriber>,
    follower_command_publisher: &FollowerCommandPublisher,
    control_subscriber: &ControlSubscriber,
    group_ports: &GroupPorts,
    dt: f64,
    period: Duration,
) -> Result<(), Box<dyn Error>> {
    let mut phase = HybridPhase::Awaiting;
    let mut smoother = Smoother::new(config, dt);
    let mut timing = HybridLoopTiming::new(Instant::now(), period);
    let mut latest_target: Option<ForwardedCommand> = None;
    let mut follower_state: Option<LeaderState> = None;
    let mut leader_tracker = TimestampTracker::default();
    let mut follower_tracker = TimestampTracker::default();
    let mut permit_latch = PermitLatch::new(Duration::from_millis(
        config.group_permit_timeout_ms.unwrap_or(100),
    ));
    let mut route_health = coordinator::RouteHealthTracker::new(LEADER_STALE_TIMEOUT);
    let mut health_sequence = 0u64;
    let mut health_due = Instant::now();

    loop {
        if drain_control_events(control_subscriber)? {
            break;
        }

        let now = Instant::now();
        let permit_transition = drain_group_permit(
            group_ports.permit_subscriber.as_ref(),
            &mut permit_latch,
            now,
        )?;
        if matches!(
            permit_transition,
            PermitTransition::Disarmed | PermitTransition::Rearmed
        ) {
            phase = HybridPhase::Awaiting;
            smoother = Smoother::new(config, dt);
            timing = HybridLoopTiming::new(now, period);
            latest_target = None;
            follower_state = None;
            leader_tracker = TimestampTracker::default();
            follower_tracker = TimestampTracker::default();
            while let Some(state) = receive_state(leader_state_subscriber)? {
                if group_ports.health_publisher.is_some() {
                    route_health.observe_leader(now);
                }
                permit_latch.observe_discarded_target(state_timestamp_us(&state));
            }
            if let Some(subscriber) = follower_state_subscriber {
                while let Some(_state) = receive_state(subscriber)? {
                    if group_ports.health_publisher.is_some() {
                        route_health.observe_follower(now);
                    }
                }
            }
            publish_route_health(
                group_ports.health_publisher.as_ref(),
                &route_health,
                now,
                &mut health_sequence,
                &mut health_due,
            )?;
            match node.wait(period) {
                Ok(()) => {}
                Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
            }
            continue;
        }
        if matches!(phase, HybridPhase::Direct { .. }) {
            if let Some(subscriber) = follower_state_subscriber {
                if drain_latest_state(subscriber)?.is_some()
                    && group_ports.health_publisher.is_some()
                {
                    route_health.observe_follower(now);
                }
            }
        }

        if let HybridPhase::Direct {
            last_leader_timestamp_us,
        } = &mut phase
        {
            while let Some(state) = receive_state(leader_state_subscriber)? {
                if drain_control_events(control_subscriber)? {
                    return Ok(());
                }
                let timestamp_us = state_timestamp_us(&state);
                if *last_leader_timestamp_us == Some(timestamp_us) {
                    continue;
                }
                if group_ports.health_publisher.is_some() {
                    route_health.observe_leader(now);
                }
                let target_allowed = config.group_permit_topic.is_none()
                    || permit_latch.target_decision(timestamp_us) == TargetDecision::Accept;
                if target_allowed {
                    permit_latch.observe_target(timestamp_us);
                }
                if target_allowed
                    && (config.group_permit_topic.is_none() || permit_latch.may_publish(now))
                {
                    if let Some(command) = map_leader_state(config, &state)? {
                        publish_command(follower_command_publisher, command)?;
                    }
                }
                if target_allowed {
                    *last_leader_timestamp_us = Some(timestamp_us);
                }
            }
        } else {
            if let Some(subscriber) = follower_state_subscriber {
                if let Some(state) = drain_latest_state(subscriber)? {
                    if group_ports.health_publisher.is_some() {
                        route_health.observe_follower(now);
                    }
                    if follower_tracker.observe(state_timestamp_us(&state), now) {
                        follower_state = Some(state);
                    }
                }
            }

            if let Some(state) = drain_latest_state(leader_state_subscriber)? {
                let timestamp_us = state_timestamp_us(&state);
                if group_ports.health_publisher.is_some() {
                    route_health.observe_leader(now);
                }
                if leader_tracker.observe(timestamp_us, now) {
                    let target_allowed = config.group_permit_topic.is_none()
                        || permit_latch.target_decision(timestamp_us) == TargetDecision::Accept;
                    if target_allowed {
                        permit_latch.observe_target(timestamp_us);
                    }
                    if target_allowed {
                        if let Some(command) = map_leader_state(config, &state)? {
                            latest_target = Some(command);
                            if matches!(phase, HybridPhase::Aligning { .. }) {
                                smoother.set_target(&command, timestamp_us);
                            }
                        }
                    }
                }
            }

            if matches!(phase, HybridPhase::Awaiting)
                && (config.group_permit_topic.is_none() || permit_latch.may_publish(now))
            {
                if let (Some(target), Some(follower)) = (latest_target, follower_state.as_ref()) {
                    if samples_are_fresh(
                        now,
                        leader_tracker.last_wall_instant(),
                        follower_tracker.last_wall_instant(),
                    ) {
                        let timestamp_us = forwarded_timestamp_us(&target);
                        if feedback_dimensions_match(config, &target, follower) {
                            if within_tracking_error(
                                &target,
                                follower,
                                &config.follower_motion_limits,
                            ) {
                                publish_command(follower_command_publisher, target)?;
                                phase = HybridPhase::Direct {
                                    last_leader_timestamp_us: Some(timestamp_us),
                                };
                            } else {
                                smoother.seed(follower);
                                smoother.set_target(&target, timestamp_us);
                                phase = HybridPhase::aligning();
                            }
                        }
                    }
                }
            }

            if matches!(phase, HybridPhase::Aligning { .. }) {
                if leader_tracker
                    .last_wall_instant()
                    .is_some_and(|seen| now.duration_since(seen) >= LEADER_STALE_TIMEOUT)
                {
                    smoother.decelerate_to_stop();
                }

                let samples_fresh = samples_are_fresh(
                    now,
                    leader_tracker.last_wall_instant(),
                    follower_tracker.last_wall_instant(),
                );
                let feedback_compatible = match (latest_target.as_ref(), follower_state.as_ref()) {
                    (Some(target), Some(follower)) => {
                        feedback_dimensions_match(config, target, follower)
                    }
                    _ => false,
                };
                let close = feedback_compatible
                    && match (latest_target.as_ref(), follower_state.as_ref()) {
                        (Some(target), Some(follower)) => {
                            within_tracking_error(target, follower, &config.follower_motion_limits)
                        }
                        _ => false,
                    };
                let timestamp_us = leader_tracker.last_timestamp_us().unwrap_or(0);
                let entered_direct =
                    phase.observe_alignment(now, samples_fresh && close, timestamp_us);

                if entered_direct {
                    if let Some(target) = latest_target {
                        publish_command(follower_command_publisher, target)?;
                    }
                } else if (config.group_permit_topic.is_none() || permit_latch.may_publish(now))
                    && feedback_compatible
                    && smoother.ready()
                    && timing.smoothing_tick_due(now)
                {
                    if let Some(command) = smoother.tick(follower_state.as_ref()) {
                        publish_command(follower_command_publisher, command)?;
                    }
                }
            }
        }

        publish_route_health(
            group_ports.health_publisher.as_ref(),
            &route_health,
            now,
            &mut health_sequence,
            &mut health_due,
        )?;

        match node.wait(phase.wait_period(timing.poll_period())) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// Ruckig-based smoothing
// ---------------------------------------------------------------------------

/// Online trajectory generator that interpolates sparse leader targets into a
/// smooth, jerk-limited follower command stream. Dispatches between a
/// joint/parallel vector path and a cartesian (pose) path.
#[allow(clippy::large_enum_variant)]
enum Smoother {
    Vector(VectorSmoother),
    Cartesian(CartesianSmoother),
}

impl Smoother {
    fn new(config: &TeleopRuntimeConfigV2, dt: f64) -> Self {
        let requires_follower_seed = config.follower_state_topic.is_some();
        match config.follower_command_kind {
            RobotCommandKind::EndPose => Smoother::Cartesian(CartesianSmoother::new(
                config.follower_motion_limits.clone(),
                dt,
                requires_follower_seed,
                config.velocity_filter.clone(),
            )),
            kind => Smoother::Vector(VectorSmoother::new(
                config.follower_motion_limits.clone(),
                dt,
                requires_follower_seed,
                kind,
                config.command_defaults.clone(),
                config.velocity_filter.clone(),
            )),
        }
    }

    fn seed(&mut self, follower: &LeaderState) {
        match self {
            Smoother::Vector(s) => {
                if let Some(values) = follower_position_slice(Some(follower)) {
                    s.seed(values);
                }
            }
            Smoother::Cartesian(s) => {
                if let Some(pose) = follower_pose(Some(follower)) {
                    s.seed(&pose);
                }
            }
        }
    }

    fn seeded(&self) -> bool {
        match self {
            Smoother::Vector(s) => s.seeded,
            Smoother::Cartesian(s) => s.seeded,
        }
    }

    fn set_target(&mut self, command: &ForwardedCommand, timestamp_us: u64) {
        match self {
            Smoother::Vector(s) => {
                if let Some(values) = forwarded_vector(command) {
                    s.set_target(&values, timestamp_us);
                }
            }
            Smoother::Cartesian(s) => {
                if let Some(pose) = forwarded_pose(command) {
                    s.set_target(&pose, timestamp_us);
                }
            }
        }
    }

    fn decelerate_to_stop(&mut self) {
        match self {
            Smoother::Vector(s) => s.decelerate_to_stop(),
            Smoother::Cartesian(s) => s.decelerate_to_stop(),
        }
    }

    fn ready(&self) -> bool {
        match self {
            Smoother::Vector(s) => s.ready(),
            Smoother::Cartesian(s) => s.ready(),
        }
    }

    fn tick(&mut self, follower: Option<&LeaderState>) -> Option<ForwardedCommand> {
        match self {
            Smoother::Vector(s) => s.tick(follower_position_slice(follower)),
            Smoother::Cartesian(s) => s.tick(follower_pose(follower).as_ref()),
        }
    }
}

/// Build a per-DoF limit vector of length `dof`, taking driver-reported values
/// where present and falling back to `default` for missing / non-positive
/// entries.
fn limit_vec(values: &[f64], dof: usize, default: f64) -> Vec<f64> {
    (0..dof)
        .map(|i| {
            values
                .get(i)
                .copied()
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(default)
        })
        .collect()
}

fn resolved_cartesian_tracking_error(limits: &MotionLimits) -> (f64, f64) {
    let cart = limits.cartesian.as_ref();
    let linear = cart
        .map(|value| value.max_linear_tracking_error)
        .filter(|value| value.is_finite() && *value > 0.0)
        .unwrap_or(DEFAULT_CART_LINEAR_TRACKING_ERROR);
    let angular = cart
        .map(|value| value.max_angular_tracking_error)
        .filter(|value| value.is_finite() && *value > 0.0)
        .unwrap_or(DEFAULT_CART_ANGULAR_TRACKING_ERROR);
    (linear, angular)
}

fn within_tracking_error(
    target: &ForwardedCommand,
    follower: &LeaderState,
    limits: &MotionLimits,
) -> bool {
    if let (Some(target), Some(follower)) = (
        forwarded_vector(target),
        follower_position_slice(Some(follower)),
    ) {
        if follower.len() != target.len() {
            return false;
        }
        let max_error = limit_vec(
            &limits.max_tracking_error,
            target.len(),
            DEFAULT_MAX_TRACKING_ERROR,
        );
        return target
            .iter()
            .zip(follower)
            .zip(max_error)
            .all(|((&target, &follower), max_error)| (target - follower).abs() <= max_error);
    }

    if let (Some(target), Some(follower)) = (forwarded_pose(target), follower_pose(Some(follower)))
    {
        let (max_linear_error, max_angular_error) = resolved_cartesian_tracking_error(limits);
        let translation_gap = vec3_distance(&pose_position(&target), &pose_position(&follower));
        let mut target_quat = pose_quat(&target);
        let mut follower_quat = pose_quat(&follower);
        normalise_quat(&mut target_quat);
        normalise_quat(&mut follower_quat);
        let rotation_gap = quat_angle_between(&target_quat, &follower_quat);
        return translation_gap <= max_linear_error && rotation_gap <= max_angular_error;
    }

    false
}

fn feedback_dimensions_match(
    config: &TeleopRuntimeConfigV2,
    target: &ForwardedCommand,
    follower: &LeaderState,
) -> bool {
    if let (Some(target), Some(follower)) = (
        forwarded_vector(target),
        follower_position_slice(Some(follower)),
    ) {
        let reported_dof = config.follower_motion_limits.max_velocity.len();
        let route_dof = if reported_dof == 0 {
            target.len()
        } else {
            reported_dof
        };
        return target.len() == route_dof && follower.len() == route_dof;
    }

    forwarded_pose(target).is_some() && follower_pose(Some(follower)).is_some()
}

/// dt-aware EMA low-pass for the leader-velocity estimate fed to ruckig as the
/// target velocity.
///
/// The instantaneous estimate `(pos - prev) / dt` is noisy at high leader rates
/// (tiny per-sample displacement, jittery and occasionally sub-millisecond
/// `dt`), which makes ruckig lurch. This low-passes it with a time constant
/// `tau`, blending with `alpha = 1 - exp(-dt / tau)` so irregular sample
/// spacing is handled correctly. `tau` is either an explicit override or
/// auto-resolved to `max(floor, measured_leader_interval)` — the floor is what
/// provides smoothing at high rates while low rates stay responsive. The raw
/// estimate is clamped to the follower's per-axis velocity envelope.
struct LeaderVelocityFilter {
    tau_override_s: Option<f64>,
    floor_s: f64,
    max_vel: Vec<f64>,
    filtered: Vec<f64>,
    prev_pos: Vec<f64>,
    prev_ts_us: Option<u64>,
    meas_interval_s: Option<f64>,
}

impl LeaderVelocityFilter {
    fn new(config: &LeaderVelocityFilterConfig, dof: usize, max_vel: Vec<f64>) -> Self {
        let tau_override_s = config
            .time_constant_ms
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|ms| ms * 1e-3);
        let floor_ms = if config.floor_ms.is_finite() && config.floor_ms > 0.0 {
            config.floor_ms
        } else {
            DEFAULT_VELOCITY_FILTER_FLOOR_MS
        };
        Self {
            tau_override_s,
            floor_s: floor_ms * 1e-3,
            max_vel,
            filtered: vec![0.0; dof],
            prev_pos: vec![0.0; dof],
            prev_ts_us: None,
            meas_interval_s: None,
        }
    }

    /// Clear transient state so the next sample starts a fresh velocity ramp
    /// from zero (used on (re)seed and when the leader goes stale).
    fn reset(&mut self) {
        for v in self.filtered.iter_mut() {
            *v = 0.0;
        }
        self.prev_ts_us = None;
        self.meas_interval_s = None;
    }

    fn resolve_tau(&self) -> f64 {
        if let Some(tau) = self.tau_override_s {
            return tau;
        }
        let interval = self.meas_interval_s.unwrap_or(self.floor_s);
        self.floor_s.max(interval)
    }

    fn store_prev(&mut self, position: &[f64], timestamp_us: u64) {
        let dof = self.filtered.len();
        self.prev_pos.clear();
        self.prev_pos.extend_from_slice(position);
        self.prev_pos.resize(dof, 0.0);
        self.prev_ts_us = Some(timestamp_us);
    }

    /// Feed a new leader sample; returns the filtered per-axis velocity.
    fn update(&mut self, position: &[f64], timestamp_us: u64) -> &[f64] {
        let dof = self.filtered.len();
        match self.prev_ts_us {
            Some(prev_ts) if timestamp_us > prev_ts => {
                let dt = (timestamp_us - prev_ts) as f64 * 1e-6;
                let dt_den = dt.max(LEADER_DT_FLOOR_S);
                self.meas_interval_s = Some(match self.meas_interval_s {
                    Some(prev) => prev + LEADER_INTERVAL_EMA_BETA * (dt - prev),
                    None => dt,
                });
                let tau = self.resolve_tau();
                let alpha = 1.0 - (-dt / tau).exp();
                for i in 0..dof {
                    let cap = self.max_vel.get(i).copied().unwrap_or(f64::INFINITY);
                    let inst = ((position.get(i).copied().unwrap_or(0.0)
                        - self.prev_pos.get(i).copied().unwrap_or(0.0))
                        / dt_den)
                        .clamp(-cap, cap);
                    self.filtered[i] += alpha * (inst - self.filtered[i]);
                }
                self.store_prev(position, timestamp_us);
            }
            None => {
                for v in self.filtered.iter_mut() {
                    *v = 0.0;
                }
                self.store_prev(position, timestamp_us);
            }
            // Non-monotonic / duplicate timestamp: ignore, hold last estimate.
            Some(_) => {}
        }
        &self.filtered
    }
}

struct VectorEngine {
    ruckig: Ruckig,
    input: InputParameter,
    output: OutputParameter,
}

/// Joint / parallel smoother. Lazily sizes its ruckig engine to the follower
/// DoF (from the motion limits, else the first sample length).
struct VectorSmoother {
    limits: MotionLimits,
    dt: f64,
    requires_follower_seed: bool,
    kind: RobotCommandKind,
    command_defaults: ChannelCommandDefaults,
    engine: Option<VectorEngine>,
    dof: usize,
    max_velocity: Vec<f64>,
    max_tracking_error: Vec<f64>,
    seeded: bool,
    has_target: bool,
    last_position: Vec<f64>,
    velocity_filter_config: LeaderVelocityFilterConfig,
    velocity_filter: Option<LeaderVelocityFilter>,
}

impl VectorSmoother {
    fn new(
        limits: MotionLimits,
        dt: f64,
        requires_follower_seed: bool,
        kind: RobotCommandKind,
        command_defaults: ChannelCommandDefaults,
        velocity_filter_config: LeaderVelocityFilterConfig,
    ) -> Self {
        Self {
            limits,
            dt,
            requires_follower_seed,
            kind,
            command_defaults,
            engine: None,
            dof: 0,
            max_velocity: Vec::new(),
            max_tracking_error: Vec::new(),
            seeded: false,
            has_target: false,
            last_position: Vec::new(),
            velocity_filter_config,
            velocity_filter: None,
        }
    }

    fn ensure_engine(&mut self, sample_len: usize) {
        if self.engine.is_some() {
            return;
        }
        let dof = if !self.limits.max_velocity.is_empty() {
            self.limits.max_velocity.len()
        } else {
            sample_len.max(1)
        };
        self.dof = dof;
        self.max_velocity = limit_vec(&self.limits.max_velocity, dof, DEFAULT_MAX_VELOCITY);
        self.max_tracking_error = limit_vec(
            &self.limits.max_tracking_error,
            dof,
            DEFAULT_MAX_TRACKING_ERROR,
        );
        let mut input = InputParameter::new(dof);
        input.synchronization = ruckig::Synchronization::None;
        input.max_velocity = self.max_velocity.clone();
        input.max_acceleration =
            limit_vec(&self.limits.max_acceleration, dof, DEFAULT_MAX_ACCELERATION);
        input.max_jerk = limit_vec(&self.limits.max_jerk, dof, DEFAULT_MAX_JERK);
        self.last_position = vec![0.0; dof];
        self.velocity_filter = Some(LeaderVelocityFilter::new(
            &self.velocity_filter_config,
            dof,
            self.max_velocity.clone(),
        ));
        self.engine = Some(VectorEngine {
            ruckig: Ruckig::new_direct(dof, self.dt),
            input,
            output: OutputParameter::new_direct(dof),
        });
    }

    fn seed(&mut self, values: &[f64]) {
        self.ensure_engine(values.len());
        let dof = self.dof;
        if let Some(filter) = self.velocity_filter.as_mut() {
            filter.reset();
        }
        let engine = self.engine.as_mut().expect("engine initialized");
        for i in 0..dof {
            let v = values.get(i).copied().unwrap_or(0.0);
            engine.input.current_position[i] = v;
            engine.input.current_velocity[i] = 0.0;
            engine.input.current_acceleration[i] = 0.0;
            self.last_position[i] = v;
        }
        self.seeded = true;
    }

    fn set_target(&mut self, target: &[f64], timestamp_us: u64) {
        self.ensure_engine(target.len());
        let dof = self.dof;
        // Estimate target velocity (so a moving target tracks fluidly instead
        // of easing to a stop at every waypoint) via a dt-aware EMA low-pass of
        // the leader finite difference. This rejects the timing jitter / tiny
        // per-sample displacement that makes the raw 2-point estimate lurch at
        // high leader rates. Already clamped to the follower velocity envelope.
        {
            let filter = self
                .velocity_filter
                .as_mut()
                .expect("velocity filter initialized");
            let velocity = filter.update(target, timestamp_us);
            let engine = self.engine.as_mut().expect("engine initialized");
            for i in 0..dof {
                engine.input.target_position[i] = target.get(i).copied().unwrap_or(0.0);
                let pos_err = engine.input.target_position[i] - engine.input.current_position[i];
                let v_est = velocity.get(i).copied().unwrap_or(0.0);
                engine.input.target_velocity[i] = if pos_err == 0.0 || v_est * pos_err <= 0.0 {
                    0.0
                } else {
                    let dir = pos_err.signum();
                    let v0_same = (engine.input.current_velocity[i] * dir).max(0.0);
                    let a_max = engine.input.max_acceleration[i];
                    let distance = pos_err.abs();
                    // Leave half the acceleration budget for reaching the waypoint
                    // without a run-up in the opposite direction.
                    let v_cap = (v0_same * v0_same + a_max * distance).sqrt();
                    let speed = v_est.abs().min(v_cap);
                    if speed <= v0_same {
                        dir * speed
                    } else {
                        // Bound the time available to gain speed using the largest
                        // average speed of a symmetric jerk-limited ramp.
                        let ramp_time = 2.0 * distance / (v0_same + speed);
                        let j_max = engine.input.max_jerk[i];
                        let jerk_ramp_time = a_max / j_max;
                        let speed_gain = if ramp_time < 2.0 * jerk_ramp_time {
                            j_max * (0.5 * ramp_time).powi(2)
                        } else {
                            a_max * (ramp_time - jerk_ramp_time)
                        };
                        dir * speed.min(v0_same + speed_gain)
                    }
                };
            }
        }

        // Without a follower-state subscription we cannot ramp from the
        // follower's pose, so seed the trajectory at the first target (no
        // startup motion) the first time we see one.
        if !self.requires_follower_seed && !self.seeded {
            let dof = self.dof;
            let engine = self.engine.as_mut().expect("engine initialized");
            for i in 0..dof {
                engine.input.current_position[i] = engine.input.target_position[i];
                engine.input.current_velocity[i] = 0.0;
                engine.input.current_acceleration[i] = 0.0;
                self.last_position[i] = engine.input.current_position[i];
            }
            self.seeded = true;
        }
        self.has_target = true;
    }

    fn decelerate_to_stop(&mut self) {
        if let Some(filter) = self.velocity_filter.as_mut() {
            filter.reset();
        }
        if let Some(engine) = self.engine.as_mut() {
            let dof = self.dof;
            for i in 0..dof {
                engine.input.target_position[i] = engine.input.current_position[i];
                engine.input.target_velocity[i] = 0.0;
                engine.input.target_acceleration[i] = 0.0;
            }
        }
    }

    fn ready(&self) -> bool {
        self.seeded && self.has_target && self.engine.is_some()
    }

    fn tick(&mut self, follower: Option<&[f64]>) -> Option<ForwardedCommand> {
        let dof = self.dof;
        let engine = self.engine.as_mut()?;

        // Wedged-follower guard: if the command already leads the live follower
        // by more than the tracking error on any DoF, freeze the trajectory
        // (do not advance ruckig) and republish the held command. The follower
        // is only a one-sided gate, never fed back into the trajectory state.
        if let Some(follower) = follower {
            let wedged = (0..dof).any(|i| {
                let current = engine.input.current_position[i];
                let observed = follower.get(i).copied().unwrap_or(current);
                (current - observed).abs() > self.max_tracking_error[i]
            });
            if wedged {
                let velocities = vec![0.0; dof];
                return Some(build_vector_command(
                    self.kind,
                    &self.last_position,
                    &velocities,
                    &self.command_defaults,
                    now_us(),
                ));
            }
        }

        let result = engine.ruckig.update(&mut engine.input, &mut engine.output);
        let (positions, velocities) = match result {
            ruckig::Result::Working | ruckig::Result::Finished => {
                let positions = engine.output.new_position.clone();
                let velocities = engine.output.new_velocity.clone();
                engine.output.pass_to_input(&mut engine.input);
                self.last_position = positions.clone();
                (positions, velocities)
            }
            _ => (self.last_position.clone(), vec![0.0; dof]),
        };
        Some(build_vector_command(
            self.kind,
            &positions,
            &velocities,
            &self.command_defaults,
            now_us(),
        ))
    }
}

/// Cartesian (end-effector pose) smoother. Translation is a 3-DoF ruckig with
/// linear limits; orientation is a jerk-limited slerp driven by a 1-DoF ruckig
/// over the angle from a per-retarget anchor toward the target (angular
/// limits).
struct CartesianSmoother {
    limits: MotionLimits,
    dt: f64,
    requires_follower_seed: bool,
    trans: Option<VectorEngine>,
    orient: Option<VectorEngine>,
    max_linear_velocity: f64,
    max_linear_tracking_error: f64,
    max_angular_tracking_error: f64,
    anchor_q: [f64; 4],
    target_q: [f64; 4],
    orient_total: f64,
    current_q: [f64; 4],
    seeded: bool,
    has_target: bool,
    last_pose: Pose7,
    velocity_filter_config: LeaderVelocityFilterConfig,
    velocity_filter: Option<LeaderVelocityFilter>,
}

impl CartesianSmoother {
    fn new(
        limits: MotionLimits,
        dt: f64,
        requires_follower_seed: bool,
        velocity_filter_config: LeaderVelocityFilterConfig,
    ) -> Self {
        Self {
            limits,
            dt,
            requires_follower_seed,
            trans: None,
            orient: None,
            max_linear_velocity: DEFAULT_CART_LINEAR_VELOCITY,
            max_linear_tracking_error: DEFAULT_CART_LINEAR_TRACKING_ERROR,
            max_angular_tracking_error: DEFAULT_CART_ANGULAR_TRACKING_ERROR,
            anchor_q: [0.0, 0.0, 0.0, 1.0],
            target_q: [0.0, 0.0, 0.0, 1.0],
            orient_total: 0.0,
            current_q: [0.0, 0.0, 0.0, 1.0],
            seeded: false,
            has_target: false,
            last_pose: Pose7::default(),
            velocity_filter_config,
            velocity_filter: None,
        }
    }

    fn ensure_engines(&mut self) {
        if self.trans.is_some() {
            return;
        }
        let cart = self.limits.cartesian.clone().unwrap_or_default();
        let pick = |value: f64, default: f64| {
            if value.is_finite() && value > 0.0 {
                value
            } else {
                default
            }
        };
        self.max_linear_velocity = pick(cart.max_linear_velocity, DEFAULT_CART_LINEAR_VELOCITY);
        (
            self.max_linear_tracking_error,
            self.max_angular_tracking_error,
        ) = resolved_cartesian_tracking_error(&self.limits);

        let mut trans_input = InputParameter::new(3);
        trans_input.max_velocity = vec![self.max_linear_velocity; 3];
        trans_input.max_acceleration = vec![
            pick(
                cart.max_linear_acceleration,
                DEFAULT_CART_LINEAR_ACCELERATION
            );
            3
        ];
        trans_input.max_jerk = vec![pick(cart.max_linear_jerk, DEFAULT_CART_LINEAR_JERK); 3];
        self.trans = Some(VectorEngine {
            ruckig: Ruckig::new_direct(3, self.dt),
            input: trans_input,
            output: OutputParameter::new_direct(3),
        });
        self.velocity_filter = Some(LeaderVelocityFilter::new(
            &self.velocity_filter_config,
            3,
            vec![self.max_linear_velocity; 3],
        ));

        let mut orient_input = InputParameter::new(1);
        orient_input.max_velocity = vec![pick(
            cart.max_angular_velocity,
            DEFAULT_CART_ANGULAR_VELOCITY,
        )];
        orient_input.max_acceleration = vec![pick(
            cart.max_angular_acceleration,
            DEFAULT_CART_ANGULAR_ACCELERATION,
        )];
        orient_input.max_jerk = vec![pick(cart.max_angular_jerk, DEFAULT_CART_ANGULAR_JERK)];
        self.orient = Some(VectorEngine {
            ruckig: Ruckig::new_direct(1, self.dt),
            input: orient_input,
            output: OutputParameter::new_direct(1),
        });
    }

    fn seed(&mut self, pose: &Pose7) {
        self.ensure_engines();
        let position = pose_position(pose);
        let mut quat = pose_quat(pose);
        normalise_quat(&mut quat);
        if let Some(trans) = self.trans.as_mut() {
            trans.input.current_position[..3].copy_from_slice(&position);
            trans.input.current_velocity[..3].fill(0.0);
            trans.input.current_acceleration[..3].fill(0.0);
        }
        if let Some(orient) = self.orient.as_mut() {
            orient.input.current_position[0] = 0.0;
            orient.input.current_velocity[0] = 0.0;
            orient.input.current_acceleration[0] = 0.0;
        }
        if let Some(filter) = self.velocity_filter.as_mut() {
            filter.reset();
        }
        self.current_q = quat;
        self.anchor_q = quat;
        self.target_q = quat;
        self.orient_total = 0.0;
        self.last_pose = *pose;
        self.seeded = true;
    }

    fn set_target(&mut self, pose: &Pose7, timestamp_us: u64) {
        self.ensure_engines();
        let position = pose_position(pose);
        let mut quat = pose_quat(pose);
        normalise_quat(&mut quat);

        // dt-aware EMA low-pass of the translation finite difference (same
        // rationale as VectorSmoother): rejects timing jitter / tiny per-sample
        // displacement that makes the raw estimate lurch at high leader rates.
        // Already clamped to the cartesian linear-velocity envelope.
        {
            let filter = self
                .velocity_filter
                .as_mut()
                .expect("velocity filter initialized");
            let velocity = filter.update(&position, timestamp_us);
            if let Some(trans) = self.trans.as_mut() {
                trans.input.target_position[..3].copy_from_slice(&position);
                for i in 0..3 {
                    trans.input.target_velocity[i] = velocity.get(i).copied().unwrap_or(0.0);
                }
            }
        }

        // Re-anchor the orientation slerp at the current orientation and aim at
        // the new target. Resetting the travelled angle to zero (while keeping
        // the angular velocity for continuity) keeps the published orientation
        // continuous across retargets.
        let aligned = quat_align_shortest(&quat, &self.current_q);
        self.anchor_q = self.current_q;
        self.target_q = aligned;
        self.orient_total = quat_angle_between(&self.current_q, &aligned);
        if let Some(orient) = self.orient.as_mut() {
            orient.input.current_position[0] = 0.0;
            orient.input.current_acceleration[0] = 0.0;
            orient.input.target_position[0] = self.orient_total;
            orient.input.target_velocity[0] = 0.0;
        }

        if !self.requires_follower_seed && !self.seeded {
            if let Some(trans) = self.trans.as_mut() {
                trans.input.current_position[..3].copy_from_slice(&position);
                trans.input.current_velocity[..3].fill(0.0);
                trans.input.current_acceleration[..3].fill(0.0);
            }
            self.current_q = aligned;
            self.anchor_q = aligned;
            self.target_q = aligned;
            self.orient_total = 0.0;
            if let Some(orient) = self.orient.as_mut() {
                orient.input.current_position[0] = 0.0;
                orient.input.current_velocity[0] = 0.0;
                orient.input.target_position[0] = 0.0;
            }
            self.last_pose = pose_from_parts(&position, &aligned, 0);
            self.seeded = true;
        }
        self.has_target = true;
    }

    fn decelerate_to_stop(&mut self) {
        if let Some(filter) = self.velocity_filter.as_mut() {
            filter.reset();
        }
        if let Some(trans) = self.trans.as_mut() {
            for i in 0..3 {
                trans.input.target_position[i] = trans.input.current_position[i];
                trans.input.target_velocity[i] = 0.0;
                trans.input.target_acceleration[i] = 0.0;
            }
        }
        if let Some(orient) = self.orient.as_mut() {
            orient.input.target_position[0] = orient.input.current_position[0];
            orient.input.target_velocity[0] = 0.0;
            orient.input.target_acceleration[0] = 0.0;
        }
        self.anchor_q = self.current_q;
        self.target_q = self.current_q;
        self.orient_total = 0.0;
    }

    fn ready(&self) -> bool {
        self.seeded && self.has_target && self.trans.is_some() && self.orient.is_some()
    }

    fn tick(&mut self, follower: Option<&Pose7>) -> Option<ForwardedCommand> {
        let current_p = {
            let trans = self.trans.as_ref()?;
            [
                trans.input.current_position[0],
                trans.input.current_position[1],
                trans.input.current_position[2],
            ]
        };

        // Wedged-follower guard on both translation and rotation.
        if let Some(follower) = follower {
            let follower_p = pose_position(follower);
            let follower_q = quat_align_shortest(&pose_quat(follower), &self.current_q);
            let trans_gap = vec3_distance(&current_p, &follower_p);
            let rot_gap = quat_angle_between(&self.current_q, &follower_q);
            if trans_gap > self.max_linear_tracking_error
                || rot_gap > self.max_angular_tracking_error
            {
                return Some(ForwardedCommand::EndPose(Pose7 {
                    timestamp_us: now_us(),
                    values: self.last_pose.values,
                }));
            }
        }

        let position = {
            let trans = self.trans.as_mut().expect("translation engine");
            match trans.ruckig.update(&mut trans.input, &mut trans.output) {
                ruckig::Result::Working | ruckig::Result::Finished => {
                    let position = [
                        trans.output.new_position[0],
                        trans.output.new_position[1],
                        trans.output.new_position[2],
                    ];
                    trans.output.pass_to_input(&mut trans.input);
                    position
                }
                _ => current_p,
            }
        };

        let fraction = {
            let orient = self.orient.as_mut().expect("orientation engine");
            if self.orient_total <= f64::EPSILON {
                1.0
            } else {
                match orient.ruckig.update(&mut orient.input, &mut orient.output) {
                    ruckig::Result::Working | ruckig::Result::Finished => {
                        let travelled = orient.output.new_position[0];
                        orient.output.pass_to_input(&mut orient.input);
                        (travelled / self.orient_total).clamp(0.0, 1.0)
                    }
                    _ => 1.0,
                }
            }
        };
        let quat = quat_slerp(&self.anchor_q, &self.target_q, fraction);
        self.current_q = quat;

        let pose = pose_from_parts(&position, &quat, now_us());
        self.last_pose = pose;
        Some(ForwardedCommand::EndPose(pose))
    }
}

fn now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0)
}

fn build_vector_command(
    kind: RobotCommandKind,
    positions: &[f64],
    velocities: &[f64],
    defaults: &ChannelCommandDefaults,
    timestamp_us: u64,
) -> ForwardedCommand {
    match kind {
        RobotCommandKind::JointPosition => {
            ForwardedCommand::JointPosition(JointVector15::from_slice(timestamp_us, positions))
        }
        RobotCommandKind::JointMit => {
            let len = positions.len().min(MAX_DOF);
            let mut command = JointMitCommand15 {
                timestamp_us,
                len: len as u32,
                ..JointMitCommand15::default()
            };
            command.position[..len].copy_from_slice(&positions[..len]);
            for i in 0..len {
                command.velocity[i] = velocities.get(i).copied().unwrap_or(0.0);
                command.kp[i] = defaults.joint_mit_kp.get(i).copied().unwrap_or(0.0);
                command.kd[i] = defaults.joint_mit_kd.get(i).copied().unwrap_or(0.0);
            }
            ForwardedCommand::JointMit(command)
        }
        RobotCommandKind::ParallelPosition => {
            ForwardedCommand::ParallelPosition(ParallelVector2::from_slice(timestamp_us, positions))
        }
        RobotCommandKind::ParallelMit => {
            let len = positions.len().min(MAX_PARALLEL);
            let mut command = ParallelMitCommand2 {
                timestamp_us,
                len: len as u32,
                ..ParallelMitCommand2::default()
            };
            command.position[..len].copy_from_slice(&positions[..len]);
            for i in 0..len {
                command.velocity[i] = velocities.get(i).copied().unwrap_or(0.0);
                command.kp[i] = defaults.parallel_mit_kp.get(i).copied().unwrap_or(0.0);
                command.kd[i] = defaults.parallel_mit_kd.get(i).copied().unwrap_or(0.0);
            }
            ForwardedCommand::ParallelMit(command)
        }
        RobotCommandKind::EndPose => {
            // The cartesian smoother handles EndPose; a vector smoother is
            // never constructed for it. Fall back to a position payload so the
            // type system is satisfied without panicking in release builds.
            ForwardedCommand::JointPosition(JointVector15::from_slice(timestamp_us, positions))
        }
    }
}

fn pose_from_parts(position: &[f64; 3], quat: &[f64; 4], timestamp_us: u64) -> Pose7 {
    let mut pose = Pose7 {
        timestamp_us,
        values: [0.0; 7],
    };
    write_pose(&mut pose, position, quat);
    pose
}

fn vec3_distance(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn follower_position_slice(state: Option<&LeaderState>) -> Option<&[f64]> {
    match state? {
        LeaderState::Vector { values, .. } => Some(values.as_slice()),
        LeaderState::Pose(_) => None,
    }
}

fn follower_pose(state: Option<&LeaderState>) -> Option<Pose7> {
    match state? {
        LeaderState::Pose(pose) => Some(*pose),
        LeaderState::Vector { .. } => None,
    }
}

/// Read the joint/parallel target values out of a forwarded command.
fn forwarded_vector(command: &ForwardedCommand) -> Option<Vec<f64>> {
    match command {
        ForwardedCommand::JointPosition(payload) => {
            let len = payload.len as usize;
            Some(payload.values[..len].to_vec())
        }
        ForwardedCommand::JointMit(payload) => {
            let len = payload.len as usize;
            Some(payload.position[..len].to_vec())
        }
        ForwardedCommand::ParallelPosition(payload) => {
            let len = payload.len as usize;
            Some(payload.values[..len].to_vec())
        }
        ForwardedCommand::ParallelMit(payload) => {
            let len = payload.len as usize;
            Some(payload.position[..len].to_vec())
        }
        ForwardedCommand::EndPose(_) => None,
    }
}

fn forwarded_pose(command: &ForwardedCommand) -> Option<Pose7> {
    match command {
        ForwardedCommand::EndPose(pose) => Some(*pose),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Cartesian helpers
//
// `Pose7.values` layout is `[x, y, z, qx, qy, qz, qw]` (w-last quaternion
// convention, see `robots/airbot_play_rust/src/bin/device.rs`).
// ---------------------------------------------------------------------------

fn pose_position(p: &Pose7) -> [f64; 3] {
    [p.values[0], p.values[1], p.values[2]]
}

fn pose_quat(p: &Pose7) -> [f64; 4] {
    [p.values[3], p.values[4], p.values[5], p.values[6]]
}

fn write_pose(p: &mut Pose7, position: &[f64; 3], quat: &[f64; 4]) {
    p.values[0] = position[0];
    p.values[1] = position[1];
    p.values[2] = position[2];
    p.values[3] = quat[0];
    p.values[4] = quat[1];
    p.values[5] = quat[2];
    p.values[6] = quat[3];
}

fn quat_dot(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
}

/// Flip the sign of `target` if it lies on the opposite hemisphere from
/// `reference`, so subsequent slerp/error computations follow the short path.
fn quat_align_shortest(target: &[f64; 4], reference: &[f64; 4]) -> [f64; 4] {
    if quat_dot(target, reference) < 0.0 {
        [-target[0], -target[1], -target[2], -target[3]]
    } else {
        *target
    }
}

/// Angle (rad) between two unit quaternions on the same hemisphere.
fn quat_angle_between(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let cos_half = quat_dot(a, b).clamp(-1.0, 1.0);
    2.0 * cos_half.abs().min(1.0).acos()
}

/// Standard spherical linear interpolation. `t` is clamped to `[0, 1]`.
fn quat_slerp(from: &[f64; 4], to: &[f64; 4], t: f64) -> [f64; 4] {
    let t = t.clamp(0.0, 1.0);
    let dot = quat_dot(from, to).clamp(-1.0, 1.0);
    if dot.abs() > 0.9995 {
        let mut out = [
            from[0] + t * (to[0] - from[0]),
            from[1] + t * (to[1] - from[1]),
            from[2] + t * (to[2] - from[2]),
            from[3] + t * (to[3] - from[3]),
        ];
        normalise_quat(&mut out);
        return out;
    }
    let theta = dot.acos();
    let sin_theta = theta.sin();
    let s_from = ((1.0 - t) * theta).sin() / sin_theta;
    let s_to = (t * theta).sin() / sin_theta;
    let mut out = [
        s_from * from[0] + s_to * to[0],
        s_from * from[1] + s_to * to[1],
        s_from * from[2] + s_to * to[2],
        s_from * from[3] + s_to * to[3],
    ];
    normalise_quat(&mut out);
    out
}

fn normalise_quat(q: &mut [f64; 4]) {
    let max_abs = q.iter().map(|value| value.abs()).fold(0.0, f64::max);
    if max_abs > 0.0 {
        let scaled = [
            q[0] / max_abs,
            q[1] / max_abs,
            q[2] / max_abs,
            q[3] / max_abs,
        ];
        let scaled_norm = scaled.iter().map(|value| value * value).sum::<f64>().sqrt();
        q[0] = scaled[0] / scaled_norm;
        q[1] = scaled[1] / scaled_norm;
        q[2] = scaled[2] / scaled_norm;
        q[3] = scaled[3] / scaled_norm;
    }
}

fn quat_multiply(a: &[f64; 4], b: &[f64; 4]) -> [f64; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn quat_rotate_vector(q: &[f64; 4], vector: &[f64; 3]) -> [f64; 3] {
    let twice_cross = [
        2.0 * (q[1] * vector[2] - q[2] * vector[1]),
        2.0 * (q[2] * vector[0] - q[0] * vector[2]),
        2.0 * (q[0] * vector[1] - q[1] * vector[0]),
    ];
    let cross_again = [
        q[1] * twice_cross[2] - q[2] * twice_cross[1],
        q[2] * twice_cross[0] - q[0] * twice_cross[2],
        q[0] * twice_cross[1] - q[1] * twice_cross[0],
    ];
    [
        vector[0] + q[3] * twice_cross[0] + cross_again[0],
        vector[1] + q[3] * twice_cross[1] + cross_again[1],
        vector[2] + q[3] * twice_cross[2] + cross_again[2],
    ]
}

fn pose_is_valid(pose: &Pose7) -> bool {
    if pose.values.iter().any(|value| !value.is_finite()) {
        return false;
    }
    let quat = pose_quat(pose);
    quat.iter().map(|value| value * value).sum::<f64>() > f64::EPSILON
}

fn pose_inverse(pose: &Pose7) -> Pose7 {
    let mut quat = pose_quat(pose);
    normalise_quat(&mut quat);
    let inverse_quat = [-quat[0], -quat[1], -quat[2], quat[3]];
    let position = pose_position(pose);
    let inverse_position =
        quat_rotate_vector(&inverse_quat, &[-position[0], -position[1], -position[2]]);
    pose_from_parts(&inverse_position, &inverse_quat, pose.timestamp_us)
}

fn pose_compose(left: &Pose7, right: &Pose7, timestamp_us: u64) -> Pose7 {
    let mut left_quat = pose_quat(left);
    let mut right_quat = pose_quat(right);
    normalise_quat(&mut left_quat);
    normalise_quat(&mut right_quat);
    let left_position = pose_position(left);
    let rotated_right = quat_rotate_vector(&left_quat, &pose_position(right));
    let position = [
        left_position[0] + rotated_right[0],
        left_position[1] + rotated_right[1],
        left_position[2] + rotated_right[2],
    ];
    let mut quat = quat_multiply(&left_quat, &right_quat);
    normalise_quat(&mut quat);
    pose_from_parts(&position, &quat, timestamp_us)
}

fn relative_cartesian_target(
    leader_anchor: &Pose7,
    leader_current: &Pose7,
    follower_anchor: &Pose7,
    alignment: &[f64; 7],
    orientation_frame: CartesianOrientationFrame,
    position_scales: &[f64; 3],
) -> Pose7 {
    match orientation_frame {
        CartesianOrientationFrame::Tool => {
            let leader_delta = pose_compose(
                &pose_inverse(leader_anchor),
                leader_current,
                leader_current.timestamp_us,
            );
            let alignment_pose = Pose7 {
                timestamp_us: leader_current.timestamp_us,
                values: *alignment,
            };
            let aligned_delta = pose_compose(
                &pose_compose(
                    &pose_inverse(&alignment_pose),
                    &leader_delta,
                    leader_current.timestamp_us,
                ),
                &alignment_pose,
                leader_current.timestamp_us,
            );
            let mut scaled_delta = aligned_delta;
            for (value, scale) in scaled_delta.values[..3].iter_mut().zip(position_scales) {
                *value *= *scale;
            }
            pose_compose(follower_anchor, &scaled_delta, leader_current.timestamp_us)
        }
        CartesianOrientationFrame::Base => {
            let anchor_position = pose_position(leader_anchor);
            let current_position = pose_position(leader_current);
            let follower_position = pose_position(follower_anchor);
            let position = [
                follower_position[0]
                    + (current_position[0] - anchor_position[0]) * position_scales[0],
                follower_position[1]
                    + (current_position[1] - anchor_position[1]) * position_scales[1],
                follower_position[2]
                    + (current_position[2] - anchor_position[2]) * position_scales[2],
            ];

            let mut anchor_quat = pose_quat(leader_anchor);
            normalise_quat(&mut anchor_quat);
            let mut current_quat = quat_align_shortest(&pose_quat(leader_current), &anchor_quat);
            normalise_quat(&mut current_quat);
            let anchor_inverse = [
                -anchor_quat[0],
                -anchor_quat[1],
                -anchor_quat[2],
                anchor_quat[3],
            ];
            let mut delta_quat = quat_multiply(&current_quat, &anchor_inverse);
            normalise_quat(&mut delta_quat);
            let mut follower_quat = pose_quat(follower_anchor);
            normalise_quat(&mut follower_quat);
            let mut target_quat = quat_multiply(&delta_quat, &follower_quat);
            normalise_quat(&mut target_quat);
            pose_from_parts(&position, &target_quat, leader_current.timestamp_us)
        }
    }
}

fn create_state_subscriber(
    node: &Node<ipc::Service>,
    topic: &str,
    kind: RobotStateKind,
) -> Result<LeaderStateSubscriber, Box<dyn Error>> {
    let service_name: ServiceName = topic.try_into()?;
    Ok(match kind {
        RobotStateKind::Pose | RobotStateKind::EndEffectorPose => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<Pose7>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            LeaderStateSubscriber::Pose7(service.subscriber_builder().create()?)
        }
        RobotStateKind::ParallelPosition
        | RobotStateKind::ParallelVelocity
        | RobotStateKind::ParallelEffort => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<ParallelVector2>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            LeaderStateSubscriber::ParallelVector2(service.subscriber_builder().create()?)
        }
        _ => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<JointVector15>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            LeaderStateSubscriber::JointVector15(service.subscriber_builder().create()?)
        }
    })
}

fn create_command_publisher(
    node: &Node<ipc::Service>,
    topic: &str,
    kind: RobotCommandKind,
) -> Result<FollowerCommandPublisher, Box<dyn Error>> {
    let service_name: ServiceName = topic.try_into()?;
    Ok(match kind {
        RobotCommandKind::JointPosition => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<JointVector15>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            FollowerCommandPublisher::JointVector15(service.publisher_builder().create()?)
        }
        RobotCommandKind::JointMit => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<JointMitCommand15>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            FollowerCommandPublisher::JointMitCommand15(service.publisher_builder().create()?)
        }
        RobotCommandKind::ParallelPosition => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<ParallelVector2>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            FollowerCommandPublisher::ParallelVector2(service.publisher_builder().create()?)
        }
        RobotCommandKind::ParallelMit => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<ParallelMitCommand2>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            FollowerCommandPublisher::ParallelMitCommand2(service.publisher_builder().create()?)
        }
        RobotCommandKind::EndPose => {
            let service = node
                .service_builder(&service_name)
                .publish_subscribe::<Pose7>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            FollowerCommandPublisher::Pose7(service.publisher_builder().create()?)
        }
    })
}

fn create_control_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ControlSubscriber, Box<dyn Error>> {
    let service_name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<ControlEvent>()
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn create_mode_subscriber(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<ModeSubscriber, Box<dyn Error>> {
    let service_name: ServiceName = topic.try_into()?;
    let service = node
        .service_builder(&service_name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(16)
        .max_subscribers(16)
        .max_nodes(16)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn create_follower_mode_subscriber(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
) -> Result<Option<ModeSubscriber>, Box<dyn Error>> {
    config
        .follower_mode_info_topic
        .as_deref()
        .map(|topic| create_mode_subscriber(node, topic))
        .transpose()
}

fn create_relative_ports(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
) -> Result<RelativePorts, Box<dyn Error>> {
    let gate_name: ServiceName = config
        .leader_gate_topic
        .as_deref()
        .ok_or("relative Cartesian teleop requires leader_gate_topic")?
        .try_into()?;
    let gate_service = node
        .service_builder(&gate_name)
        .publish_subscribe::<TeleopGate>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;

    let mode_info_topic = config
        .follower_mode_info_topic
        .as_deref()
        .ok_or("relative Cartesian teleop requires follower_mode_info_topic")?;

    Ok(RelativePorts {
        gate_subscriber: gate_service.subscriber_builder().create()?,
        mode_subscriber: create_mode_subscriber(node, mode_info_topic)?,
    })
}

fn create_group_ports(
    node: &Node<ipc::Service>,
    config: &TeleopRuntimeConfigV2,
) -> Result<GroupPorts, Box<dyn Error>> {
    let permit_subscriber = config
        .group_permit_topic
        .as_deref()
        .map(|topic| -> Result<PermitSubscriber, Box<dyn Error>> {
            let name: ServiceName = topic.try_into()?;
            let service = node
                .service_builder(&name)
                .publish_subscribe::<TeleopGate>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            Ok(service.subscriber_builder().create()?)
        })
        .transpose()?;
    let health_publisher = config
        .route_health_topic
        .as_deref()
        .map(|topic| -> Result<HealthPublisher, Box<dyn Error>> {
            let name: ServiceName = topic.try_into()?;
            let service = node
                .service_builder(&name)
                .publish_subscribe::<TeleopRouteHealth>()
                .subscriber_max_buffer_size(STATE_BUFFER)
                .history_size(STATE_BUFFER)
                .max_publishers(STATE_MAX_PUBLISHERS)
                .max_subscribers(STATE_MAX_SUBSCRIBERS)
                .max_nodes(STATE_MAX_NODES)
                .open_or_create()?;
            Ok(service.publisher_builder().create()?)
        })
        .transpose()?;
    Ok(GroupPorts {
        permit_subscriber,
        health_publisher,
    })
}

fn drain_group_permit(
    subscriber: Option<&PermitSubscriber>,
    latch: &mut PermitLatch,
    now: Instant,
) -> Result<PermitTransition, Box<dyn Error>> {
    let Some(subscriber) = subscriber else {
        return Ok(PermitTransition::Unchanged);
    };
    let mut transition = PermitTransition::Unchanged;
    while let Some(sample) = subscriber.receive()? {
        let observed = latch.observe_permit(*sample.payload(), now);
        if observed != PermitTransition::Unchanged {
            transition = observed;
        }
    }
    if latch.disarm_on_timeout(now) && transition == PermitTransition::Unchanged {
        transition = PermitTransition::Disarmed;
    }
    Ok(transition)
}

fn drain_follower_mode(
    subscriber: Option<&ModeSubscriber>,
    gate: &mut FollowerModeGate,
) -> Result<bool, Box<dyn Error>> {
    let Some(subscriber) = subscriber else {
        return Ok(false);
    };
    let mut changed = false;
    while let Some(sample) = subscriber.receive()? {
        changed |= gate.observe(*sample.payload());
    }
    Ok(changed)
}

fn publish_route_health(
    publisher: Option<&HealthPublisher>,
    tracker: &coordinator::RouteHealthTracker,
    now: Instant,
    sequence: &mut u64,
    due: &mut Instant,
) -> Result<(), Box<dyn Error>> {
    let Some(publisher) = publisher else {
        return Ok(());
    };
    if now < *due {
        return Ok(());
    }
    *sequence = sequence.saturating_add(1);
    publisher.send_copy(TeleopRouteHealth {
        timestamp_us: now_us(),
        sequence: *sequence,
        state: tracker.state(now),
        reserved: [0; 7],
    })?;
    *due = now + Duration::from_millis(50);
    Ok(())
}

fn drain_control_events(subscriber: &ControlSubscriber) -> Result<bool, Box<dyn Error>> {
    loop {
        match subscriber.receive()? {
            Some(sample) => {
                if matches!(*sample.payload(), ControlEvent::Shutdown) {
                    return Ok(true);
                }
            }
            None => return Ok(false),
        }
    }
}

fn drain_latest_state(
    subscriber: &LeaderStateSubscriber,
) -> Result<Option<LeaderState>, Box<dyn Error>> {
    let mut latest = None;
    while let Some(state) = receive_state(subscriber)? {
        latest = Some(state);
    }
    Ok(latest)
}

fn receive_state(
    subscriber: &LeaderStateSubscriber,
) -> Result<Option<LeaderState>, Box<dyn Error>> {
    Ok(match subscriber {
        LeaderStateSubscriber::JointVector15(subscriber) => subscriber.receive()?.map(|sample| {
            let payload = *sample.payload();
            LeaderState::Vector {
                timestamp_us: payload.timestamp_us,
                values: payload.values[..payload.len as usize].to_vec(),
            }
        }),
        LeaderStateSubscriber::ParallelVector2(subscriber) => subscriber.receive()?.map(|sample| {
            let payload = *sample.payload();
            LeaderState::Vector {
                timestamp_us: payload.timestamp_us,
                values: payload.values[..payload.len as usize].to_vec(),
            }
        }),
        LeaderStateSubscriber::Pose7(subscriber) => subscriber
            .receive()?
            .map(|sample| LeaderState::Pose(*sample.payload())),
    })
}

fn state_timestamp_us(state: &LeaderState) -> u64 {
    match state {
        LeaderState::Vector { timestamp_us, .. } => *timestamp_us,
        LeaderState::Pose(payload) => payload.timestamp_us,
    }
}

#[derive(Debug, Clone, Copy)]
#[allow(clippy::large_enum_variant)]
enum ForwardedCommand {
    JointPosition(JointVector15),
    JointMit(JointMitCommand15),
    ParallelPosition(ParallelVector2),
    ParallelMit(ParallelMitCommand2),
    EndPose(Pose7),
}

fn forwarded_timestamp_us(command: &ForwardedCommand) -> u64 {
    match command {
        ForwardedCommand::JointPosition(command) => command.timestamp_us,
        ForwardedCommand::JointMit(command) => command.timestamp_us,
        ForwardedCommand::ParallelPosition(command) => command.timestamp_us,
        ForwardedCommand::ParallelMit(command) => command.timestamp_us,
        ForwardedCommand::EndPose(command) => command.timestamp_us,
    }
}

fn map_leader_state(
    config: &TeleopRuntimeConfigV2,
    state: &LeaderState,
) -> Result<Option<ForwardedCommand>, TeleopRouterError> {
    match config.mapping {
        MappingStrategy::Cartesian => match (state, config.follower_command_kind) {
            (LeaderState::Pose(pose), RobotCommandKind::EndPose) => {
                let transform = config.cartesian_base_transform;
                let translation = [transform[0], transform[1], transform[2]];
                let mut offset_quat = [transform[3], transform[4], transform[5], transform[6]];
                normalise_quat(&mut offset_quat);

                let rotated_position = quat_rotate_vector(&offset_quat, &pose_position(pose));
                let transformed_position = [
                    rotated_position[0] + translation[0],
                    rotated_position[1] + translation[1],
                    rotated_position[2] + translation[2],
                ];
                let transformed_quat = quat_multiply(&offset_quat, &pose_quat(pose));

                let mut transformed = *pose;
                write_pose(&mut transformed, &transformed_position, &transformed_quat);
                for (position, scale) in transformed.values[..3]
                    .iter_mut()
                    .zip(config.cartesian_position_scales)
                {
                    *position *= scale;
                }
                Ok(Some(ForwardedCommand::EndPose(transformed)))
            }
            _ => Err(TeleopRouterError::InvalidCartesianRoute),
        },
        MappingStrategy::DirectJoint => {
            let LeaderState::Vector {
                timestamp_us,
                values,
            } = state
            else {
                return Err(TeleopRouterError::InvalidCartesianRoute);
            };
            let mapped =
                apply_joint_mapping(values, &config.joint_index_map, &config.joint_scales)?;
            Ok(Some(match config.follower_command_kind {
                RobotCommandKind::JointPosition => ForwardedCommand::JointPosition(
                    JointVector15::from_slice(*timestamp_us, &mapped),
                ),
                RobotCommandKind::JointMit => ForwardedCommand::JointMit(joint_mit_command(
                    *timestamp_us,
                    &mapped,
                    &config.command_defaults.joint_mit_kp,
                    &config.command_defaults.joint_mit_kd,
                )),
                RobotCommandKind::ParallelPosition
                | RobotCommandKind::ParallelMit
                | RobotCommandKind::EndPose => {
                    return Err(TeleopRouterError::InvalidCartesianRoute);
                }
            }))
        }
        MappingStrategy::Parallel => {
            let LeaderState::Vector {
                timestamp_us,
                values,
            } = state
            else {
                return Err(TeleopRouterError::InvalidCartesianRoute);
            };
            let ratio = config.joint_scales.first().copied().unwrap_or(1.0);
            let mapped: Vec<f64> = values.iter().map(|value| value * ratio).collect();
            Ok(Some(match config.follower_command_kind {
                RobotCommandKind::ParallelPosition => ForwardedCommand::ParallelPosition(
                    ParallelVector2::from_slice(*timestamp_us, &mapped),
                ),
                RobotCommandKind::ParallelMit => {
                    ForwardedCommand::ParallelMit(parallel_mit_command(
                        *timestamp_us,
                        &mapped,
                        &config.command_defaults.parallel_mit_kp,
                        &config.command_defaults.parallel_mit_kd,
                    ))
                }
                RobotCommandKind::JointPosition
                | RobotCommandKind::JointMit
                | RobotCommandKind::EndPose => {
                    return Err(TeleopRouterError::InvalidCartesianRoute);
                }
            }))
        }
    }
}

fn apply_joint_mapping(
    values: &[f64],
    joint_index_map: &[u32],
    joint_scales: &[f64],
) -> Result<Vec<f64>, TeleopRouterError> {
    let output_len = if !joint_index_map.is_empty() {
        joint_index_map.len()
    } else if !joint_scales.is_empty() {
        joint_scales.len()
    } else {
        values.len()
    };
    let mut mapped = Vec::with_capacity(output_len);
    for output_index in 0..output_len {
        let source_index = joint_index_map
            .get(output_index)
            .copied()
            .unwrap_or(output_index as u32) as usize;
        let Some(value) = values.get(source_index).copied() else {
            return Err(TeleopRouterError::LeaderValueOutOfRange {
                requested: source_index,
                available: values.len(),
            });
        };
        let scale = joint_scales.get(output_index).copied().unwrap_or(1.0);
        mapped.push(value * scale);
    }
    Ok(mapped)
}

fn joint_mit_command(
    timestamp_us: u64,
    values: &[f64],
    kp: &[f64],
    kd: &[f64],
) -> JointMitCommand15 {
    let len = values.len().min(MAX_DOF);
    let mut command = JointMitCommand15 {
        timestamp_us,
        len: len as u32,
        ..JointMitCommand15::default()
    };
    command.position[..len].copy_from_slice(&values[..len]);
    for index in 0..len {
        command.kp[index] = kp.get(index).copied().unwrap_or(0.0);
        command.kd[index] = kd.get(index).copied().unwrap_or(0.0);
    }
    command
}

fn parallel_mit_command(
    timestamp_us: u64,
    values: &[f64],
    kp: &[f64],
    kd: &[f64],
) -> ParallelMitCommand2 {
    let len = values.len().min(MAX_PARALLEL);
    let mut command = ParallelMitCommand2 {
        timestamp_us,
        len: len as u32,
        ..ParallelMitCommand2::default()
    };
    command.position[..len].copy_from_slice(&values[..len]);
    for index in 0..len {
        command.kp[index] = kp.get(index).copied().unwrap_or(0.0);
        command.kd[index] = kd.get(index).copied().unwrap_or(0.0);
    }
    command
}

fn publish_command(
    publisher: &FollowerCommandPublisher,
    command: ForwardedCommand,
) -> Result<(), Box<dyn Error>> {
    match (publisher, command) {
        (
            FollowerCommandPublisher::JointVector15(publisher),
            ForwardedCommand::JointPosition(command),
        ) => {
            publisher.send_copy(command)?;
        }
        (
            FollowerCommandPublisher::JointMitCommand15(publisher),
            ForwardedCommand::JointMit(command),
        ) => {
            publisher.send_copy(command)?;
        }
        (
            FollowerCommandPublisher::ParallelVector2(publisher),
            ForwardedCommand::ParallelPosition(command),
        ) => {
            publisher.send_copy(command)?;
        }
        (
            FollowerCommandPublisher::ParallelMitCommand2(publisher),
            ForwardedCommand::ParallelMit(command),
        ) => {
            publisher.send_copy(command)?;
        }
        (FollowerCommandPublisher::Pose7(publisher), ForwardedCommand::EndPose(command)) => {
            publisher.send_copy(command)?;
        }
        _ => return Err(
            "teleop router produced a command type that does not match the configured publisher"
                .into(),
        ),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::{CartesianMotionLimits, ChannelCommandDefaults};
    use rollio_types::messages::TeleopAction;

    #[test]
    fn follower_mode_gate_is_fail_closed_and_reports_boundaries_once() {
        let mut gate = FollowerModeGate::new(true);
        assert!(!gate.permits_commands());

        assert!(gate.observe(DeviceChannelMode::FreeDrive));
        assert!(!gate.permits_commands());
        assert!(!gate.observe(DeviceChannelMode::FreeDrive));

        assert!(gate.observe(DeviceChannelMode::CommandFollowing));
        assert!(gate.permits_commands());
        assert!(!gate.observe(DeviceChannelMode::CommandFollowing));

        assert!(gate.observe(DeviceChannelMode::Disabled));
        assert!(!gate.permits_commands());

        assert!(gate.observe(DeviceChannelMode::Enabled));
        assert!(gate.permits_commands());
    }

    #[test]
    fn follower_mode_gate_preserves_legacy_routes_without_mode_topic() {
        assert!(FollowerModeGate::new(false).permits_commands());
    }

    #[test]
    fn pose_state_subscriber_uses_pose7_payload() {
        let node = NodeBuilder::new()
            .create::<ipc::Service>()
            .expect("test node should be created");
        let topic = format!(
            "teleop-router/test/pose-state-{}",
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .expect("system clock should be after epoch")
                .as_nanos()
        );
        let service_name: ServiceName = topic.as_str().try_into().expect("valid service name");
        let service = node
            .service_builder(&service_name)
            .publish_subscribe::<Pose7>()
            .subscriber_max_buffer_size(STATE_BUFFER)
            .history_size(STATE_BUFFER)
            .max_publishers(STATE_MAX_PUBLISHERS)
            .max_subscribers(STATE_MAX_SUBSCRIBERS)
            .max_nodes(STATE_MAX_NODES)
            .open_or_create()
            .expect("Pose7 service should be created");
        let _publisher = service
            .publisher_builder()
            .create()
            .expect("Pose7 publisher should be created");

        let subscriber = create_state_subscriber(&node, &topic, RobotStateKind::Pose)
            .expect("Pose state should subscribe to a Pose7 topic");

        assert!(matches!(subscriber, LeaderStateSubscriber::Pose7(_)));
    }

    fn direct_config() -> TeleopRuntimeConfigV2 {
        TeleopRuntimeConfigV2 {
            process_id: "teleop.test".into(),
            leader_channel_id: "leader/arm".into(),
            follower_channel_id: "follower/arm".into(),
            leader_state_kind: RobotStateKind::JointPosition,
            leader_state_topic: "leader/arm/states/joint_position".into(),
            follower_command_kind: RobotCommandKind::JointPosition,
            follower_command_topic: "follower/arm/commands/joint_position".into(),
            ruckig_smoothing_enabled: true,
            follower_state_kind: None,
            follower_state_topic: None,
            follower_motion_limits: MotionLimits::uniform(6, 1.0, 10.0, 100.0, 0.25),
            control_rate_hz: 250.0,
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

    #[test]
    fn direct_joint_identity_mapping_preserves_positions() {
        let config = direct_config();
        let state = LeaderState::Vector {
            timestamp_us: 123,
            values: vec![0.1, 0.2, 0.3],
        };
        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::JointPosition(command)) = command else {
            panic!("expected joint-position command");
        };
        assert_eq!(&command.values[..3], &[0.1, 0.2, 0.3]);
    }

    #[test]
    fn direct_joint_remap_reorders_source_joints() {
        let mut config = direct_config();
        config.joint_index_map = vec![2, 1, 0];
        let state = LeaderState::Vector {
            timestamp_us: 123,
            values: vec![0.1, 0.2, 0.3],
        };
        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::JointPosition(command)) = command else {
            panic!("expected joint-position command");
        };
        assert_eq!(&command.values[..3], &[0.3, 0.2, 0.1]);
    }

    #[test]
    fn direct_joint_scaling_is_applied_per_output_joint() {
        let mut config = direct_config();
        config.joint_scales = vec![2.0, 1.0, 0.5];
        let state = LeaderState::Vector {
            timestamp_us: 123,
            values: vec![0.1, 0.2, 0.6],
        };
        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::JointPosition(command)) = command else {
            panic!("expected joint-position command");
        };
        assert_eq!(command.values[0], 0.2);
        assert_eq!(command.values[2], 0.3);
    }

    #[test]
    fn direct_joint_mit_uses_default_gains() {
        let mut config = direct_config();
        config.follower_command_kind = RobotCommandKind::JointMit;
        config.command_defaults = ChannelCommandDefaults {
            joint_mit_kp: vec![10.0, 20.0, 30.0],
            joint_mit_kd: vec![1.0, 2.0, 3.0],
            parallel_mit_kp: Vec::new(),
            parallel_mit_kd: Vec::new(),
            ..Default::default()
        };
        let state = LeaderState::Vector {
            timestamp_us: 123,
            values: vec![0.1, 0.2, 0.3],
        };
        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::JointMit(command)) = command else {
            panic!("expected joint-mit command");
        };
        assert_eq!(&command.position[..3], &[0.1, 0.2, 0.3]);
        assert_eq!(command.timestamp_us, 123);
        assert_eq!(&command.velocity[..3], &[0.0, 0.0, 0.0]);
        assert_eq!(&command.kp[..3], &[10.0, 20.0, 30.0]);
        assert_eq!(&command.kd[..3], &[1.0, 2.0, 3.0]);
    }

    fn parallel_config(ratio: f64, follower_kind: RobotCommandKind) -> TeleopRuntimeConfigV2 {
        TeleopRuntimeConfigV2 {
            process_id: "teleop.parallel".into(),
            leader_channel_id: "leader/gripper".into(),
            follower_channel_id: "follower/gripper".into(),
            leader_state_kind: RobotStateKind::ParallelPosition,
            leader_state_topic: "leader/gripper/states/parallel_position".into(),
            follower_command_kind: follower_kind,
            follower_command_topic: "follower/gripper/commands/parallel_position".into(),
            ruckig_smoothing_enabled: true,
            follower_state_kind: None,
            follower_state_topic: None,
            follower_motion_limits: MotionLimits::uniform(1, 0.5, 5.0, 50.0, 0.02),
            control_rate_hz: 250.0,
            mapping: MappingStrategy::Parallel,
            joint_index_map: Vec::new(),
            joint_scales: vec![ratio],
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

    #[test]
    fn parallel_policy_scales_position_value() {
        let config = parallel_config(2.5, RobotCommandKind::ParallelPosition);
        let state = LeaderState::Vector {
            timestamp_us: 42,
            values: vec![0.04],
        };
        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::ParallelPosition(command)) = command else {
            panic!("expected ParallelPosition command");
        };
        assert!(
            (command.values[0] - 0.1).abs() < 1e-9,
            "expected scaled value ~ 0.1, got {}",
            command.values[0],
        );
    }

    #[test]
    fn parallel_mit_raw_mapping_preserves_timestamp_gains_and_zero_velocity() {
        let mut config = parallel_config(2.5, RobotCommandKind::ParallelMit);
        config.command_defaults.parallel_mit_kp = vec![12.0];
        config.command_defaults.parallel_mit_kd = vec![0.8];
        let state = LeaderState::Vector {
            timestamp_us: 42,
            values: vec![0.04],
        };

        let command = map_leader_state(&config, &state).expect("mapping should work");
        let Some(ForwardedCommand::ParallelMit(command)) = command else {
            panic!("expected ParallelMit command");
        };
        assert!((command.position[0] - 0.1).abs() < 1e-9);
        assert_eq!(command.timestamp_us, 42);
        assert_eq!(command.velocity[0], 0.0);
        assert_eq!(command.kp[0], 12.0);
        assert_eq!(command.kd[0], 0.8);
    }

    #[test]
    fn cartesian_mapping_forwards_pose() {
        let mut config = direct_config();
        config.mapping = MappingStrategy::Cartesian;
        config.leader_state_kind = RobotStateKind::EndEffectorPose;
        config.follower_command_kind = RobotCommandKind::EndPose;
        config.cartesian_position_scales = [2.0, 0.5, 3.0];
        let pose = Pose7 {
            timestamp_us: 123,
            values: [0.3, -0.4, 0.5, 0.1, 0.2, 0.3, 0.9],
        };
        let command =
            map_leader_state(&config, &LeaderState::Pose(pose)).expect("mapping should work");
        let Some(ForwardedCommand::EndPose(command)) = command else {
            panic!("expected pose command");
        };
        assert_eq!(command.timestamp_us, pose.timestamp_us);
        assert_eq!(command.values[..3], [0.6, -0.2, 1.5]);
        assert_eq!(command.values[3..], pose.values[3..]);
    }

    #[test]
    fn cartesian_mapping_applies_base_transform_before_position_scales() {
        let mut config = direct_config();
        config.mapping = MappingStrategy::Cartesian;
        config.leader_state_kind = RobotStateKind::EndEffectorPose;
        config.follower_command_kind = RobotCommandKind::EndPose;
        config.cartesian_base_transform = [1.0, 0.0, -1.0, 0.0, 0.0, 2.0, 2.0];
        config.cartesian_position_scales = [2.0, 3.0, 4.0];
        let pose = Pose7 {
            timestamp_us: 123,
            values: [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0],
        };

        let command =
            map_leader_state(&config, &LeaderState::Pose(pose)).expect("mapping should work");
        let Some(ForwardedCommand::EndPose(command)) = command else {
            panic!("expected pose command");
        };

        assert_eq!(command.timestamp_us, pose.timestamp_us);
        for (actual, expected) in command.values[..3].iter().zip([-2.0, 3.0, 8.0]) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
        let inv_sqrt_two = 1.0 / 2.0_f64.sqrt();
        for (actual, expected) in
            command.values[3..]
                .iter()
                .zip([0.0, 0.0, inv_sqrt_two, inv_sqrt_two])
        {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
    }

    fn test_pose(timestamp_us: u64, position: [f64; 3], yaw_rad: f64) -> Pose7 {
        let half = yaw_rad * 0.5;
        Pose7 {
            timestamp_us,
            values: [
                position[0],
                position[1],
                position[2],
                0.0,
                0.0,
                half.sin(),
                half.cos(),
            ],
        }
    }

    fn test_gate(
        timestamp_us: u64,
        sequence: u64,
        engaged: bool,
        action: TeleopAction,
    ) -> TeleopGate {
        TeleopGate {
            timestamp_us,
            sequence,
            engaged: u8::from(engaged),
            tracking_valid: 1,
            filter_valid: 1,
            action,
            reserved: [0; 4],
        }
    }

    fn unconstrained_relative_mapping() -> RelativeMappingOptions<'static> {
        RelativeMappingOptions {
            alignment: &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            orientation_frame: CartesianOrientationFrame::Tool,
            position_scales: &[1.0; 3],
        }
    }

    fn relative_sample(
        mapper: &mut RelativeMapper,
        pose: Pose7,
        gate: TeleopGate,
        follower: Pose7,
        now: Instant,
    ) -> RelativeSampleEffect {
        mapper.observe_gate(gate);
        mapper.observe_pose(pose);
        mapper.take_matching_sample(
            Some(follower),
            true,
            Some(DeviceChannelMode::CommandFollowing),
            unconstrained_relative_mapping(),
            now,
        )
    }

    #[test]
    fn relative_first_grip_anchors_without_jump_then_applies_pose_delta() {
        let mut mapper = RelativeMapper::default();
        let now = Instant::now();
        let leader_anchor = test_pose(10, [2.0, 3.0, 4.0], 0.0);
        let follower_anchor = test_pose(9, [0.4, -0.2, 0.6], 0.0);
        let first = relative_sample(
            &mut mapper,
            leader_anchor,
            test_gate(10, 1, true, TeleopAction::None),
            follower_anchor,
            now,
        );
        assert!(!first.stop);
        let first_target = first.target.expect("anchor target");
        assert_eq!(first_target.values, follower_anchor.values);

        let moved = relative_sample(
            &mut mapper,
            test_pose(20, [2.05, 2.98, 4.01], std::f64::consts::FRAC_PI_2),
            test_gate(20, 2, true, TeleopAction::None),
            follower_anchor,
            now + Duration::from_millis(11),
        );
        let target = moved.target.expect("relative target");
        for (actual, expected) in target.values[..3].iter().zip([0.45, -0.22, 0.61]) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
        let expected_half = std::f64::consts::FRAC_PI_4;
        assert!((target.values[5] - expected_half.sin()).abs() < 1e-12);
        assert!((target.values[6] - expected_half.cos()).abs() < 1e-12);
    }

    #[test]
    fn relative_base_mapping_matches_official_python_sample_formula() {
        let anchor_half = std::f64::consts::PI / 6.0;
        let leader_anchor_quat = [anchor_half.sin(), 0.0, 0.0, anchor_half.cos()];
        let delta_half = std::f64::consts::PI / 18.0;
        let base_y_delta = [0.0, delta_half.sin(), 0.0, delta_half.cos()];
        let leader_current_quat = quat_multiply(&base_y_delta, &leader_anchor_quat);
        let follower_half = -std::f64::consts::PI / 8.0;
        let follower_quat = [0.0, 0.0, follower_half.sin(), follower_half.cos()];
        let leader_anchor = pose_from_parts(&[1.0, 2.0, 3.0], &leader_anchor_quat, 10);
        let leader_current = pose_from_parts(&[1.04, 1.98, 3.01], &leader_current_quat, 20);
        let follower_anchor = pose_from_parts(&[0.4, -0.2, 0.6], &follower_quat, 9);

        let target = relative_cartesian_target(
            &leader_anchor,
            &leader_current,
            &follower_anchor,
            &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            CartesianOrientationFrame::Base,
            &[0.5, 0.5, 0.5],
        );

        // Official Sample:
        // delta_p = scale * (p_current - p_anchor)
        // p_target = p_robot_anchor + delta_p
        for (actual, expected) in target.values[..3].iter().zip([0.42, -0.21, 0.605]) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
        // delta_q = q_current * inverse(q_anchor)
        // q_target = delta_q * q_robot_anchor
        let leader_anchor_inverse = [
            -leader_anchor_quat[0],
            -leader_anchor_quat[1],
            -leader_anchor_quat[2],
            leader_anchor_quat[3],
        ];
        let official_delta = quat_multiply(&leader_current_quat, &leader_anchor_inverse);
        let expected_quat = quat_multiply(&official_delta, &follower_quat);
        let actual_quat = quat_align_shortest(&pose_quat(&target), &expected_quat);
        for (actual, expected) in actual_quat.iter().zip(expected_quat) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }

        let follower_inverse = [
            -follower_quat[0],
            -follower_quat[1],
            -follower_quat[2],
            follower_quat[3],
        ];
        let applied_base_delta = quat_multiply(&pose_quat(&target), &follower_inverse);
        let applied_base_delta = quat_align_shortest(&applied_base_delta, &base_y_delta);
        for (actual, expected) in applied_base_delta.iter().zip(base_y_delta) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
    }

    #[test]
    fn relative_requires_matching_pose_and_gate_timestamps() {
        let mut mapper = RelativeMapper::default();
        let now = Instant::now();
        let follower = test_pose(1, [0.0; 3], 0.0);
        mapper.observe_gate(test_gate(11, 1, true, TeleopAction::None));
        mapper.observe_pose(test_pose(10, [0.0; 3], 0.0));
        let mismatched = mapper.take_matching_sample(
            Some(follower),
            true,
            Some(DeviceChannelMode::CommandFollowing),
            unconstrained_relative_mapping(),
            now,
        );
        assert!(mismatched.target.is_none());

        mapper.observe_pose(test_pose(11, [0.0; 3], 0.0));
        let matched = mapper.take_matching_sample(
            Some(follower),
            true,
            Some(DeviceChannelMode::CommandFollowing),
            unconstrained_relative_mapping(),
            now,
        );
        assert!(matched.target.is_some());
    }

    #[test]
    fn releasing_left_hand_does_not_reset_right_anchor() {
        let now = Instant::now();
        let mut left = RelativeMapper::default();
        let mut right = RelativeMapper::default();
        let follower_left = test_pose(1, [0.1, 0.2, 0.3], 0.0);
        let follower_right = test_pose(1, [0.4, 0.5, 0.6], 0.0);
        for (mapper, follower) in [(&mut left, follower_left), (&mut right, follower_right)] {
            relative_sample(
                mapper,
                test_pose(10, [1.0, 0.0, 0.0], 0.0),
                test_gate(10, 1, true, TeleopAction::None),
                follower,
                now,
            );
        }
        let release = relative_sample(
            &mut left,
            test_pose(20, [2.0, 0.0, 0.0], 0.0),
            test_gate(20, 2, false, TeleopAction::None),
            follower_left,
            now,
        );
        assert!(release.stop && release.target.is_none());
        let continuing = relative_sample(
            &mut right,
            test_pose(20, [1.03, 0.0, 0.0], 0.0),
            test_gate(20, 2, true, TeleopAction::None),
            follower_right,
            now,
        );
        assert!(!continuing.stop);
        assert!((continuing.target.unwrap().values[0] - 0.43).abs() < 1e-10);
        let new_left = test_pose(30, [0.15, 0.2, 0.3], 0.0);
        let regrip = relative_sample(
            &mut left,
            test_pose(30, [3.0, 0.0, 0.0], 0.0),
            test_gate(30, 3, true, TeleopAction::None),
            new_left,
            now,
        );
        assert_eq!(regrip.target.unwrap().values, new_left.values);
        let continuing = relative_sample(
            &mut right,
            test_pose(30, [1.05, 0.0, 0.0], 0.0),
            test_gate(30, 3, true, TeleopAction::None),
            follower_right,
            now,
        );
        assert!((continuing.target.unwrap().values[0] - 0.45).abs() < 1e-10);
    }

    #[test]
    fn relative_release_stops_and_regrip_anchors_at_latest_follower() {
        let mut mapper = RelativeMapper::default();
        let now = Instant::now();
        let follower_a = test_pose(1, [0.1, 0.2, 0.3], 0.0);
        relative_sample(
            &mut mapper,
            test_pose(10, [1.0, 0.0, 0.0], 0.0),
            test_gate(10, 1, true, TeleopAction::None),
            follower_a,
            now,
        );
        let released = relative_sample(
            &mut mapper,
            test_pose(20, [1.1, 0.0, 0.0], 0.0),
            test_gate(20, 2, false, TeleopAction::None),
            follower_a,
            now + Duration::from_millis(11),
        );
        assert!(released.stop);
        assert!(released.target.is_none());

        let follower_b = test_pose(21, [0.7, -0.1, 0.5], 0.2);
        let regrip = relative_sample(
            &mut mapper,
            test_pose(30, [8.0, 9.0, 10.0], -1.0),
            test_gate(30, 3, true, TeleopAction::None),
            follower_b,
            now + Duration::from_millis(22),
        );
        assert_eq!(
            regrip.target.expect("regrip target").values,
            follower_b.values
        );
    }

    #[test]
    fn relative_stale_fault_blocks_motion_until_release_and_regrip() {
        let mut mapper = RelativeMapper::default();
        let start = Instant::now();
        let follower = test_pose(1, [0.0; 3], 0.0);
        relative_sample(
            &mut mapper,
            test_pose(10, [0.0; 3], 0.0),
            test_gate(10, 1, true, TeleopAction::None),
            follower,
            start,
        );
        assert!(mapper.stale_effect(
            start + Duration::from_millis(31),
            Duration::from_millis(30),
            Duration::from_millis(100),
        ));
        assert!(!mapper.stale_effect(
            start + Duration::from_millis(101),
            Duration::from_millis(30),
            Duration::from_millis(100),
        ));

        let held = relative_sample(
            &mut mapper,
            test_pose(20, [0.1, 0.0, 0.0], 0.0),
            test_gate(20, 2, true, TeleopAction::None),
            follower,
            start + Duration::from_millis(102),
        );
        assert!(held.target.is_none());
        relative_sample(
            &mut mapper,
            test_pose(30, [0.1, 0.0, 0.0], 0.0),
            test_gate(30, 3, false, TeleopAction::None),
            follower,
            start + Duration::from_millis(113),
        );
        let regrip = relative_sample(
            &mut mapper,
            test_pose(40, [0.2, 0.0, 0.0], 0.0),
            test_gate(40, 4, true, TeleopAction::None),
            follower,
            start + Duration::from_millis(124),
        );
        assert!(regrip.target.is_some());
    }

    #[test]
    fn direct_relative_output_forwards_target_and_holds_follower_pose() {
        let target = test_pose(20, [0.45, -0.22, 0.61], std::f64::consts::FRAC_PI_2);
        let follower = test_pose(21, [0.41, -0.19, 0.58], -0.25);
        let mut output = RelativeDirectOutput::default();

        let forwarded = output.forward_target(target);
        assert_eq!(forwarded.values, target.values);
        assert_eq!(
            output.last_target.map(|pose| pose.values),
            Some(target.values)
        );

        let held = output
            .hold(Some(follower))
            .expect("follower pose should produce hold");
        assert_eq!(held.values, follower.values);
        assert_eq!(
            output.last_target.map(|pose| pose.values),
            Some(follower.values)
        );
    }

    #[test]
    fn mode_change_while_grip_held_requires_regrip() {
        let mut mapper = RelativeMapper::default();
        let now = Instant::now();
        let pose = test_pose(10, [0.0; 3], 0.0);
        let gate = test_gate(10, 1, true, TeleopAction::None);
        mapper.observe_gate(gate);
        mapper.observe_pose(pose);
        let free_drive = mapper.take_matching_sample(
            Some(pose),
            true,
            Some(DeviceChannelMode::FreeDrive),
            unconstrained_relative_mapping(),
            now,
        );
        assert!(free_drive.target.is_none());

        let held = relative_sample(
            &mut mapper,
            test_pose(20, [0.1, 0.0, 0.0], 0.0),
            test_gate(20, 2, true, TeleopAction::None),
            pose,
            now + Duration::from_millis(11),
        );
        assert!(held.target.is_none());
        let released = relative_sample(
            &mut mapper,
            test_pose(30, [0.1, 0.0, 0.0], 0.0),
            test_gate(30, 3, false, TeleopAction::None),
            pose,
            now + Duration::from_millis(22),
        );
        assert!(released.target.is_none());
        let regripped = relative_sample(
            &mut mapper,
            test_pose(40, [0.2, 0.0, 0.0], 0.0),
            test_gate(40, 4, true, TeleopAction::None),
            pose,
            now + Duration::from_millis(33),
        );
        assert!(regripped.target.is_some());
    }

    #[test]
    fn mode_reentry_without_grip_never_republishes_the_previous_target() {
        let mut mapper = RelativeMapper::default();
        let start = Instant::now();
        let follower_a = test_pose(1, [0.27, 0.0, 0.27], 0.0);

        let first_grip = relative_sample(
            &mut mapper,
            test_pose(10, [1.0, 2.0, 3.0], 0.0),
            test_gate(10, 1, true, TeleopAction::None),
            follower_a,
            start,
        );
        assert!(first_grip.target.is_some());
        assert!(mapper.permits_command_publication(Some(DeviceChannelMode::CommandFollowing)));

        let released = relative_sample(
            &mut mapper,
            test_pose(20, [1.1, 2.0, 3.0], 0.0),
            test_gate(20, 2, false, TeleopAction::None),
            follower_a,
            start + Duration::from_millis(11),
        );
        assert!(released.stop);
        assert!(!mapper.permits_command_publication(Some(DeviceChannelMode::CommandFollowing)));

        // The coordinator changes modes. The router must stay disarmed when
        // CommandFollowing returns without a fresh Grip engagement.
        let follower_b = test_pose(31, [0.31, 0.08, 0.35], 0.2);
        mapper.observe_gate(test_gate(40, 3, false, TeleopAction::None));
        mapper.observe_pose(test_pose(40, [5.0, 6.0, 7.0], 0.5));
        let no_grip = mapper.take_matching_sample(
            Some(follower_b),
            true,
            Some(DeviceChannelMode::CommandFollowing),
            unconstrained_relative_mapping(),
            start + Duration::from_millis(33),
        );
        assert!(no_grip.target.is_none());
        assert!(!mapper.permits_command_publication(Some(DeviceChannelMode::CommandFollowing)));

        let regripped = relative_sample(
            &mut mapper,
            test_pose(50, [8.0, 9.0, 10.0], -0.3),
            test_gate(50, 4, true, TeleopAction::None),
            follower_b,
            start + Duration::from_millis(44),
        );
        assert_eq!(
            regripped.target.expect("fresh grip target").values,
            follower_b.values
        );
        assert!(mapper.permits_command_publication(Some(DeviceChannelMode::CommandFollowing)));
    }

    #[test]
    fn tracking_error_uses_per_dof_vector_limits() {
        let limits = MotionLimits {
            max_tracking_error: vec![0.1, 0.2],
            ..MotionLimits::default()
        };
        let target = ForwardedCommand::JointPosition(JointVector15::from_slice(7, &[1.0, 2.0]));
        let close = LeaderState::Vector {
            timestamp_us: 8,
            values: vec![0.91, 2.19],
        };
        let far = LeaderState::Vector {
            timestamp_us: 9,
            values: vec![0.899, 2.0],
        };

        assert!(within_tracking_error(&target, &close, &limits));
        assert!(!within_tracking_error(&target, &far, &limits));
    }

    #[test]
    fn startup_feedback_requires_matching_vector_dimensions() {
        let mut config = direct_config();
        config.follower_motion_limits = MotionLimits::uniform(2, 1.0, 10.0, 100.0, 0.25);
        let target = ForwardedCommand::JointPosition(JointVector15::from_slice(7, &[1.0, 2.0]));
        let matching = LeaderState::Vector {
            timestamp_us: 8,
            values: vec![1.0, 2.0],
        };
        let short = LeaderState::Vector {
            timestamp_us: 9,
            values: vec![1.0],
        };
        let long = LeaderState::Vector {
            timestamp_us: 10,
            values: vec![1.0, 2.0, 3.0],
        };

        assert!(feedback_dimensions_match(&config, &target, &matching));
        assert!(!feedback_dimensions_match(&config, &target, &short));
        assert!(!feedback_dimensions_match(&config, &target, &long));

        config.follower_motion_limits = MotionLimits::uniform(3, 1.0, 10.0, 100.0, 0.25);
        assert!(!feedback_dimensions_match(&config, &target, &matching));
    }

    #[test]
    fn tracking_error_covers_parallel_vectors() {
        let limits = MotionLimits::uniform(1, 1.0, 10.0, 100.0, 0.02);
        let target = ForwardedCommand::ParallelPosition(ParallelVector2::from_slice(7, &[0.05]));
        let close = LeaderState::Vector {
            timestamp_us: 8,
            values: vec![0.031],
        };

        assert!(within_tracking_error(&target, &close, &limits));
    }

    #[test]
    fn cartesian_tracking_error_uses_norm_and_shortest_quaternion_angle() {
        let limits = MotionLimits::default().with_cartesian(CartesianMotionLimits {
            max_linear_tracking_error: 0.1,
            max_angular_tracking_error: 0.2,
            ..CartesianMotionLimits::default()
        });
        let target = ForwardedCommand::EndPose(Pose7 {
            timestamp_us: 7,
            values: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        });
        let same_rotation_with_opposite_sign = LeaderState::Pose(Pose7 {
            timestamp_us: 8,
            values: [0.05, 0.05, 0.05, 0.0, 0.0, 0.0, -1.0],
        });
        let far_translation = LeaderState::Pose(Pose7 {
            timestamp_us: 9,
            values: [0.06, 0.06, 0.06, 0.0, 0.0, 0.0, 1.0],
        });
        let half_angle = 0.11_f64;
        let far_rotation = LeaderState::Pose(Pose7 {
            timestamp_us: 10,
            values: [0.0, 0.0, 0.0, 0.0, 0.0, half_angle.sin(), half_angle.cos()],
        });

        assert!(within_tracking_error(
            &target,
            &same_rotation_with_opposite_sign,
            &limits,
        ));
        assert!(!within_tracking_error(&target, &far_translation, &limits,));
        assert!(!within_tracking_error(&target, &far_rotation, &limits,));
    }

    #[test]
    fn hybrid_alignment_requires_continuous_one_second_dwell() {
        let start = Instant::now();
        let mut phase = HybridPhase::aligning();

        assert!(!phase.observe_alignment(start, true, 10));
        assert!(!phase.observe_alignment(start + Duration::from_millis(999), true, 11,));
        assert!(phase.observe_alignment(start + Duration::from_secs(1), true, 12,));
        assert!(matches!(phase, HybridPhase::Direct { .. }));
    }

    #[test]
    fn hybrid_startup_requires_fresh_leader_and_follower() {
        let now = Instant::now();
        assert!(samples_are_fresh(
            now,
            Some(now - Duration::from_millis(499)),
            Some(now - Duration::from_millis(499)),
        ));
        assert!(!samples_are_fresh(
            now,
            Some(now - LEADER_STALE_TIMEOUT),
            Some(now - Duration::from_millis(1)),
        ));
        assert!(!samples_are_fresh(
            now,
            Some(now - Duration::from_millis(1)),
            Some(now - FOLLOWER_STALE_TIMEOUT),
        ));
        assert!(!samples_are_fresh(now, None, Some(now)));
    }

    #[test]
    fn replayed_timestamp_does_not_refresh_sample_tracker() {
        let start = Instant::now();
        let mut tracker = TimestampTracker::default();

        assert!(tracker.observe(7, start));
        assert_eq!(tracker.last_wall_instant(), Some(start));
        assert!(!tracker.observe(7, start + Duration::from_millis(400)));
        assert_eq!(tracker.last_wall_instant(), Some(start));
        assert!(tracker.observe(8, start + Duration::from_millis(600)));
        assert_eq!(
            tracker.last_wall_instant(),
            Some(start + Duration::from_millis(600))
        );
    }

    #[test]
    fn low_rate_hybrid_polling_does_not_over_tick_smoother() {
        let start = Instant::now();
        let mut timing = HybridLoopTiming::new(start, Duration::from_secs(1));

        assert_eq!(timing.poll_period(), Duration::from_millis(50));
        assert!(timing.smoothing_tick_due(start));
        for step in 1..20 {
            assert!(!timing.smoothing_tick_due(start + Duration::from_millis(step * 50)));
        }
        assert!(timing.smoothing_tick_due(start + Duration::from_secs(1)));
        assert!(!timing.smoothing_tick_due(start + Duration::from_millis(1050)));
    }

    #[test]
    fn hybrid_status_poll_resets_dwell_during_stale_gap() {
        let start = Instant::now();
        let mut phase = HybridPhase::aligning();

        assert!(!phase.observe_alignment(start, true, 10));
        assert!(!phase.observe_alignment(start + LEADER_STALE_TIMEOUT, false, 10,));
        assert!(!phase.observe_alignment(start + Duration::from_secs(1), true, 11,));
        assert!(matches!(phase, HybridPhase::Aligning { .. }));
    }

    #[test]
    fn hybrid_alignment_dwell_resets_on_gap_or_staleness() {
        let start = Instant::now();
        let mut phase = HybridPhase::aligning();

        assert!(!phase.observe_alignment(start, true, 10));
        assert!(!phase.observe_alignment(start + Duration::from_millis(900), false, 11,));
        assert!(!phase.observe_alignment(start + Duration::from_secs(1), true, 12,));
        assert!(!phase.observe_alignment(start + Duration::from_millis(1999), true, 13,));
        assert!(phase.observe_alignment(start + Duration::from_secs(2), true, 14,));
    }

    #[test]
    fn hybrid_direct_phase_never_reenters_alignment() {
        let start = Instant::now();
        let mut phase = HybridPhase::Direct {
            last_leader_timestamp_us: Some(20),
        };

        assert!(!phase.observe_alignment(start, false, 21));
        assert!(matches!(phase, HybridPhase::Direct { .. }));
    }

    // -------------------------------------------------------------------
    // Leader-velocity EMA filter
    // -------------------------------------------------------------------

    fn make_filter(
        tau_ms: Option<f64>,
        floor_ms: f64,
        dof: usize,
        vmax: f64,
    ) -> LeaderVelocityFilter {
        LeaderVelocityFilter::new(
            &LeaderVelocityFilterConfig {
                time_constant_ms: tau_ms,
                floor_ms,
            },
            dof,
            vec![vmax; dof],
        )
    }

    #[test]
    fn velocity_filter_converges_under_timestamp_jitter() {
        // Constant true velocity with jittery ~4ms sample spacing: the filtered
        // estimate should settle near the truth despite the dt noise.
        let mut f = make_filter(Some(20.0), 50.0, 1, 10.0);
        let v_true = 0.1_f64;
        let mut pos = 0.0_f64;
        let mut t_us = 0u64;
        let jit = [3000u64, 5000, 2000, 6000, 4000, 4500, 3500, 5500];
        f.update(&[pos], t_us);
        let mut last = 0.0;
        for k in 0..400 {
            let dt_us = jit[k % jit.len()];
            t_us += dt_us;
            pos += v_true * (dt_us as f64 * 1e-6);
            last = f.update(&[pos], t_us)[0];
        }
        assert!(
            (last - v_true).abs() < 0.005,
            "filtered velocity {last} should be near {v_true}",
        );
    }

    #[test]
    fn velocity_filter_rejects_sub_millisecond_dt_spike() {
        // Establish a steady velocity, then deliver a "catch-up" sample only
        // 0.1ms later carrying a full step's displacement. A raw 2-point
        // estimate would read ~2 m/s (clamped to vmax); the dt floor + EMA must
        // keep the estimate near the true velocity.
        let mut f = make_filter(Some(50.0), 50.0, 1, 1.0);
        let v_true = 0.05_f64;
        let mut pos = 0.0_f64;
        let mut t = 0u64;
        f.update(&[pos], t);
        let mut steady = 0.0;
        for _ in 0..300 {
            t += 4000;
            pos += v_true * 0.004;
            steady = f.update(&[pos], t)[0];
        }
        t += 100; // 0.1 ms later
        pos += v_true * 0.004; // a normal step's worth of displacement
        let v_after = f.update(&[pos], t)[0];
        assert!(
            v_after < 0.1,
            "filtered velocity {v_after} must not spike (steady was {steady})",
        );
        assert!(v_after.abs() <= 1.0, "stays within the vmax clamp");
    }

    #[test]
    fn velocity_filter_floor_averages_high_rate_step() {
        // Auto tau (no override): at a 1ms cadence the 50ms floor dominates, so
        // a single sample after a velocity step moves only a few percent toward
        // the instantaneous estimate, then converges over many samples.
        let mut f = make_filter(None, 50.0, 1, 10.0);
        let mut t = 0u64;
        let mut pos = 0.0_f64;
        f.update(&[pos], t);
        for _ in 0..10 {
            t += 1000;
            let _ = f.update(&[pos], t)[0];
        }
        let v_step = 1.0_f64;
        t += 1000;
        pos += v_step * 0.001;
        let single = f.update(&[pos], t)[0];
        assert!(
            single < 0.1,
            "one sample should not jump to the step velocity (got {single})",
        );
        let mut v = 0.0;
        for _ in 0..2000 {
            t += 1000;
            pos += v_step * 0.001;
            v = f.update(&[pos], t)[0];
        }
        assert!(
            (v - v_step).abs() < 0.05,
            "should converge to the step velocity (got {v})",
        );
    }

    #[test]
    fn velocity_filter_reset_clears_state() {
        let mut f = make_filter(Some(20.0), 50.0, 1, 10.0);
        f.update(&[0.0], 0);
        f.update(&[0.01], 4000);
        f.reset();
        // First sample after reset reports zero velocity again.
        let v = f.update(&[1.0], 8000)[0];
        assert_eq!(v, 0.0, "reset should restart the velocity ramp from zero");
    }

    // -------------------------------------------------------------------
    // Vector smoother
    // -------------------------------------------------------------------

    #[test]
    fn vector_smoother_piper_rtc_target_moves_forward_without_run_up() {
        const START_DEG: f64 = 11.2;
        const END_DEG: f64 = 71.5;
        const J2: usize = 1;
        const LEADER_HISTORY: u64 = 4;
        const PEAK_SAMPLE: u64 = 25;
        const CRUISE_SAMPLE: u64 = PEAK_SAMPLE + 3;
        let start = START_DEG.to_radians();
        let end = END_DEG.to_radians();
        let mut smoother = VectorSmoother::new(
            MotionLimits::uniform(6, 1.5, 3.0, 30.0, 0.25),
            0.005,
            true,
            RobotCommandKind::JointPosition,
            ChannelCommandDefaults::default(),
            LeaderVelocityFilterConfig::default(),
        );
        let mut follower = [0.0, start, 0.0, 0.0, 0.0, 0.0];
        smoother.seed(&follower);
        let mut target = follower;
        // Establish a fast leader estimate while the follower is held at start.
        for sample in 0..LEADER_HISTORY {
            target[J2] = start + 0.003 - (LEADER_HISTORY - sample) as f64 * 1.5 / 30.0;
            smoother.set_target(&target, sample * 1_000_000 / 30);
        }

        let mut min_q = start;
        let mut min_v: f64 = 0.0;
        let mut max_steady_error: f64 = 0.0;
        let mut max_error: f64 = 0.0;
        let mut sample = 0_u64;
        while target[J2] < end {
            // Start with a close waypoint and a fast estimate, then ramp up to
            // 1.5 rad/s and finish the rising leg at 1.2 rad/s.
            let speed = if sample <= PEAK_SAMPLE {
                sample as f64 * 0.06
            } else {
                (1.5 - (sample - PEAK_SAMPLE) as f64 * 0.1).max(1.2)
            };
            target[J2] = if sample == 0 {
                start + 0.003
            } else {
                (target[J2] + speed / 30.0).min(end)
            };
            target[2] += 0.02 / 30.0;
            let leader_tick = sample + LEADER_HISTORY;
            let timestamp_us = leader_tick * 1_000_000 / 30;
            smoother.set_target(&target, timestamp_us);
            if sample == 0 {
                let estimate = smoother.velocity_filter.as_ref().unwrap().filtered[J2];
                assert!((1.2..=1.5).contains(&estimate));
            }

            // Sample the six-axis command at 200 Hz with an ideal following
            // plant so the tracking-error guard uses the prior command.
            let first_tick = timestamp_us.div_ceil(5_000);
            let next_tick = ((leader_tick + 1) * 1_000_000 / 30).div_ceil(5_000);
            for _ in first_tick..next_tick {
                let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(Some(&follower))
                else {
                    panic!("expected a six-axis joint command");
                };
                assert_eq!(cmd.values[0], 0.0);
                follower.copy_from_slice(&cmd.values[..6]);
                min_q = min_q.min(follower[J2]);
                min_v = min_v.min(smoother.engine.as_ref().unwrap().input.current_velocity[J2]);
                let error = (target[J2] - follower[J2]).abs();
                max_error = max_error.max(error);
                if sample >= CRUISE_SAMPLE {
                    max_steady_error = max_steady_error.max(error);
                }
            }
            sample += 1;
        }

        assert!(min_q >= start - 1e-4, "minimum position: {min_q} rad");
        assert!(min_v >= -1e-9, "reverse velocity: {min_v} rad/s");
        assert!(
            max_error.to_degrees() < 10.0,
            "peak error exceeds 10°: {:.3}°",
            max_error.to_degrees()
        );
        assert!(
            max_steady_error.to_degrees() < 8.0,
            "steady error exceeds 8°: {:.3}°",
            max_steady_error.to_degrees()
        );
    }

    #[test]
    fn vector_smoother_converges_to_target() {
        let limits = MotionLimits::uniform(2, 2.0, 20.0, 200.0, 10.0);
        let mut smoother = VectorSmoother::new(
            limits,
            0.01,
            true,
            RobotCommandKind::JointPosition,
            ChannelCommandDefaults::default(),
            LeaderVelocityFilterConfig::default(),
        );
        smoother.seed(&[0.0, 0.0]);
        smoother.set_target(&[1.0, -0.5], 1_000_000);
        let follower = [0.0, 0.0];
        let mut last = vec![0.0, 0.0];
        for _ in 0..2000 {
            if let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(Some(&follower[..])) {
                last = cmd.values[..2].to_vec();
            }
            // A wedge guard with tracking error 10.0 never trips here.
        }
        assert!(
            (last[0] - 1.0).abs() < 1e-2,
            "joint0 did not converge: {}",
            last[0]
        );
        assert!(
            (last[1] + 0.5).abs() < 1e-2,
            "joint1 did not converge: {}",
            last[1]
        );
    }

    #[test]
    fn vector_smoother_decelerates_in_place_after_leader_stale() {
        let dt = 0.004;
        let limits = MotionLimits::uniform(1, 2.0, 20.0, 200.0, 10.0);
        let mut smoother = VectorSmoother::new(
            limits,
            dt,
            true,
            RobotCommandKind::JointPosition,
            ChannelCommandDefaults::default(),
            LeaderVelocityFilterConfig::default(),
        );
        smoother.seed(&[0.0]);
        smoother.set_target(&[0.0], 0);
        smoother.set_target(&[0.05], 250_000);
        smoother.set_target(&[0.10], 500_000);

        let mut positions = Vec::new();
        for _ in 0..80 {
            if let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(Some(&[0.0])) {
                positions.push(cmd.values[0]);
            }
        }
        let at_stale = *positions.last().expect("samples before stale");
        assert!(
            at_stale < 0.15,
            "expected to stop mid-approach, got {at_stale}"
        );

        smoother.decelerate_to_stop();
        let mut settled = Vec::new();
        for _ in 0..400 {
            if let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(Some(&[0.0])) {
                settled.push(cmd.values[0]);
            }
        }
        let final_pos = *settled.last().expect("samples after stale");
        let tail: Vec<f64> = settled.iter().copied().rev().take(50).collect();
        let tail_span = tail.iter().copied().fold(f64::MIN, f64::max)
            - tail.iter().copied().fold(f64::MAX, f64::min);
        assert!(
            tail_span < 1e-3,
            "command kept drifting after decelerate_to_stop: tail span {tail_span}"
        );
        assert!(
            (final_pos - at_stale).abs() < 0.05,
            "deceleration should stop near the stale position ({at_stale}), not chase the leader target (got {final_pos})"
        );
        assert!(
            final_pos < 0.15,
            "should not keep chasing the distant leader target: {final_pos}"
        );
    }

    #[test]
    fn vector_smoother_respects_velocity_limit() {
        let dt = 0.01;
        let max_velocity = 1.0;
        let limits = MotionLimits::uniform(1, max_velocity, 50.0, 500.0, 10.0);
        let mut smoother = VectorSmoother::new(
            limits,
            dt,
            true,
            RobotCommandKind::JointPosition,
            ChannelCommandDefaults::default(),
            LeaderVelocityFilterConfig::default(),
        );
        smoother.seed(&[0.0]);
        smoother.set_target(&[100.0], 1_000_000);
        let mut prev = 0.0;
        for _ in 0..50 {
            if let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(None) {
                let step = (cmd.values[0] - prev).abs();
                assert!(
                    step <= max_velocity * dt + 1e-6,
                    "per-tick step {step} exceeded velocity limit"
                );
                prev = cmd.values[0];
            }
        }
    }

    #[test]
    fn vector_smoother_freezes_for_wedged_follower() {
        let dt = 0.01;
        // tracking error 0.05 rad; follower stuck at origin.
        let limits = MotionLimits::uniform(1, 1.0, 10.0, 100.0, 0.05);
        let mut smoother = VectorSmoother::new(
            limits,
            dt,
            true,
            RobotCommandKind::JointPosition,
            ChannelCommandDefaults::default(),
            LeaderVelocityFilterConfig::default(),
        );
        smoother.seed(&[0.0]);
        smoother.set_target(&[5.0], 1_000_000);
        let stuck = [0.0];
        let mut last = 0.0;
        for _ in 0..1000 {
            if let Some(ForwardedCommand::JointPosition(cmd)) = smoother.tick(Some(&stuck[..])) {
                last = cmd.values[0];
            }
        }
        // The published command must never lead the wedged follower by more
        // than the tracking error plus one ruckig step.
        assert!(
            last <= 0.05 + 1.0 * dt + 1e-6,
            "command ran away from wedged follower: {last}"
        );
    }

    // -------------------------------------------------------------------
    // Cartesian smoother
    // -------------------------------------------------------------------

    fn cartesian_limits() -> MotionLimits {
        MotionLimits::uniform(0, 1.0, 1.0, 1.0, 1.0).with_cartesian(CartesianMotionLimits {
            max_linear_velocity: 1.0,
            max_linear_acceleration: 10.0,
            max_linear_jerk: 100.0,
            max_angular_velocity: 2.0,
            max_angular_acceleration: 20.0,
            max_angular_jerk: 200.0,
            max_linear_tracking_error: 10.0,
            max_angular_tracking_error: 10.0,
        })
    }

    #[test]
    fn cartesian_smoother_converges_to_pose() {
        let mut smoother = CartesianSmoother::new(
            cartesian_limits(),
            0.01,
            true,
            LeaderVelocityFilterConfig::default(),
        );
        let start = Pose7 {
            timestamp_us: 0,
            values: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        };
        smoother.seed(&start);
        let half = std::f64::consts::FRAC_PI_4;
        let target = Pose7 {
            timestamp_us: 1_000_000,
            values: [0.2, -0.1, 0.3, 0.0, 0.0, half.sin(), half.cos()],
        };
        smoother.set_target(&target, 1_000_000);
        let follower = start;
        let mut last = start;
        for _ in 0..3000 {
            if let Some(ForwardedCommand::EndPose(pose)) = smoother.tick(Some(&follower)) {
                last = pose;
            }
        }
        assert!((last.values[0] - 0.2).abs() < 1e-2, "x: {}", last.values[0]);
        assert!((last.values[1] + 0.1).abs() < 1e-2, "y: {}", last.values[1]);
        assert!((last.values[2] - 0.3).abs() < 1e-2, "z: {}", last.values[2]);
        let q = pose_quat(&last);
        let angle = quat_angle_between(&q, &[0.0, 0.0, half.sin(), half.cos()]);
        assert!(
            angle < 1e-2,
            "orientation did not converge, residual {angle}"
        );
    }

    #[test]
    fn cartesian_smoother_respects_linear_velocity_limit() {
        let dt = 0.01;
        let mut smoother = CartesianSmoother::new(
            cartesian_limits(),
            dt,
            true,
            LeaderVelocityFilterConfig::default(),
        );
        let start = Pose7 {
            timestamp_us: 0,
            values: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        };
        smoother.seed(&start);
        let target = Pose7 {
            timestamp_us: 1_000_000,
            values: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        };
        smoother.set_target(&target, 1_000_000);
        let mut prev = 0.0;
        for _ in 0..50 {
            if let Some(ForwardedCommand::EndPose(pose)) = smoother.tick(None) {
                let step = (pose.values[0] - prev).abs();
                assert!(step <= 1.0 * dt + 1e-6, "linear step {step} exceeded limit");
                prev = pose.values[0];
            }
        }
    }

    // -------------------------------------------------------------------
    // Quaternion helpers
    // -------------------------------------------------------------------

    #[test]
    fn quat_slerp_takes_shortest_path() {
        let identity = [0.0, 0.0, 0.0, 1.0];
        let half_angle = std::f64::consts::PI * 0.75; // 135 deg
        let raw_target = [0.0, 0.0, half_angle.sin(), half_angle.cos()];
        let aligned = quat_align_shortest(&raw_target, &identity);
        assert!(aligned[2] < 0.0, "expected aligned qz < 0, got {aligned:?}");
        let halfway = quat_slerp(&identity, &aligned, 0.5);
        assert!(halfway[2] < 0.0);
        let expected_z = (-std::f64::consts::FRAC_PI_8).sin();
        assert!(
            (halfway[2] - expected_z).abs() < 1e-6,
            "slerp halfway qz {} != expected {}",
            halfway[2],
            expected_z,
        );
    }

    #[test]
    fn quat_angle_between_is_symmetric_and_zero_for_equal() {
        let q = [0.0, 0.0, 0.0, 1.0];
        assert!(quat_angle_between(&q, &q) < 1e-9);
        let half = std::f64::consts::FRAC_PI_4;
        let r = [0.0, 0.0, half.sin(), half.cos()];
        let a = quat_angle_between(&q, &r);
        let b = quat_angle_between(&r, &q);
        assert!((a - b).abs() < 1e-9);
        assert!((a - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn quaternion_normalization_handles_finite_extremes() {
        for magnitude in [f64::MIN_POSITIVE, f64::MAX] {
            let mut q = [0.0, 0.0, magnitude, magnitude];
            normalise_quat(&mut q);
            let expected = 1.0 / 2.0_f64.sqrt();
            assert!((q[2] - expected).abs() < 1e-12);
            assert!((q[3] - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn permit_latch_fails_closed_and_requires_new_target_generation() {
        let start = Instant::now();
        let mut latch = PermitLatch::new(Duration::from_millis(100));
        assert_eq!(
            latch.observe_permit(
                TeleopGate {
                    sequence: 10,
                    engaged: 1,
                    tracking_valid: 1,
                    filter_valid: 1,
                    ..TeleopGate::default()
                },
                start,
            ),
            PermitTransition::Rearmed
        );
        assert!(latch.may_publish(start + Duration::from_millis(99)));
        assert!(!latch.may_publish(start + Duration::from_millis(100)));
        latch.observe_target(100);
        latch.observe_permit(
            TeleopGate {
                sequence: 11,
                ..TeleopGate::default()
            },
            start + Duration::from_millis(101),
        );
        latch.observe_permit(
            TeleopGate {
                sequence: 12,
                engaged: 1,
                tracking_valid: 1,
                filter_valid: 1,
                ..TeleopGate::default()
            },
            start + Duration::from_millis(102),
        );
        assert_eq!(latch.target_decision(100), TargetDecision::Suppress);
        assert_eq!(latch.target_decision(103), TargetDecision::Accept);
    }
}
