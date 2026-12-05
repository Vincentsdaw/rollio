//! Control-plane coordinator for controller-input teleoperation routes.
//!
//! This module deliberately contains no pose mapping or trajectory code.  It
//! turns typed XR samples into private gate/parallel samples and group-level
//! mode/episode effects; the motion router remains the sole owner of motion
//! algorithms.

use iceoryx2::node::NodeWaitFailure;
use iceoryx2::prelude::*;
use rollio_bus::{
    CONTROL_EVENTS_MAX_NODES, CONTROL_EVENTS_MAX_PUBLISHERS, CONTROL_EVENTS_MAX_SUBSCRIBERS,
    CONTROL_EVENTS_SERVICE, EPISODE_COMMAND_MAX_NODES, EPISODE_COMMAND_MAX_PUBLISHERS,
    EPISODE_COMMAND_MAX_SUBSCRIBERS, EPISODE_COMMAND_SERVICE, STATE_BUFFER, STATE_MAX_NODES,
    STATE_MAX_PUBLISHERS, STATE_MAX_SUBSCRIBERS, TELEOP_STATUS_SERVICE,
};
use rollio_types::config::{ControllerInputKind, TeleopControlGroupRuntimeConfigV2};
use rollio_types::messages::{
    ControlEvent, DeviceChannelMode, EpisodeCommand, ParallelVector2, TeleopAction, TeleopGate,
    TeleopRouteHealth, TeleopRouteState, TeleopStatusMessage, XrConnectionState, XrControllerInput,
    XR_BUTTON_PRIMARY, XR_BUTTON_SECONDARY,
};
use std::collections::BTreeMap;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

type InputSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, XrControllerInput, ()>;
type HealthSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, TeleopRouteHealth, ()>;
type ModeSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, DeviceChannelMode, ()>;
type ModePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, DeviceChannelMode, ()>;
type GatePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, TeleopGate, ()>;
type ParallelPublisher = iceoryx2::port::publisher::Publisher<ipc::Service, ParallelVector2, ()>;
type EpisodePublisher = iceoryx2::port::publisher::Publisher<ipc::Service, EpisodeCommand, ()>;
type ControlSubscriber = iceoryx2::port::subscriber::Subscriber<ipc::Service, ControlEvent, ()>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ControllerRole {
    Mode,
    Episode,
}

#[derive(Debug, PartialEq)]
enum DisableReason {
    ExplicitRequest,
    OperatorAPlusB {
        healthy: bool,
    },
    ControllerInputInvalid {
        role: ControllerRole,
        connected: bool,
        tracking_valid: bool,
        sequence: u64,
    },
    RouteFault {
        route_id: String,
        sequence: u64,
    },
    ModeAcknowledgementTimeout,
    InitialReadinessTimeout,
    UnexpectedMemberMode,
    InputOrRouteHealthTimeout,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoordinatorRouteInput {
    Grip,
    Trigger,
}

#[derive(Debug, Clone)]
pub struct CoordinatorRouteConfig {
    pub route_id: String,
    pub controller: ControllerRole,
    pub input_kind: CoordinatorRouteInput,
    pub grip_threshold: Option<f32>,
    pub trigger_max_width_m: Option<f32>,
}

#[derive(Debug, Clone)]
pub struct CoordinatorConfig {
    pub toggle_disabled_following: bool,
    pub member_ids: Vec<String>,
    pub parking_members: Vec<String>,
    pub routes: Vec<CoordinatorRouteConfig>,
    pub button_chord: Duration,
    pub input_timeout: Duration,
    pub mode_ack_timeout: Duration,
    pub route_health_timeout: Duration,
    pub disabled_settle: Duration,
}

impl Default for CoordinatorConfig {
    fn default() -> Self {
        Self {
            toggle_disabled_following: false,
            member_ids: Vec::new(),
            parking_members: Vec::new(),
            routes: Vec::new(),
            button_chord: Duration::from_millis(150),
            input_timeout: Duration::from_millis(100),
            mode_ack_timeout: Duration::from_secs(1),
            route_health_timeout: Duration::from_millis(500),
            disabled_settle: Duration::from_secs(3),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GroupMode {
    AwaitingInitialReadiness,
    Stable(DeviceChannelMode),
    WaitingForModeAcks(DeviceChannelMode),
    WaitingForDisabledAcks,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputOrder {
    Accepted,
    Duplicate,
    Regressing,
}

#[derive(Debug, Default, Clone)]
pub struct ControllerInputTracker {
    last_sequence: Option<u64>,
    last_fresh_seen_at: Option<Instant>,
}

impl ControllerInputTracker {
    pub fn observe(&mut self, input: XrControllerInput, now: Instant) -> InputOrder {
        match self.last_sequence {
            Some(sequence) if input.sequence == sequence => return InputOrder::Duplicate,
            Some(sequence) if input.sequence < sequence => return InputOrder::Regressing,
            _ => self.last_sequence = Some(input.sequence),
        }
        if input.connection_state == XrConnectionState::Connected
            && input.tracking_valid != 0
            && input.trigger.is_finite()
            && input.grip.is_finite()
        {
            self.last_fresh_seen_at = Some(now);
        }
        InputOrder::Accepted
    }

    pub fn last_fresh_seen_at(&self) -> Option<Instant> {
        self.last_fresh_seen_at
    }

    fn healthy_at(&self, now: Instant, timeout: Duration) -> bool {
        self.last_fresh_seen_at
            .is_some_and(|seen| now.duration_since(seen) < timeout)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RouteHealthObservation {
    pub state: TeleopRouteState,
    pub sequence: u64,
    pub last_seen_at: Instant,
}

#[derive(Debug, Clone)]
pub enum CoordinatorEffect {
    SetGroupPermit(bool),
    PublishRouteGate {
        route_id: String,
        gate: TeleopGate,
    },
    PublishParallelTarget {
        route_id: String,
        target: ParallelVector2,
    },
    SetMemberMode {
        member_id: String,
        mode: DeviceChannelMode,
    },
    Episode(EpisodeCommand),
}

impl CoordinatorEffect {
    pub fn is_member_mode_command(&self) -> bool {
        matches!(self, Self::SetMemberMode { .. })
    }

    pub fn is_mode_toggle(&self) -> bool {
        matches!(
            self,
            Self::SetMemberMode {
                mode: DeviceChannelMode::FreeDrive | DeviceChannelMode::CommandFollowing,
                ..
            }
        )
    }

    pub fn is_episode_command(&self) -> bool {
        matches!(self, Self::Episode(_))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EpisodeButton {
    Trigger,
    Abort,
}

#[derive(Debug)]
pub struct CoordinatorState {
    config: CoordinatorConfig,
    mode: GroupMode,
    initial_readiness_deadline: Instant,
    permit: bool,
    member_modes: BTreeMap<String, DeviceChannelMode>,
    reported_members: BTreeMap<String, bool>,
    member_seen_at: BTreeMap<String, Instant>,
    pending_a_since: Option<Instant>,
    a_held: bool,
    pending_episode: Option<(EpisodeButton, Instant)>,
    a_b_latched: bool,
    parking: bool,
    recording_after_operator_disable: bool,
    episode_buttons_latched: bool,
    disabled_started_at: Option<Instant>,
    mode_change_deadline: Option<Instant>,
    route_health: BTreeMap<String, RouteHealthObservation>,
    input_sources: BTreeMap<ControllerRole, ControllerInputTracker>,
    arm_adapters: BTreeMap<String, ArmInputAdapter>,
    last_permit: Option<bool>,
}

impl CoordinatorState {
    pub fn new(config: CoordinatorConfig, start: Instant) -> Self {
        let initial_readiness_deadline = start + config.mode_ack_timeout;
        let member_modes = config
            .member_ids
            .iter()
            .map(|id| (id.clone(), DeviceChannelMode::Disabled))
            .collect();
        let reported_members = config
            .member_ids
            .iter()
            .map(|id| (id.clone(), false))
            .collect();
        let arm_adapters = config
            .routes
            .iter()
            .filter(|route| route.input_kind == CoordinatorRouteInput::Grip)
            .map(|route| {
                (
                    route.route_id.clone(),
                    ArmInputAdapter::new(route.grip_threshold.unwrap_or(0.5)),
                )
            })
            .collect();
        Self {
            config,
            mode: GroupMode::AwaitingInitialReadiness,
            initial_readiness_deadline,
            permit: false,
            member_modes,
            reported_members,
            member_seen_at: BTreeMap::new(),
            pending_a_since: None,
            a_held: false,
            pending_episode: None,
            a_b_latched: false,
            parking: false,
            recording_after_operator_disable: false,
            episode_buttons_latched: false,
            disabled_started_at: None,
            mode_change_deadline: None,
            route_health: BTreeMap::new(),
            input_sources: BTreeMap::new(),
            arm_adapters,
            last_permit: None,
        }
    }

    /// Observability only: uses the same state/health checks as the control gate.
    fn status_json(&self, group_id: &str, now: Instant) -> serde_json::Value {
        let (phase, target) = match self.mode {
            GroupMode::AwaitingInitialReadiness => ("initializing", None),
            GroupMode::Stable(mode) => ("stable", Some(mode.as_str())),
            GroupMode::WaitingForModeAcks(mode) => ("switching", Some(mode.as_str())),
            GroupMode::WaitingForDisabledAcks => ("switching", Some("disabled")),
        };
        let members: Vec<_> = self
            .config
            .member_ids
            .iter()
            .map(|id| {
                let mode = self
                    .member_seen_at
                    .get(id)
                    .is_some_and(|seen| now.duration_since(*seen) < Duration::from_millis(2500))
                    .then(|| self.member_modes.get(id).map(|m| m.as_str()))
                    .flatten();
                serde_json::json!({"id": id, "mode": mode})
            })
            .collect();
        let mut blockers = Vec::new();
        if !self.all_members_reported() {
            blockers.push("awaiting_member_reports");
        }
        if members.iter().any(|member| member["mode"].is_null()) {
            blockers.push("member_feedback_missing");
        }
        if phase == "switching" {
            blockers.push("mode_switch_in_progress");
        }
        if self.mode != GroupMode::Stable(DeviceChannelMode::CommandFollowing) {
            blockers.push("not_command_following");
        }
        if !self.ready_inputs_and_routes(now) {
            blockers.push("controller_or_route_unhealthy");
        }
        if self.mode == GroupMode::Stable(DeviceChannelMode::Disabled)
            && !self.can_accept_mode_toggle(now)
        {
            blockers.push("disabled_settling");
        }
        serde_json::json!({"type": "teleop_status", "group_id": group_id,
            "timestamp_us": now_us(), "phase": phase, "target_mode": target,
            "members": members, "following_permitted": self.permit && self.compute_permit(now),
            "can_toggle": self.can_accept_mode_toggle(now) && self.ready_inputs_and_routes(now),
            "toggle_disabled_following": self.config.toggle_disabled_following, "blockers": blockers})
    }

    pub fn permit(&self) -> bool {
        self.permit
    }

    pub fn disabled_started_at(&self) -> Option<Instant> {
        self.disabled_started_at
    }

    pub fn can_accept_mode_toggle(&self, now: Instant) -> bool {
        match self.mode {
            GroupMode::Stable(DeviceChannelMode::Disabled) => {
                let all_disabled = self
                    .config
                    .member_ids
                    .iter()
                    .all(|id| self.member_modes.get(id) == Some(&DeviceChannelMode::Disabled));
                all_disabled
                    && self.disabled_started_at.is_some_and(|started| {
                        now.duration_since(started) >= self.config.disabled_settle
                    })
            }
            GroupMode::Stable(DeviceChannelMode::FreeDrive)
            | GroupMode::Stable(DeviceChannelMode::CommandFollowing) => true,
            _ => false,
        }
    }

    pub fn observe_controller_input(
        &mut self,
        role: ControllerRole,
        input: XrControllerInput,
        now: Instant,
    ) -> Vec<CoordinatorEffect> {
        let tracker = self.input_sources.entry(role).or_default();
        if tracker.observe(input, now) != InputOrder::Accepted {
            return Vec::new();
        }

        let connected = input.connection_state == XrConnectionState::Connected;
        let tracking_valid = input.tracking_valid != 0;
        let chord = connected
            && (input.buttons_bitset & (XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY))
                == (XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY);
        if role == ControllerRole::Mode {
            if chord {
                if self.a_b_latched {
                    return Vec::new();
                }
                self.a_b_latched = true;
                let healthy = tracking_valid && self.ready_inputs_and_routes(now);
                let park = healthy
                    && self.mode == GroupMode::Stable(DeviceChannelMode::CommandFollowing)
                    && !self.config.parking_members.is_empty();
                let mut effects =
                    self.force_disabled_with_reason(now, DisableReason::OperatorAPlusB { healthy });
                if park {
                    for effect in &mut effects {
                        if let CoordinatorEffect::SetMemberMode { member_id, mode } = effect {
                            if self.config.parking_members.contains(member_id) {
                                *mode = DeviceChannelMode::Park;
                            }
                        }
                    }
                    self.parking = true;
                }
                return effects;
            }
            let primary = (input.buttons_bitset & XR_BUTTON_PRIMARY) != 0;
            let secondary = (input.buttons_bitset & XR_BUTTON_SECONDARY) != 0;
            if !primary && !secondary {
                self.a_b_latched = false;
            }
            if !tracking_valid || !connected {
                if matches!(self.mode, GroupMode::Stable(_)) {
                    return self.force_disabled_with_reason(
                        now,
                        DisableReason::ControllerInputInvalid {
                            role,
                            connected,
                            tracking_valid,
                            sequence: input.sequence,
                        },
                    );
                }
                return Vec::new();
            }
            if primary && !secondary && !self.a_held && !self.a_b_latched {
                self.pending_a_since.get_or_insert(now);
            } else if !primary {
                self.pending_a_since = None;
            }
            self.a_held = primary;
            return self.route_input_effects(role, input, now, tracking_valid);
        }

        if !connected || !tracking_valid {
            if self
                .config
                .routes
                .iter()
                .any(|route| route.controller == role)
            {
                return self.force_disabled_with_reason(
                    now,
                    DisableReason::ControllerInputInvalid {
                        role,
                        connected,
                        tracking_valid,
                        sequence: input.sequence,
                    },
                );
            }
            return Vec::new();
        }
        let primary = (input.buttons_bitset & XR_BUTTON_PRIMARY) != 0;
        let secondary = (input.buttons_bitset & XR_BUTTON_SECONDARY) != 0;
        if primary && secondary {
            self.episode_buttons_latched = true;
            self.pending_episode = None;
            // X+Y suppresses recording buttons only; a left-arm route still follows.
            return self.route_input_effects(role, input, now, tracking_valid);
        }
        if !primary && !secondary {
            self.episode_buttons_latched = false;
            self.pending_episode = None;
        } else if !self.episode_buttons_latched {
            self.pending_episode.get_or_insert((
                if primary {
                    EpisodeButton::Trigger
                } else {
                    EpisodeButton::Abort
                },
                now,
            ));
        }
        self.route_input_effects(role, input, now, tracking_valid)
    }

    fn route_input_effects(
        &mut self,
        role: ControllerRole,
        input: XrControllerInput,
        _now: Instant,
        tracking_valid: bool,
    ) -> Vec<CoordinatorEffect> {
        let mut effects = Vec::new();
        let permit = self.permit;
        for route in self
            .config
            .routes
            .iter()
            .filter(|route| route.controller == role)
        {
            match route.input_kind {
                CoordinatorRouteInput::Grip => {
                    let adapter = self
                        .arm_adapters
                        .entry(route.route_id.clone())
                        .or_insert_with(|| {
                            ArmInputAdapter::new(route.grip_threshold.unwrap_or(0.5))
                        });
                    effects.push(CoordinatorEffect::PublishRouteGate {
                        route_id: route.route_id.clone(),
                        gate: adapter.observe(input, permit && tracking_valid),
                    });
                }
                CoordinatorRouteInput::Trigger => {
                    if tracking_valid {
                        if let Some(target) =
                            parallel_target(&input, route.trigger_max_width_m.unwrap_or(0.07))
                        {
                            effects.push(CoordinatorEffect::PublishParallelTarget {
                                route_id: route.route_id.clone(),
                                target,
                            });
                        }
                    }
                }
            }
        }
        effects
    }

    pub fn observe_member_mode(
        &mut self,
        member_id: &str,
        mode: DeviceChannelMode,
        now: Instant,
    ) -> Vec<CoordinatorEffect> {
        if self.member_modes.contains_key(member_id) {
            self.member_modes.insert(member_id.to_owned(), mode);
            self.reported_members.insert(member_id.to_owned(), true);
            self.member_seen_at.insert(member_id.to_owned(), now);
        }
        let mut effects = Vec::new();
        match self.mode {
            GroupMode::AwaitingInitialReadiness => effects.extend(self.check_initial_modes(now)),
            GroupMode::WaitingForModeAcks(target) => {
                if self.all_members_in_mode(target) {
                    self.mode = GroupMode::Stable(target);
                    self.mode_change_deadline = None;
                    effects.extend(self.disarm_grip_routes());
                    effects.push(CoordinatorEffect::SetGroupPermit(self.compute_permit(now)));
                }
            }
            GroupMode::WaitingForDisabledAcks => {
                if self.all_members_reported()
                    && self.all_members_in_mode(DeviceChannelMode::Disabled)
                {
                    self.mode = GroupMode::Stable(DeviceChannelMode::Disabled);
                    self.parking = false;
                    self.mode_change_deadline = None;
                    self.disabled_started_at.get_or_insert(now);
                }
            }
            GroupMode::Stable(expected)
                if self.config.toggle_disabled_following && mode != expected =>
            {
                effects.extend(
                    self.force_disabled_with_reason(now, DisableReason::UnexpectedMemberMode),
                );
            }
            GroupMode::Stable(_) => {}
        }
        effects
    }

    fn check_initial_modes(&mut self, now: Instant) -> Vec<CoordinatorEffect> {
        if !self.all_members_reported() || !self.ready_inputs_and_routes(now) {
            return Vec::new();
        }
        if self.all_members_in_mode(DeviceChannelMode::Disabled) {
            self.mode = GroupMode::Stable(DeviceChannelMode::Disabled);
            self.disabled_started_at.get_or_insert(now);
        } else if self.config.toggle_disabled_following {
            // A coordinator restart requires a new deliberate press from Disabled.
            return self.force_disabled(now);
        } else if self.member_modes.values().all(|mode| {
            matches!(
                mode,
                DeviceChannelMode::FreeDrive | DeviceChannelMode::CommandFollowing
            )
        }) {
            self.mode = GroupMode::Stable(DeviceChannelMode::FreeDrive);
        }
        Vec::new()
    }

    pub fn observe_route_health(
        &mut self,
        route_id: &str,
        health: TeleopRouteHealth,
        now: Instant,
    ) -> Vec<CoordinatorEffect> {
        let entry = self.route_health.entry(route_id.to_owned());
        let update = match entry {
            std::collections::btree_map::Entry::Vacant(entry) => {
                entry.insert(RouteHealthObservation {
                    state: health.state,
                    sequence: health.sequence,
                    last_seen_at: now,
                });
                true
            }
            std::collections::btree_map::Entry::Occupied(mut entry) => {
                let previous = entry.get();
                if health.sequence <= previous.sequence {
                    false
                } else {
                    entry.insert(RouteHealthObservation {
                        state: health.state,
                        sequence: health.sequence,
                        last_seen_at: now,
                    });
                    true
                }
            }
        };
        if update
            && health.state == TeleopRouteState::Faulted
            && !matches!(self.mode, GroupMode::AwaitingInitialReadiness)
        {
            return self.force_disabled_with_reason(
                now,
                DisableReason::RouteFault {
                    route_id: route_id.to_owned(),
                    sequence: health.sequence,
                },
            );
        }
        Vec::new()
    }

    pub fn force_disabled(&mut self, now: Instant) -> Vec<CoordinatorEffect> {
        self.force_disabled_with_reason(now, DisableReason::ExplicitRequest)
    }

    fn force_disabled_with_reason(
        &mut self,
        now: Instant,
        reason: DisableReason,
    ) -> Vec<CoordinatorEffect> {
        let was_active = self.recording_after_operator_disable
            || self.permit
            || self.parking
            || matches!(
                self.mode,
                GroupMode::WaitingForModeAcks(_)
                    | GroupMode::Stable(DeviceChannelMode::CommandFollowing)
                    | GroupMode::Stable(DeviceChannelMode::FreeDrive)
            );
        let already_disabling = self.mode == GroupMode::WaitingForDisabledAcks
            || (self.mode == GroupMode::Stable(DeviceChannelMode::Disabled)
                && self.all_members_in_mode(DeviceChannelMode::Disabled));
        if !already_disabling || self.parking {
            eprintln!(
                "rollio-teleop-coordinator: timestamp_us={} monotonic_now={now:?} entering Disabled from={:?} reason={reason:?} member_modes={:?} reported_members={:?} input_sources={:?} route_health={:?}",
                now_us(),
                self.mode,
                self.member_modes,
                self.reported_members,
                self.input_sources,
                self.route_health,
            );
        }
        self.permit = false;
        self.recording_after_operator_disable =
            was_active
                && (self.config.toggle_disabled_following || !self.config.parking_members.is_empty())
                && matches!(reason, DisableReason::OperatorAPlusB { healthy: true });
        // Invalidate button edges collected before the disable transition.
        self.pending_a_since = None;
        self.pending_episode = None;
        self.mode = if already_disabling {
            self.mode
        } else {
            GroupMode::WaitingForDisabledAcks
        };
        if !already_disabling {
            self.mode_change_deadline = Some(now + self.config.mode_ack_timeout);
        } else if matches!(self.mode, GroupMode::Stable(DeviceChannelMode::Disabled)) {
            self.mode_change_deadline = None;
        }
        if matches!(self.mode, GroupMode::Stable(DeviceChannelMode::Disabled)) {
            self.disabled_started_at.get_or_insert(now);
        } else if !already_disabling {
            self.disabled_started_at = None;
        }
        let mut effects = vec![CoordinatorEffect::SetGroupPermit(false)];
        if was_active && !self.recording_after_operator_disable {
            // Idempotent stop cannot turn Pending into Keep or Idle into Recording.
            effects.push(CoordinatorEffect::Episode(EpisodeCommand::Stop));
        }
        for route in &self.config.routes {
            if route.input_kind == CoordinatorRouteInput::Grip {
                if let Some(adapter) = self.arm_adapters.get_mut(&route.route_id) {
                    effects.push(CoordinatorEffect::PublishRouteGate {
                        route_id: route.route_id.clone(),
                        gate: adapter.disarm(now_us()),
                    });
                }
            }
        }
        let cancel_parking = std::mem::take(&mut self.parking);
        if !already_disabling || cancel_parking {
            for member_id in &self.config.member_ids {
                effects.push(CoordinatorEffect::SetMemberMode {
                    member_id: member_id.clone(),
                    mode: DeviceChannelMode::Disabled,
                });
            }
        }
        effects
    }

    pub fn tick(&mut self, now: Instant) -> Vec<CoordinatorEffect> {
        let mut effects = Vec::new();
        if self.mode == GroupMode::AwaitingInitialReadiness {
            effects.extend(self.check_initial_modes(now));
        }
        if matches!(
            self.mode,
            GroupMode::WaitingForModeAcks(_) | GroupMode::WaitingForDisabledAcks
        ) && self.mode_ack_expired(now)
        {
            effects.extend(
                self.force_disabled_with_reason(now, DisableReason::ModeAcknowledgementTimeout),
            );
        }
        if matches!(self.mode, GroupMode::AwaitingInitialReadiness)
            && now >= self.initial_readiness_deadline
            && (!self.all_members_reported() || !self.ready_inputs_and_routes(now))
        {
            effects.extend(
                self.force_disabled_with_reason(now, DisableReason::InitialReadinessTimeout),
            );
        }
        if (self.parking || matches!(self.mode, GroupMode::Stable(_)))
            && (!self.ready_inputs_and_routes(now) || self.mode_ack_expired(now))
        {
            let reason = if self.mode_ack_expired(now) {
                DisableReason::ModeAcknowledgementTimeout
            } else {
                DisableReason::InputOrRouteHealthTimeout
            };
            effects.extend(self.force_disabled_with_reason(now, reason));
        }

        let episode_ready = self
            .pending_episode
            .is_some_and(|(_, since)| now.duration_since(since) >= self.config.button_chord);
        if episode_ready {
            self.episode_buttons_latched = true;
            let (button, _) = self
                .pending_episode
                .take()
                .expect("episode_ready implies pending episode");
            self.pending_a_since = None;
            effects.push(CoordinatorEffect::Episode(match button {
                EpisodeButton::Trigger => EpisodeCommand::Trigger,
                EpisodeButton::Abort => EpisodeCommand::Abort,
            }));
        } else if let Some(since) = self.pending_a_since {
            if now.duration_since(since) >= self.config.button_chord {
                self.pending_a_since = None;
                if self.can_accept_mode_toggle(now) {
                    if self.config.toggle_disabled_following
                        && self.mode == GroupMode::Stable(DeviceChannelMode::CommandFollowing)
                    {
                        effects.extend(self.force_disabled(now));
                        return effects;
                    }
                    let target = match self.mode {
                        GroupMode::Stable(DeviceChannelMode::Disabled)
                            if self.config.toggle_disabled_following =>
                        {
                            DeviceChannelMode::CommandFollowing
                        }
                        GroupMode::Stable(DeviceChannelMode::FreeDrive) => {
                            DeviceChannelMode::CommandFollowing
                        }
                        GroupMode::Stable(DeviceChannelMode::CommandFollowing)
                        | GroupMode::Stable(DeviceChannelMode::Disabled) => {
                            DeviceChannelMode::FreeDrive
                        }
                        _ => return effects,
                    };
                    self.permit = false;
                    self.mode = GroupMode::WaitingForModeAcks(target);
                    self.mode_change_deadline = Some(now + self.config.mode_ack_timeout);
                    if !self.recording_after_operator_disable {
                        effects.push(CoordinatorEffect::Episode(EpisodeCommand::Stop));
                    }
                    effects.push(CoordinatorEffect::SetGroupPermit(false));
                    effects.extend(self.disarm_grip_routes());
                    effects.extend(self.config.member_ids.iter().map(|member_id| {
                        CoordinatorEffect::SetMemberMode {
                            member_id: member_id.clone(),
                            mode: target,
                        }
                    }));
                }
            }
        }

        let permit = self.compute_permit(now);
        if permit {
            self.recording_after_operator_disable = false;
        }
        if self.last_permit != Some(permit) {
            let was_permitted = self.last_permit.unwrap_or(self.permit);
            self.last_permit = Some(permit);
            self.permit = permit;
            effects.push(CoordinatorEffect::SetGroupPermit(permit));
            if was_permitted && !permit {
                effects.extend(self.disarm_grip_routes());
            }
        }
        effects
    }

    fn disarm_grip_routes(&mut self) -> Vec<CoordinatorEffect> {
        let timestamp_us = now_us();
        self.config
            .routes
            .iter()
            .filter(|route| route.input_kind == CoordinatorRouteInput::Grip)
            .filter_map(|route| {
                self.arm_adapters.get_mut(&route.route_id).map(|adapter| {
                    CoordinatorEffect::PublishRouteGate {
                        route_id: route.route_id.clone(),
                        gate: adapter.disarm(timestamp_us),
                    }
                })
            })
            .collect()
    }

    fn mode_ack_expired(&self, now: Instant) -> bool {
        self.mode_change_deadline
            .is_some_and(|deadline| now >= deadline)
    }

    fn all_members_reported(&self) -> bool {
        self.config
            .member_ids
            .iter()
            .all(|id| self.reported_members.get(id).copied().unwrap_or(false))
    }

    fn all_members_in_mode(&self, mode: DeviceChannelMode) -> bool {
        self.config
            .member_ids
            .iter()
            .all(|id| self.member_modes.get(id) == Some(&mode))
    }

    fn ready_inputs_and_routes(&self, now: Instant) -> bool {
        // Mode input is always required for a group. Route controllers are
        // required as well; an absent tracker must not be treated as healthy.
        let inputs_ready = self
            .input_sources
            .get(&ControllerRole::Mode)
            .is_some_and(|tracker| tracker.healthy_at(now, self.config.input_timeout))
            && self.config.routes.iter().all(|route| {
                self.input_sources
                    .get(&route.controller)
                    .is_some_and(|tracker| tracker.healthy_at(now, self.config.input_timeout))
            });
        let routes_ready = self.config.routes.iter().all(|route| {
            self.route_health
                .get(&route.route_id)
                .is_some_and(|health| {
                    health.state != TeleopRouteState::Faulted
                        && now.duration_since(health.last_seen_at)
                            < self.config.route_health_timeout
                })
        });
        inputs_ready && (self.config.routes.is_empty() || routes_ready)
    }

    fn compute_permit(&self, now: Instant) -> bool {
        matches!(
            self.mode,
            GroupMode::Stable(DeviceChannelMode::CommandFollowing)
        ) && self.ready_inputs_and_routes(now)
    }
}

#[derive(Debug, Clone)]
pub struct ArmInputAdapter {
    threshold: f32,
    last_engaged: u8,
    last_sequence: u64,
}

impl ArmInputAdapter {
    pub fn new(threshold: f32) -> Self {
        Self {
            threshold: threshold.clamp(0.0, 1.0),
            last_engaged: 0,
            last_sequence: 0,
        }
    }

    pub fn observe(&mut self, input: XrControllerInput, permit: bool) -> TeleopGate {
        let valid = input.connection_state == XrConnectionState::Connected
            && input.tracking_valid != 0
            && input.grip.is_finite();
        if valid {
            self.last_engaged = u8::from(input.grip.clamp(0.0, 1.0) >= self.threshold);
        }
        let sequence = self.next_sequence(input.sequence);
        TeleopGate {
            timestamp_us: input.timestamp_us,
            sequence,
            engaged: self.last_engaged,
            tracking_valid: u8::from(valid),
            filter_valid: u8::from(valid && permit),
            action: TeleopAction::None,
            reserved: [0; 4],
        }
    }

    /// Publish a fail-closed gate without changing the physical Grip latch.
    /// The sequence must remain monotonic so a router cannot discard the
    /// safety transition as an old sample.
    pub fn disarm(&mut self, timestamp_us: u64) -> TeleopGate {
        TeleopGate {
            timestamp_us,
            sequence: self.next_sequence(0),
            engaged: self.last_engaged,
            tracking_valid: 1,
            filter_valid: 0,
            action: TeleopAction::None,
            reserved: [0; 4],
        }
    }

    fn next_sequence(&mut self, requested: u64) -> u64 {
        let sequence = requested.max(self.last_sequence.saturating_add(1));
        self.last_sequence = sequence;
        sequence
    }
}

pub fn trigger_to_gripper_width(trigger: f32, max_width_m: f32) -> f32 {
    (1.0 - trigger.clamp(0.0, 1.0)) * max_width_m
}

pub fn parallel_target(input: &XrControllerInput, max_width_m: f32) -> Option<ParallelVector2> {
    if input.connection_state != XrConnectionState::Connected
        || input.tracking_valid == 0
        || !input.trigger.is_finite()
    {
        return None;
    }
    Some(ParallelVector2::from_slice(
        input.timestamp_us,
        &[trigger_to_gripper_width(input.trigger, max_width_m) as f64],
    ))
}

pub fn resolve_effect_priority(mut candidates: Vec<CoordinatorEffect>) -> Vec<CoordinatorEffect> {
    let has_disable = candidates.iter().any(|effect| {
        matches!(
            effect,
            CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Disabled,
                ..
            }
        )
    });
    let cancelled: Vec<_> = candidates
        .iter()
        .filter_map(|effect| match effect {
            CoordinatorEffect::SetMemberMode {
                member_id,
                mode: DeviceChannelMode::Disabled,
            } => Some(member_id.clone()),
            _ => None,
        })
        .collect();
    if has_disable
        || candidates.iter().any(|effect| {
            matches!(
                effect,
                CoordinatorEffect::SetMemberMode {
                    mode: DeviceChannelMode::Park,
                    ..
                }
            )
        })
    {
        candidates.retain(|effect| match effect {
            CoordinatorEffect::Episode(EpisodeCommand::Stop)
            | CoordinatorEffect::SetGroupPermit(false)
            | CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Disabled,
                ..
            } => true,
            CoordinatorEffect::SetMemberMode {
                member_id,
                mode: DeviceChannelMode::Park,
            } => !cancelled.contains(member_id),
            // A valid gate from the same drain round must not be published
            // after an A+B/fault disable effect.
            CoordinatorEffect::PublishRouteGate { gate, .. } => gate.filter_valid == 0,
            _ => false,
        });
    }
    candidates
}

struct RuntimeRoutePorts {
    route_id: String,
    gate_publisher: Option<GatePublisher>,
    parallel_publisher: Option<ParallelPublisher>,
    health_subscriber: HealthSubscriber,
}

struct RuntimeMemberPorts {
    member_id: String,
    mode_subscriber: ModeSubscriber,
    mode_publisher: ModePublisher,
}

/// Run one control-group coordinator.  All state interpretation happens in
/// [`CoordinatorState`]; this loop only drains/opens IPC ports and publishes
/// its effects.
pub fn run_coordinator(
    config: TeleopControlGroupRuntimeConfigV2,
) -> Result<(), Box<dyn std::error::Error>> {
    let node = NodeBuilder::new()
        .signal_handling_mode(SignalHandlingMode::Disabled)
        .create::<ipc::Service>()?;
    let mode_input = open_input_subscriber(&node, &config.mode_controller_input_topic)?;
    let episode_input = open_input_subscriber(&node, &config.episode_controller_input_topic)?;
    let permit_publisher = open_gate_publisher(&node, &config.permit_topic)?;
    let episode_publisher = open_episode_publisher(&node)?;
    let control_subscriber = open_control_subscriber(&node)?;
    // Monitoring is best effort and must not become a dependency of motion control.
    let status_publisher = (|| -> Result<_, Box<dyn std::error::Error>> {
        let name: ServiceName = TELEOP_STATUS_SERVICE.try_into()?;
        Ok(node
            .service_builder(&name)
            .publish_subscribe::<TeleopStatusMessage>()
            .subscriber_max_buffer_size(STATE_BUFFER)
            .max_publishers(STATE_MAX_PUBLISHERS)
            .max_subscribers(STATE_MAX_SUBSCRIBERS)
            .max_nodes(STATE_MAX_NODES)
            .open_or_create()?
            .publisher_builder()
            .backpressure_strategy(BackpressureStrategy::DiscardData)
            .create()?)
    })()
    .ok();
    let members = config
        .members
        .iter()
        .map(|member| {
            Ok(RuntimeMemberPorts {
                member_id: member.member_id.clone(),
                mode_subscriber: open_mode_subscriber(&node, &member.info_mode_topic)?,
                mode_publisher: open_mode_publisher(&node, &member.control_mode_topic)?,
            })
        })
        .collect::<Result<Vec<_>, Box<dyn std::error::Error>>>()?;
    let routes = config
        .routes
        .iter()
        .map(|route| {
            Ok(RuntimeRoutePorts {
                route_id: route.route_id.clone(),
                gate_publisher: route
                    .gate_topic
                    .as_deref()
                    .map(|topic| open_gate_publisher(&node, topic))
                    .transpose()?,
                parallel_publisher: route
                    .parallel_topic
                    .as_deref()
                    .map(|topic| open_parallel_publisher(&node, topic))
                    .transpose()?,
                health_subscriber: open_health_subscriber(&node, &route.health_topic)?,
            })
        })
        .collect::<Result<Vec<_>, Box<dyn std::error::Error>>>()?;

    let mode_topic = &config.mode_controller_input_topic;
    let coordinator_config = CoordinatorConfig {
        toggle_disabled_following: config.toggle_disabled_following,
        parking_members: config
            .members
            .iter()
            .filter(|m| m.park_on_operator_disable)
            .map(|m| m.member_id.clone())
            .collect(),
        member_ids: config
            .members
            .iter()
            .map(|member| member.member_id.clone())
            .collect(),
        routes: config
            .routes
            .iter()
            .map(|route| CoordinatorRouteConfig {
                route_id: route.route_id.clone(),
                controller: if route.controller_input_topic == *mode_topic {
                    ControllerRole::Mode
                } else {
                    ControllerRole::Episode
                },
                input_kind: match route.input_kind {
                    ControllerInputKind::Grip => CoordinatorRouteInput::Grip,
                    ControllerInputKind::Trigger => CoordinatorRouteInput::Trigger,
                },
                grip_threshold: route.grip_threshold.map(|value| value as f32),
                trigger_max_width_m: route.trigger_max_width_m.map(|value| value as f32),
            })
            .collect(),
        button_chord: Duration::from_secs_f64((config.button_chord_ms / 1000.0).max(0.001)),
        input_timeout: Duration::from_millis(config.input_timeout_ms.max(1)),
        mode_ack_timeout: Duration::from_millis(config.mode_ack_timeout_ms.max(1)),
        route_health_timeout: Duration::from_millis(config.route_health_timeout_ms.max(1)),
        disabled_settle: config
            .members
            .iter()
            .map(|member| Duration::from_millis(member.disabled_settle_ms))
            .max()
            .unwrap_or_default(),
    };
    let start = Instant::now();
    let mut state = CoordinatorState::new(coordinator_config, start);
    let mut permit_sequence = 0u64;
    let mut permit_state = false;
    let mut last_permit_publish = start - Duration::from_millis(50);
    let mut last_status_publish = start - Duration::from_millis(200);

    loop {
        if drain_shutdown(&control_subscriber)? {
            break;
        }
        let now = Instant::now();
        let mut effects = Vec::new();
        while let Some(sample) = mode_input.receive()? {
            effects.extend(state.observe_controller_input(
                ControllerRole::Mode,
                *sample.payload(),
                now,
            ));
        }
        while let Some(sample) = episode_input.receive()? {
            effects.extend(state.observe_controller_input(
                ControllerRole::Episode,
                *sample.payload(),
                now,
            ));
        }
        for member in &members {
            while let Some(sample) = member.mode_subscriber.receive()? {
                effects.extend(state.observe_member_mode(
                    &member.member_id,
                    *sample.payload(),
                    now,
                ));
            }
        }
        for route in &routes {
            while let Some(sample) = route.health_subscriber.receive()? {
                effects.extend(state.observe_route_health(&route.route_id, *sample.payload(), now));
            }
        }
        effects.extend(state.tick(now));
        for effect in resolve_effect_priority(effects) {
            match effect {
                CoordinatorEffect::SetGroupPermit(permit) => {
                    permit_state = permit;
                    permit_sequence = permit_sequence.saturating_add(1);
                    permit_publisher.send_copy(TeleopGate::group_permit(
                        now_us(),
                        permit_sequence,
                        permit,
                        state.recording_after_operator_disable,
                    ))?;
                    last_permit_publish = now;
                }
                CoordinatorEffect::PublishRouteGate { route_id, gate } => {
                    if let Some(route) = routes.iter().find(|route| route.route_id == route_id) {
                        if let Some(publisher) = route.gate_publisher.as_ref() {
                            publisher.send_copy(gate)?;
                        }
                    }
                }
                CoordinatorEffect::PublishParallelTarget { route_id, target } => {
                    if let Some(route) = routes.iter().find(|route| route.route_id == route_id) {
                        if let Some(publisher) = route.parallel_publisher.as_ref() {
                            publisher.send_copy(target)?;
                        }
                    }
                }
                CoordinatorEffect::SetMemberMode { member_id, mode } => {
                    if let Some(member) =
                        members.iter().find(|member| member.member_id == member_id)
                    {
                        member.mode_publisher.send_copy(mode)?;
                    }
                }
                CoordinatorEffect::Episode(command) => {
                    episode_publisher.send_copy(command)?;
                }
            }
        }
        if now.duration_since(last_permit_publish) >= Duration::from_millis(50) {
            permit_sequence = permit_sequence.saturating_add(1);
            permit_publisher.send_copy(TeleopGate::group_permit(
                now_us(),
                permit_sequence,
                permit_state,
                state.recording_after_operator_disable,
            ))?;
            last_permit_publish = now;
        }
        if now.duration_since(last_status_publish) >= Duration::from_millis(200) {
            if let Some(publisher) = &status_publisher {
                if let Ok(message) = TeleopStatusMessage::try_new(
                    &state.status_json(&config.group_id, now).to_string(),
                ) {
                    let _ = publisher.send_copy(message);
                }
            }
            last_status_publish = now;
        }
        match node.wait(Duration::from_millis(5)) {
            Ok(()) => {}
            Err(NodeWaitFailure::Interrupt | NodeWaitFailure::TerminationRequest) => break,
        }
    }
    Ok(())
}

fn open_input_subscriber(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<InputSubscriber, Box<dyn std::error::Error>> {
    let name: ServiceName = topic.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<XrControllerInput>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn open_health_subscriber(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<HealthSubscriber, Box<dyn std::error::Error>> {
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
    Ok(service.subscriber_builder().create()?)
}

fn open_gate_publisher(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<GatePublisher, Box<dyn std::error::Error>> {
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
    Ok(service.publisher_builder().create()?)
}

fn open_parallel_publisher(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<ParallelPublisher, Box<dyn std::error::Error>> {
    let name: ServiceName = topic.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<ParallelVector2>()
        .subscriber_max_buffer_size(STATE_BUFFER)
        .history_size(STATE_BUFFER)
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_mode_subscriber(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<ModeSubscriber, Box<dyn std::error::Error>> {
    let name: ServiceName = topic.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn open_mode_publisher(
    node: &Node<ipc::Service>,
    topic: &str,
) -> Result<ModePublisher, Box<dyn std::error::Error>> {
    let name: ServiceName = topic.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<DeviceChannelMode>()
        .max_publishers(STATE_MAX_PUBLISHERS)
        .max_subscribers(STATE_MAX_SUBSCRIBERS)
        .max_nodes(STATE_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_episode_publisher(
    node: &Node<ipc::Service>,
) -> Result<EpisodePublisher, Box<dyn std::error::Error>> {
    let name: ServiceName = EPISODE_COMMAND_SERVICE.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<EpisodeCommand>()
        .max_publishers(EPISODE_COMMAND_MAX_PUBLISHERS)
        .max_subscribers(EPISODE_COMMAND_MAX_SUBSCRIBERS)
        .max_nodes(EPISODE_COMMAND_MAX_NODES)
        .open_or_create()?;
    Ok(service.publisher_builder().create()?)
}

fn open_control_subscriber(
    node: &Node<ipc::Service>,
) -> Result<ControlSubscriber, Box<dyn std::error::Error>> {
    let name: ServiceName = CONTROL_EVENTS_SERVICE.try_into()?;
    let service = node
        .service_builder(&name)
        .publish_subscribe::<ControlEvent>()
        .max_publishers(CONTROL_EVENTS_MAX_PUBLISHERS)
        .max_subscribers(CONTROL_EVENTS_MAX_SUBSCRIBERS)
        .max_nodes(CONTROL_EVENTS_MAX_NODES)
        .open_or_create()?;
    Ok(service.subscriber_builder().create()?)
}

fn drain_shutdown(subscriber: &ControlSubscriber) -> Result<bool, Box<dyn std::error::Error>> {
    while let Some(sample) = subscriber.receive()? {
        if matches!(*sample.payload(), ControlEvent::Shutdown) {
            return Ok(true);
        }
    }
    Ok(false)
}

#[derive(Debug, Clone)]
pub struct RouteHealthTracker {
    leader_seen_at: Option<Instant>,
    follower_seen_at: Option<Instant>,
    freshness_timeout: Duration,
}

impl RouteHealthTracker {
    pub fn new(freshness_timeout: Duration) -> Self {
        Self {
            leader_seen_at: None,
            follower_seen_at: None,
            freshness_timeout,
        }
    }

    pub fn observe_leader(&mut self, now: Instant) {
        self.leader_seen_at = Some(now);
    }

    pub fn observe_follower(&mut self, now: Instant) {
        self.follower_seen_at = Some(now);
    }

    pub fn state(&self, now: Instant) -> TeleopRouteState {
        let (Some(leader), Some(follower)) = (self.leader_seen_at, self.follower_seen_at) else {
            return TeleopRouteState::Initializing;
        };
        if now.duration_since(leader) >= self.freshness_timeout
            || now.duration_since(follower) >= self.freshness_timeout
        {
            TeleopRouteState::Faulted
        } else {
            TeleopRouteState::Healthy
        }
    }
}

fn now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_input(
        sequence: u64,
        buttons_bitset: u32,
        grip: f32,
        trigger: f32,
    ) -> XrControllerInput {
        XrControllerInput {
            timestamp_us: sequence,
            sequence,
            connection_state: XrConnectionState::Connected,
            tracking_valid: 1,
            buttons_bitset,
            grip,
            trigger,
            ..XrControllerInput::default()
        }
    }

    fn fixture(start: Instant) -> CoordinatorState {
        CoordinatorState::new(
            CoordinatorConfig {
                member_ids: vec!["nero/arm".into(), "nero/gripper".into()],
                routes: vec![
                    CoordinatorRouteConfig {
                        route_id: "nero/arm".into(),
                        controller: ControllerRole::Mode,
                        input_kind: CoordinatorRouteInput::Grip,
                        grip_threshold: Some(0.7),
                        trigger_max_width_m: None,
                    },
                    CoordinatorRouteConfig {
                        route_id: "nero/gripper".into(),
                        controller: ControllerRole::Mode,
                        input_kind: CoordinatorRouteInput::Trigger,
                        grip_threshold: None,
                        trigger_max_width_m: Some(0.07),
                    },
                ],
                ..CoordinatorConfig::default()
            },
            start,
        )
    }

    #[test]
    fn status_snapshot_never_invents_reports_or_refreshes_device_feedback() {
        let start = Instant::now();
        let mut state = fixture(start);
        let initial = state.status_json("dual", start);
        assert_eq!(initial["phase"], "initializing");
        assert_eq!(initial["members"][0]["mode"], serde_json::Value::Null);
        assert_eq!(initial["following_permitted"], false);
        state.observe_member_mode("nero/arm", DeviceChannelMode::Disabled, start);
        assert_eq!(
            state.status_json("dual", start)["members"][0]["mode"],
            "disabled"
        );
        let later = start + Duration::from_secs(3);
        assert_eq!(
            state.status_json("dual", later)["members"][0]["mode"],
            serde_json::Value::Null
        );
        // Observation must not mutate the control state.
        assert_eq!(state.member_modes["nero/arm"], DeviceChannelMode::Disabled);
        let payload = TeleopStatusMessage::try_new(&initial.to_string()).unwrap();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(payload.as_str()).unwrap(),
            initial
        );
        assert!(TeleopStatusMessage::try_new(&"x".repeat(4097)).is_err());
    }

    #[test]
    fn ordinary_following_exit_stops_episode_before_member_mode_change() {
        for reason in [
            DisableReason::ExplicitRequest,
            DisableReason::OperatorAPlusB { healthy: false },
            DisableReason::OperatorAPlusB { healthy: true },
        ] {
            let now = Instant::now();
            let mut state = fixture(now);
            state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
            let effects = resolve_effect_priority(state.force_disabled_with_reason(now, reason));
            let stop = effects
                .iter()
                .position(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop)))
                .unwrap();
            let mode = effects
                .iter()
                .position(|e| matches!(e, CoordinatorEffect::SetMemberMode { .. }))
                .unwrap();
            assert!(stop < mode);
        }
    }

    #[test]
    fn operator_park_keeps_recording_until_x_but_fault_still_stops() {
        let now = Instant::now();
        let mut state = fixture(now);
        state.config.toggle_disabled_following = true;
        state.config.routes.clear();
        state.config.parking_members.push("nero/arm".into());
        state.config.button_chord = Duration::from_millis(1);
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        let effects = resolve_effect_priority(state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            now,
        ));
        assert!(!state.permit());
        assert!(state.recording_after_operator_disable);
        assert!(!effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop))));
        assert!(effects.iter().any(|e| matches!(
            e,
            CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Park,
                ..
            }
        )));
        // Home completion does not end the recording or re-enable motion.
        for member in ["nero/arm", "nero/gripper"] {
            state.observe_member_mode(member, DeviceChannelMode::Disabled, now);
        }
        state.observe_controller_input(
            ControllerRole::Episode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            now,
        );
        let effects = state.tick(now + Duration::from_millis(2));
        assert!(state.recording_after_operator_disable);
        assert!(!state.permit());
        assert!(effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Trigger))));
        // A later fault must stop the recording even after Park has finished.
        let effects = resolve_effect_priority(
            state.force_disabled_with_reason(now, DisableReason::InputOrRouteHealthTimeout),
        );
        assert!(!state.recording_after_operator_disable);
        assert!(effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop))));
    }

    #[test]
    fn unhealthy_operator_chord_cannot_keep_recording() {
        let now = Instant::now();
        let mut state = fixture(now);
        state.config.toggle_disabled_following = true;
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        let effects = state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            now,
        );
        assert!(!state.recording_after_operator_disable);
        assert!(effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop))));
    }

    #[test]
    fn left_recording_chord_does_not_suppress_left_arm_gate() {
        let now = Instant::now();
        let mut state = fixture(now);
        state.config.routes[0].controller = ControllerRole::Episode;
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        state.permit = true;
        state.observe_controller_input(ControllerRole::Episode, valid_input(1, 0, 0.0, 0.0), now);
        let effects = state.observe_controller_input(
            ControllerRole::Episode,
            valid_input(2, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 1.0, 0.0),
            now,
        );
        assert!(effects.iter().any(
            |e| matches!(e, CoordinatorEffect::PublishRouteGate { gate, .. } if gate.engaged != 0)
        ));
        assert!(!effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(_))));
    }

    #[test]
    fn fault_stop_survives_disable_priority_without_keep_or_park() {
        let now = Instant::now();
        let mut state = fixture(now);
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        state.permit = true;
        let effects = resolve_effect_priority(state.force_disabled_with_reason(
            now,
            DisableReason::RouteFault {
                route_id: "nero/arm".into(),
                sequence: 1,
            },
        ));
        assert!(effects
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop))));
        assert!(!effects.iter().any(|e| matches!(
            e,
            CoordinatorEffect::Episode(EpisodeCommand::Trigger)
                | CoordinatorEffect::SetMemberMode {
                    mode: DeviceChannelMode::Park,
                    ..
                }
        )));
        assert!(!state.permit());
    }

    #[test]
    fn a_plus_b_disables_once() {
        let start = Instant::now();
        let mut state = fixture(start);
        let first = state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            start,
        );
        assert!(first
            .iter()
            .any(|effect| { matches!(effect, CoordinatorEffect::SetGroupPermit(false)) }));
        assert_eq!(
            first
                .iter()
                .filter_map(|effect| match effect {
                    CoordinatorEffect::SetMemberMode { member_id, mode }
                        if *mode == DeviceChannelMode::Disabled =>
                        Some(member_id.as_str()),
                    _ => None,
                })
                .collect::<Vec<_>>(),
            vec!["nero/arm", "nero/gripper"]
        );
        let repeated = state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(2, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            start + Duration::from_millis(10),
        );
        assert!(!repeated
            .iter()
            .any(CoordinatorEffect::is_member_mode_command));
    }

    #[test]
    fn healthy_operator_chord_parks_only_opted_in_arm_and_fault_cancels() {
        let now = Instant::now();
        let mut state = fixture(now);
        state.config.routes.clear();
        state.config.parking_members.push("nero/arm".into());
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        let effects = state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            now,
        );
        let is_park = |e: &CoordinatorEffect| {
            matches!(e, CoordinatorEffect::SetMemberMode {
            member_id, mode: DeviceChannelMode::Park
        } if member_id == "nero/arm")
        };
        assert!(resolve_effect_priority(effects.clone()).iter().any(is_park));
        assert!(!effects.iter().any(CoordinatorEffect::is_episode_command));
        assert!(!state.permit());
        assert!(state.recording_after_operator_disable);
        let mut round = effects;
        round.extend(state.force_disabled(now));
        let round = resolve_effect_priority(round);
        assert!(!round.iter().any(is_park));
        assert!(round
            .iter()
            .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Stop))));
        assert!(!state.recording_after_operator_disable);
    }

    #[test]
    fn recording_button_still_triggers_after_a_plus_b_while_parked_or_disabled() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.config.toggle_disabled_following = true;
        state.config.routes.clear();
        state.config.disabled_settle = Duration::ZERO;
        state.config.button_chord = Duration::from_millis(10);
        state.config.parking_members.push("nero/arm".into());
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY | XR_BUTTON_SECONDARY, 0.0, 0.0),
            start,
        );
        let episode_button = |s: &mut CoordinatorState, ms, bits| {
            let now = start + Duration::from_millis(ms);
            s.observe_controller_input(
                ControllerRole::Episode,
                valid_input(ms, bits, 0.0, 0.0),
                now,
            );
            resolve_effect_priority(s.tick(now + s.config.button_chord))
        };
        let x_pressed = |effects: &[CoordinatorEffect]| {
            effects
                .iter()
                .any(|e| matches!(e, CoordinatorEffect::Episode(EpisodeCommand::Trigger)))
        };
        assert!(state.parking);
        assert!(x_pressed(&episode_button(&mut state, 2, XR_BUTTON_PRIMARY)));
        episode_button(&mut state, 13, 0);
        let disabled_at = start + Duration::from_millis(14);
        for id in ["nero/arm", "nero/gripper"] {
            state.observe_member_mode(id, DeviceChannelMode::Disabled, disabled_at);
        }
        assert!(state.recording_after_operator_disable);
        assert!(x_pressed(&episode_button(
            &mut state,
            15,
            XR_BUTTON_PRIMARY
        )));

        let reenter_at = start + Duration::from_millis(26);
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(2, 0, 0.0, 0.0),
            reenter_at,
        );
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(3, XR_BUTTON_PRIMARY, 0.0, 0.0),
            reenter_at,
        );
        let effects = state.tick(reenter_at + state.config.button_chord);
        assert!(!effects.iter().any(CoordinatorEffect::is_episode_command));
        assert_eq!(
            state.mode,
            GroupMode::WaitingForModeAcks(DeviceChannelMode::CommandFollowing)
        );
        assert!(state.recording_after_operator_disable);
        let following_at = start + Duration::from_millis(37);
        for id in ["nero/arm", "nero/gripper"] {
            state.observe_member_mode(id, DeviceChannelMode::CommandFollowing, following_at);
        }
        state.tick(following_at);
        assert!(state.permit());
        assert!(!state.recording_after_operator_disable);
    }

    #[test]
    fn position_only_group_toggles_once_per_press_and_requires_both_acks() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.config.toggle_disabled_following = true;
        state.config.routes.clear();
        state.config.disabled_settle = Duration::ZERO;
        state.config.button_chord = Duration::from_millis(10);
        state.observe_controller_input(ControllerRole::Mode, valid_input(1, 0, 0.0, 0.0), start);
        for id in ["nero/arm", "nero/gripper"] {
            state.observe_member_mode(id, DeviceChannelMode::Disabled, start);
        }
        let button = |s: &mut CoordinatorState, ms, bits| {
            let now = start + Duration::from_millis(ms);
            s.observe_controller_input(ControllerRole::Mode, valid_input(ms, bits, 0.0, 0.0), now);
            s.tick(now)
        };
        button(&mut state, 2, XR_BUTTON_SECONDARY);
        assert!(!button(&mut state, 13, XR_BUTTON_SECONDARY)
            .iter()
            .any(CoordinatorEffect::is_member_mode_command));
        button(&mut state, 14, 0);
        button(&mut state, 15, XR_BUTTON_PRIMARY);
        let effects = button(&mut state, 26, XR_BUTTON_PRIMARY);
        assert_eq!(
            effects
                .iter()
                .filter(|effect| matches!(
                    effect,
                    CoordinatorEffect::SetMemberMode {
                        mode: DeviceChannelMode::CommandFollowing,
                        ..
                    }
                ))
                .count(),
            2
        );
        let now = start + Duration::from_millis(27);
        state.observe_member_mode("nero/arm", DeviceChannelMode::CommandFollowing, now);
        state.tick(now);
        assert!(!state.permit());
        let switching = state.status_json("test", now);
        assert_eq!(switching["phase"], "switching");
        assert_eq!(switching["target_mode"], "command-following");
        assert_eq!(switching["following_permitted"], false);
        assert_eq!(switching["members"][0]["mode"], "command-following");
        assert_eq!(switching["members"][1]["mode"], "disabled");
        state.observe_member_mode("nero/gripper", DeviceChannelMode::CommandFollowing, now);
        state.tick(now);
        assert!(state.permit());
        let following = state.status_json("test", now);
        assert_eq!(following["phase"], "stable");
        assert_eq!(following["following_permitted"], true);
        assert_eq!(following["toggle_disabled_following"], true);
        assert!(!button(&mut state, 40, XR_BUTTON_PRIMARY)
            .iter()
            .any(CoordinatorEffect::is_member_mode_command));
        button(&mut state, 41, 0);
        button(&mut state, 42, XR_BUTTON_PRIMARY);
        let off = button(&mut state, 53, XR_BUTTON_PRIMARY);
        assert_eq!(
            off.iter()
                .filter(|effect| matches!(
                    effect,
                    CoordinatorEffect::SetMemberMode {
                        mode: DeviceChannelMode::Disabled,
                        ..
                    }
                ))
                .count(),
            2
        );
        assert!(!state.permit());
    }

    #[test]
    fn invalid_input_keeps_grip_engaged_but_disarms_filter() {
        let mut adapter = ArmInputAdapter::new(0.7);
        let engaged = adapter.observe(valid_input(1, 0, 1.0, 0.0), true);
        assert_eq!(engaged.engaged, 1);
        let invalid = XrControllerInput {
            sequence: 2,
            timestamp_us: 2,
            tracking_valid: 0,
            ..XrControllerInput::default()
        };
        let gate = adapter.observe(invalid, false);
        assert_eq!(gate.engaged, 1);
        assert_eq!(gate.tracking_valid, 0);
        assert_eq!(gate.filter_valid, 0);
    }

    #[test]
    fn duplicate_input_does_not_refresh_tracker() {
        let start = Instant::now();
        let mut tracker = ControllerInputTracker::default();
        assert_eq!(
            tracker.observe(valid_input(10, 0, 1.0, 0.0), start),
            InputOrder::Accepted
        );
        assert_eq!(
            tracker.observe(
                valid_input(10, 0, 0.0, 0.0),
                start + Duration::from_millis(50)
            ),
            InputOrder::Duplicate
        );
        assert_eq!(tracker.last_fresh_seen_at(), Some(start));
    }

    #[test]
    fn trigger_formula_and_health_are_independent_of_permit() {
        assert_eq!(trigger_to_gripper_width(0.0, 0.07), 0.07);
        assert_eq!(trigger_to_gripper_width(0.5, 0.07), 0.035);
        assert_eq!(trigger_to_gripper_width(1.0, 0.07), 0.0);
        let start = Instant::now();
        let mut health = RouteHealthTracker::new(Duration::from_millis(500));
        assert_eq!(health.state(start), TeleopRouteState::Initializing);
        health.observe_leader(start);
        health.observe_follower(start);
        assert_eq!(health.state(start), TeleopRouteState::Healthy);
        assert_eq!(
            health.state(start + Duration::from_millis(500)),
            TeleopRouteState::Faulted
        );
    }

    #[test]
    fn arm_disarm_gate_keeps_sequence_monotonic_and_grip_latched() {
        let mut adapter = ArmInputAdapter::new(0.7);
        let first = adapter.observe(valid_input(7, 0, 1.0, 0.0), true);
        let disarmed = adapter.disarm(100);
        assert!(disarmed.sequence > first.sequence);
        assert_eq!(disarmed.engaged, 1);
        assert_eq!(disarmed.tracking_valid, 1);
        assert_eq!(disarmed.filter_valid, 0);
        let next = adapter.observe(valid_input(8, 0, 0.0, 0.0), true);
        assert!(next.sequence > disarmed.sequence);
        assert_eq!(next.engaged, 0);
    }

    #[test]
    fn force_disabled_gate_cannot_be_discarded_as_stale() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.permit = true;
        let active = state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(10, 0, 1.0, 0.0),
            start,
        );
        let active_sequence = active
            .iter()
            .find_map(|effect| match effect {
                CoordinatorEffect::PublishRouteGate { gate, .. } => Some(gate.sequence),
                _ => None,
            })
            .expect("active Grip route should publish a gate");
        let disabled = state.force_disabled(start + Duration::from_millis(1));
        let disabled_gate = disabled
            .iter()
            .find_map(|effect| match effect {
                CoordinatorEffect::PublishRouteGate { gate, .. } => Some(gate),
                _ => None,
            })
            .expect("force_disabled should publish a gate");
        assert!(disabled_gate.sequence > active_sequence);
        assert_eq!(disabled_gate.filter_valid, 0);
        assert_eq!(disabled_gate.engaged, 1);
    }

    #[test]
    fn disabled_settle_starts_after_all_member_acks() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.force_disabled(start);
        assert_eq!(state.disabled_started_at(), None);
        state.observe_member_mode(
            "nero/arm",
            DeviceChannelMode::Disabled,
            start + Duration::from_secs(2),
        );
        state.observe_member_mode(
            "nero/gripper",
            DeviceChannelMode::Disabled,
            start + Duration::from_secs(2),
        );
        assert_eq!(
            state.disabled_started_at(),
            Some(start + Duration::from_secs(2))
        );
        assert!(!state.can_accept_mode_toggle(start + Duration::from_millis(4999)));
        assert!(state.can_accept_mode_toggle(start + Duration::from_millis(5000)));
    }

    #[test]
    fn releasing_a_before_chord_window_does_not_toggle_mode() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::Stable(DeviceChannelMode::Disabled);
        state.member_modes.values_mut().for_each(|mode| {
            *mode = DeviceChannelMode::Disabled;
        });
        state.disabled_started_at = Some(start - Duration::from_secs(3));
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            start,
        );
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(2, 0, 0.0, 0.0),
            start + Duration::from_millis(10),
        );
        let effects = state.tick(start + Duration::from_millis(200));
        assert!(!effects.iter().any(CoordinatorEffect::is_mode_toggle));
    }

    #[test]
    fn mode_ack_timeout_forces_disabled() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::WaitingForModeAcks(DeviceChannelMode::CommandFollowing);
        state.mode_change_deadline = Some(start + Duration::from_millis(10));
        let effects = state.tick(start + Duration::from_millis(11));
        assert!(effects.iter().any(|effect| matches!(
            effect,
            CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Disabled,
                ..
            }
        )));
    }

    #[test]
    fn initial_readiness_deadline_is_fail_safe_but_not_immediate_home() {
        let start = Instant::now();
        let mut state = CoordinatorState::new(
            CoordinatorConfig {
                mode_ack_timeout: Duration::from_millis(100),
                ..fixture(start).config
            },
            start,
        );
        let before = state.tick(start + Duration::from_millis(99));
        assert!(!before.iter().any(CoordinatorEffect::is_member_mode_command));
        let after = state.tick(start + Duration::from_millis(100));
        assert!(after.iter().any(|effect| matches!(
            effect,
            CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Disabled,
                ..
            }
        )));
    }

    #[test]
    fn stale_route_health_forces_group_disabled() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        state.member_modes.values_mut().for_each(|mode| {
            *mode = DeviceChannelMode::CommandFollowing;
        });
        state.observe_controller_input(ControllerRole::Mode, valid_input(1, 0, 0.0, 0.0), start);
        for route in ["nero/arm", "nero/gripper"] {
            state.observe_route_health(
                route,
                TeleopRouteHealth {
                    sequence: 1,
                    state: TeleopRouteState::Healthy,
                    ..TeleopRouteHealth::default()
                },
                start,
            );
        }
        let effects = state.tick(start + Duration::from_millis(600));
        assert!(effects.iter().any(|effect| matches!(
            effect,
            CoordinatorEffect::SetMemberMode {
                mode: DeviceChannelMode::Disabled,
                ..
            }
        )));
    }

    #[test]
    fn episode_event_wins_over_same_round_mode_toggle() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::Stable(DeviceChannelMode::FreeDrive);
        state.member_modes.values_mut().for_each(|mode| {
            *mode = DeviceChannelMode::FreeDrive;
        });
        for route in ["nero/arm", "nero/gripper"] {
            state.observe_route_health(
                route,
                TeleopRouteHealth {
                    sequence: 1,
                    state: TeleopRouteState::Healthy,
                    ..TeleopRouteHealth::default()
                },
                start,
            );
        }
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            start,
        );
        state.observe_controller_input(
            ControllerRole::Episode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            start,
        );
        let fresh = start + Duration::from_millis(120);
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(2, XR_BUTTON_PRIMARY, 0.0, 0.0),
            fresh,
        );
        state.observe_controller_input(
            ControllerRole::Episode,
            valid_input(2, XR_BUTTON_PRIMARY, 0.0, 0.0),
            fresh,
        );
        let effects = state.tick(start + Duration::from_millis(200));
        assert!(effects
            .iter()
            .any(|effect| matches!(effect, CoordinatorEffect::Episode(EpisodeCommand::Trigger))));
        assert!(!effects.iter().any(CoordinatorEffect::is_mode_toggle));
    }

    #[test]
    fn held_episode_button_emits_once_until_release() {
        let start = Instant::now();
        let mut state = fixture(start);
        let mut commands = Vec::new();
        for (i, buttons) in [1, 1, 1, 1, 0, 1, 1, 0, 2, 2].into_iter().enumerate() {
            let now = start + Duration::from_millis(i as u64 * 160);
            let bits = match buttons {
                1 => XR_BUTTON_PRIMARY,
                2 => XR_BUTTON_SECONDARY,
                _ => 0,
            };
            state.observe_controller_input(
                ControllerRole::Episode,
                valid_input(i as u64 + 1, bits, 0.0, 0.0),
                now,
            );
            for effect in state.tick(now) {
                if let CoordinatorEffect::Episode(command) = effect {
                    commands.push(command);
                }
            }
        }
        assert_eq!(
            commands,
            [
                EpisodeCommand::Trigger,
                EpisodeCommand::Trigger,
                EpisodeCommand::Abort
            ]
        );
    }

    #[test]
    fn readiness_requires_mode_input_and_route_health() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::Stable(DeviceChannelMode::CommandFollowing);
        state.member_modes.values_mut().for_each(|mode| {
            *mode = DeviceChannelMode::CommandFollowing;
        });
        for route in ["nero/arm", "nero/gripper"] {
            state.observe_route_health(
                route,
                TeleopRouteHealth {
                    sequence: 1,
                    state: TeleopRouteState::Healthy,
                    ..TeleopRouteHealth::default()
                },
                start,
            );
        }
        assert!(!state.ready_inputs_and_routes(start));
        state.observe_controller_input(ControllerRole::Mode, valid_input(1, 0, 0.0, 0.0), start);
        assert!(state.ready_inputs_and_routes(start));
    }

    #[test]
    fn force_disabled_clears_pending_button_edges() {
        let start = Instant::now();
        let mut state = fixture(start);
        state.mode = GroupMode::Stable(DeviceChannelMode::FreeDrive);
        state.member_modes.values_mut().for_each(|mode| {
            *mode = DeviceChannelMode::FreeDrive;
        });
        state.observe_controller_input(
            ControllerRole::Mode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            start,
        );
        state.observe_controller_input(
            ControllerRole::Episode,
            valid_input(1, XR_BUTTON_PRIMARY, 0.0, 0.0),
            start,
        );
        assert!(state.pending_a_since.is_some());
        assert!(state.pending_episode.is_some());
        state.force_disabled(start + Duration::from_millis(1));
        assert!(state.pending_a_since.is_none());
        assert!(state.pending_episode.is_none());
    }

    #[test]
    fn disable_priority_drops_valid_route_samples_and_episode_commands() {
        let valid_gate = TeleopGate {
            filter_valid: 1,
            ..TeleopGate::default()
        };
        let invalid_gate = TeleopGate {
            filter_valid: 0,
            ..TeleopGate::default()
        };
        let effects = resolve_effect_priority(vec![
            CoordinatorEffect::PublishRouteGate {
                route_id: "arm".into(),
                gate: valid_gate,
            },
            CoordinatorEffect::Episode(EpisodeCommand::Abort),
            CoordinatorEffect::SetMemberMode {
                member_id: "arm".into(),
                mode: DeviceChannelMode::Disabled,
            },
            CoordinatorEffect::PublishRouteGate {
                route_id: "arm".into(),
                gate: invalid_gate,
            },
        ]);
        assert!(!effects.iter().any(CoordinatorEffect::is_episode_command));
        assert!(effects.iter().all(|effect| match effect {
            CoordinatorEffect::PublishRouteGate { gate, .. } => gate.filter_valid == 0,
            _ => true,
        }));
    }
}
