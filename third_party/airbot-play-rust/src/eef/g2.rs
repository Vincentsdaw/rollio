use super::{EefState, SingleEefCommand, SingleEefFeedback};
use crate::protocol::motor::MotorProtocol;
use crate::protocol::motor::dm::{DmControlMode, DmProtocol};
use crate::types::ParamValue;
use crate::types::{DecodedFrame, MotorCommand, MotorState, ProtocolNodeKind, RawCanFrame};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, RwLock};
use std::time::{SystemTime, UNIX_EPOCH};
use thiserror::Error;
use tokio::sync::broadcast;

const MAPPING_L1: f64 = 0.022;
const MAPPING_L2: f64 = 0.036;
const MAPPING_L3: f64 = 0.01722;
const MAPPING_THETA0: f64 = 2.3190538837099055;
pub const DEFAULT_MIT_KP: f64 = 30.0;
pub const DEFAULT_MIT_KD: f64 = 1.5;
pub const DEFAULT_PVT_VELOCITY: f64 = 10.0;
pub const DEFAULT_PVT_CURRENT_THRESHOLD: f64 = 3.0;
const PVT_VELOCITY_MIN: f64 = 0.0;
const PVT_VELOCITY_MAX: f64 = 100.0;
const PVT_CURRENT_THRESHOLD_MIN: f64 = 0.0;
const PVT_CURRENT_THRESHOLD_MAX: f64 = 10.261_194;
const DEFAULT_MIT_EFFORT: f64 = 0.0;

#[derive(Debug, Clone, Copy, Default, Eq, PartialEq)]
pub enum G2CommandMode {
    Pvt,
    #[default]
    Mit,
}

impl G2CommandMode {
    fn dm_control_mode(self) -> DmControlMode {
        match self {
            Self::Pvt => DmControlMode::Pvt,
            Self::Mit => DmControlMode::Mit,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Pvt => "PVT",
            Self::Mit => "MIT",
        }
    }
}

#[derive(Debug, Error)]
pub enum G2Error {
    #[error("invalid G2 state command while disabled")]
    Disabled,
    #[error("G2 command mode can only be configured while disabled")]
    CommandModeWhileActive,
    #[error("G2 {requested} command rejected while configured for {configured}")]
    CommandModeMismatch {
        requested: &'static str,
        configured: &'static str,
    },
    #[error("G2 motor mode transition has not been queued")]
    ModeTransitionPending,
    #[error("protocol error: {0}")]
    Protocol(String),
}

#[derive(Debug)]
pub struct G2 {
    motor_id: u16,
    protocol: Mutex<DmProtocol>,
    state: RwLock<EefState>,
    control_ready: AtomicBool,
    transition_pending: AtomicBool,
    command_mode: RwLock<G2CommandMode>,
    pvt_params: RwLock<(f64, f64)>,
    target_command: Mutex<Option<SingleEefCommand>>,
    latest_feedback: RwLock<Option<SingleEefFeedback>>,
    feedback_tx: broadcast::Sender<SingleEefFeedback>,
}

impl G2 {
    pub fn new(motor_id: u16) -> Self {
        let (feedback_tx, _) = broadcast::channel(128);
        Self {
            motor_id,
            protocol: Mutex::new(DmProtocol::new(motor_id)),
            state: RwLock::new(EefState::Disabled),
            control_ready: AtomicBool::new(false),
            transition_pending: AtomicBool::new(false),
            command_mode: RwLock::new(G2CommandMode::Mit),
            pvt_params: RwLock::new((DEFAULT_PVT_VELOCITY, DEFAULT_PVT_CURRENT_THRESHOLD)),
            target_command: Mutex::new(None),
            latest_feedback: RwLock::new(None),
            feedback_tx,
        }
    }

    pub fn motor_id(&self) -> u16 {
        self.motor_id
    }

    pub fn state(&self) -> EefState {
        *self.state.read().expect("G2 state lock poisoned")
    }

    pub fn command_mode(&self) -> G2CommandMode {
        *self
            .command_mode
            .read()
            .expect("G2 command mode lock poisoned")
    }

    pub fn set_command_mode(&self, mode: G2CommandMode) -> Result<(), G2Error> {
        if self.state() != EefState::Disabled {
            return Err(G2Error::CommandModeWhileActive);
        }
        *self
            .command_mode
            .write()
            .expect("G2 command mode lock poisoned") = mode;
        Ok(())
    }

    pub fn pvt_params(&self) -> (f64, f64) {
        *self.pvt_params.read().expect("G2 PVT params lock poisoned")
    }

    pub fn set_pvt_params(&self, velocity: f64, current_threshold: f64) {
        *self.pvt_params.write().expect("G2 PVT params lock poisoned") = (
            velocity.clamp(PVT_VELOCITY_MIN, PVT_VELOCITY_MAX),
            current_threshold.clamp(PVT_CURRENT_THRESHOLD_MIN, PVT_CURRENT_THRESHOLD_MAX),
        );
    }

    pub fn set_state(&self, state: EefState) -> Result<Vec<RawCanFrame>, G2Error> {
        let previous = self.state();
        let transition_pending = self.transition_pending.load(Ordering::Acquire);
        if previous == state && !transition_pending {
            return Ok(Vec::new());
        }
        let was_transition_pending = self.transition_pending.swap(true, Ordering::AcqRel);
        let was_control_ready = self.control_ready.swap(false, Ordering::AcqRel);
        let frames = (|| {
            let protocol = self.protocol.lock().expect("G2 protocol lock poisoned");
            match state {
                EefState::Disabled => protocol
                    .generate_disable()
                    .map_err(|err| G2Error::Protocol(err.to_string())),
                EefState::Enabled | EefState::FreeDrive => {
                    let mut frames = protocol
                        .generate_reset_err()
                        .map_err(|err| G2Error::Protocol(err.to_string()))?;
                    frames.extend(
                        protocol
                            .generate_enable()
                            .map_err(|err| G2Error::Protocol(err.to_string()))?,
                    );
                    frames.extend(
                        protocol
                            .generate_param_set(
                                "control_mode",
                                &ParamValue::U32(
                                    if state == EefState::Enabled {
                                        self.command_mode().dm_control_mode()
                                    } else {
                                        DmControlMode::Mit
                                    }
                                    .value(),
                                ),
                            )
                            .map_err(|err| G2Error::Protocol(err.to_string()))?,
                    );
                    Ok(frames)
                }
            }
        })();
        let frames = match frames {
            Ok(frames) => frames,
            Err(err) => {
                self.transition_pending
                    .store(was_transition_pending, Ordering::Release);
                self.control_ready
                    .store(was_control_ready, Ordering::Release);
                return Err(err);
            }
        };
        *self.state.write().expect("G2 state lock poisoned") = state;
        match state {
            EefState::Disabled | EefState::FreeDrive => self.clear_target(),
            EefState::Enabled => self.seed_target_from_latest_feedback_if_missing(),
        }
        Ok(frames)
    }

    pub fn complete_state_transition(&self) {
        self.transition_pending.store(false, Ordering::Release);
        self.control_ready.store(
            matches!(self.state(), EefState::Enabled | EefState::FreeDrive),
            Ordering::Release,
        );
    }

    pub fn latest_feedback(&self) -> Option<SingleEefFeedback> {
        self.latest_feedback
            .read()
            .expect("G2 feedback lock poisoned")
            .clone()
    }

    pub fn subscribe_feedback(&self) -> broadcast::Receiver<SingleEefFeedback> {
        self.feedback_tx.subscribe()
    }

    pub fn handle_raw_frame(&self, frame: &RawCanFrame) {
        let decoded = self
            .protocol
            .lock()
            .expect("G2 protocol lock poisoned")
            .inspect(frame);
        if let Some(DecodedFrame::MotionFeedback { node, state }) = decoded
            && node.kind == ProtocolNodeKind::DmMotor
            && node.id == self.motor_id
        {
            let feedback = self.feedback_from_motor_state(&state);
            *self
                .latest_feedback
                .write()
                .expect("G2 feedback lock poisoned") = Some(feedback.clone());
            if self.state() == EefState::Enabled {
                self.seed_target_from_feedback_if_missing(&feedback);
            }
            let _ = self.feedback_tx.send(feedback);
        }
    }

    pub fn feedback_from_motor_state(&self, state: &MotorState) -> SingleEefFeedback {
        let (position, velocity, effort) = Self::motor_to_eef(state.pos, state.vel, state.eff);
        SingleEefFeedback {
            position,
            velocity,
            effort,
            valid: state.is_valid,
            timestamp_micros: SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_micros(),
        }
    }

    pub fn build_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, G2Error> {
        if matches!(self.state(), EefState::Disabled) {
            return Err(G2Error::Disabled);
        }

        let (motor_pos, motor_vel, motor_eff) =
            Self::eef_to_motor(command.position, command.velocity, command.effort);
        let motor_command = MotorCommand {
            pos: motor_pos,
            vel: motor_vel,
            eff: motor_eff,
            mit_kp: command.mit_kp,
            mit_kd: command.mit_kd,
            current_threshold: command.current_threshold,
        };

        self.protocol
            .lock()
            .expect("G2 protocol lock poisoned")
            .generate_mit(&motor_command)
            .map_err(|err| G2Error::Protocol(err.to_string()))
    }

    pub fn submit_target(&self, command: &SingleEefCommand) -> Result<(), G2Error> {
        if self.state() != EefState::Enabled {
            return Err(G2Error::Disabled);
        }
        *self
            .target_command
            .lock()
            .expect("G2 target command lock poisoned") = Some(command.clone());
        Ok(())
    }

    pub fn submit_target_for_mode(
        &self,
        command: &SingleEefCommand,
        mode: G2CommandMode,
    ) -> Result<(), G2Error> {
        self.ensure_command_mode(mode)?;
        self.submit_target(command)
    }

    pub fn latest_target(&self) -> Option<SingleEefCommand> {
        self.target_command
            .lock()
            .expect("G2 target command lock poisoned")
            .clone()
    }

    pub fn control_frames(&self) -> Result<Option<Vec<RawCanFrame>>, G2Error> {
        if !self.control_ready.load(Ordering::Acquire) {
            return Ok(None);
        }
        match self.state() {
            EefState::Disabled => Ok(None),
            EefState::FreeDrive => Ok(Some(self.build_mit_command(&SingleEefCommand::default())?)),
            EefState::Enabled => {
                self.seed_target_from_latest_feedback_if_missing();
                let Some(target) = self.latest_target() else {
                    return Ok(None);
                };
                let frames = match self.command_mode() {
                    G2CommandMode::Pvt => self.build_pvt_command(&target)?,
                    G2CommandMode::Mit => self.build_mit_command(&target)?,
                };
                Ok(Some(frames))
            }
        }
    }

    pub fn build_pvt_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, G2Error> {
        if self.state() != EefState::Enabled {
            return Err(G2Error::Disabled);
        }
        self.ensure_command_mode(G2CommandMode::Pvt)?;
        if !self.control_ready.load(Ordering::Acquire) {
            return Err(G2Error::ModeTransitionPending);
        }

        let (motor_pos, _, _) = Self::eef_to_motor(command.position, 0.0, 0.0);
        let (velocity, current_threshold) = self.pvt_params();
        let motor_command = MotorCommand {
            pos: motor_pos,
            vel: velocity,
            eff: 0.0,
            mit_kp: 0.0,
            mit_kd: 0.0,
            current_threshold,
        };

        self.protocol
            .lock()
            .expect("G2 protocol lock poisoned")
            .generate_pvt(&motor_command)
            .map_err(|err| G2Error::Protocol(err.to_string()))
    }

    pub fn build_configured_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, G2Error> {
        self.ensure_command_mode(G2CommandMode::Mit)?;
        if !self.control_ready.load(Ordering::Acquire) {
            return Err(G2Error::ModeTransitionPending);
        }
        self.build_mit_command(command)
    }

    pub fn shutdown_frames(&self) -> Result<Vec<RawCanFrame>, G2Error> {
        self.transition_pending.store(true, Ordering::Release);
        self.control_ready.store(false, Ordering::Release);
        *self.state.write().expect("G2 state lock poisoned") = EefState::Disabled;
        self.clear_target();
        self.protocol
            .lock()
            .expect("G2 protocol lock poisoned")
            .generate_disable()
            .map_err(|err| G2Error::Protocol(err.to_string()))
    }

    pub fn motor_to_eef(motor_pos: f64, motor_vel: f64, motor_eff: f64) -> (f64, f64, f64) {
        let theta = MAPPING_THETA0 + motor_pos;
        let sin_theta = theta.sin();
        let cos_theta = theta.cos();
        let root =
            (MAPPING_L2 * MAPPING_L2 - MAPPING_L1 * MAPPING_L1 * sin_theta * sin_theta).sqrt();

        let eef_pos = 2.0 * (MAPPING_L1 * cos_theta + root - MAPPING_L3);
        let eef_vel = -motor_vel * MAPPING_L1 * sin_theta * (1.0 + MAPPING_L1 * cos_theta / root);
        let eef_eff = motor_eff * root / (2.0 * MAPPING_L1 * MAPPING_L2);
        (eef_pos, eef_vel, eef_eff)
    }

    pub fn eef_to_motor(eef_pos: f64, eef_vel: f64, eef_eff: f64) -> (f64, f64, f64) {
        let slider = eef_pos / 2.0 + MAPPING_L3;
        let cos_term = (slider * slider + MAPPING_L1 * MAPPING_L1 - MAPPING_L2 * MAPPING_L2)
            / (2.0 * slider * MAPPING_L1);
        let motor_pos = cos_term.acos() - MAPPING_THETA0;

        let theta = MAPPING_THETA0 + motor_pos;
        let sin_theta = theta.sin();
        let cos_theta = theta.cos();
        let root =
            (MAPPING_L2 * MAPPING_L2 - MAPPING_L1 * MAPPING_L1 * sin_theta * sin_theta).sqrt();

        let motor_vel =
            -(eef_vel * root) / (MAPPING_L1 * sin_theta * (root + MAPPING_L1 * cos_theta));
        let motor_eff = 2.0 * MAPPING_L1 * MAPPING_L2 * eef_eff / root;
        (motor_pos, motor_vel, motor_eff)
    }

    fn clear_target(&self) {
        self.target_command
            .lock()
            .expect("G2 target command lock poisoned")
            .take();
    }

    fn seed_target_from_latest_feedback_if_missing(&self) {
        let Some(feedback) = self.latest_feedback() else {
            return;
        };
        self.seed_target_from_feedback_if_missing(&feedback);
    }

    fn seed_target_from_feedback_if_missing(&self, feedback: &SingleEefFeedback) {
        let mut target = self
            .target_command
            .lock()
            .expect("G2 target command lock poisoned");
        if target.is_some() {
            return;
        }
        *target = Some(Self::hold_command_for_position(feedback.position));
    }

    fn hold_command_for_position(position: f64) -> SingleEefCommand {
        SingleEefCommand {
            position,
            velocity: 0.0,
            effort: DEFAULT_MIT_EFFORT,
            mit_kp: DEFAULT_MIT_KP,
            mit_kd: DEFAULT_MIT_KD,
            current_threshold: 0.0,
        }
    }

    fn ensure_command_mode(&self, requested: G2CommandMode) -> Result<(), G2Error> {
        let configured = self.command_mode();
        if configured == requested {
            Ok(())
        } else {
            Err(G2Error::CommandModeMismatch {
                requested: requested.label(),
                configured: configured.label(),
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{G2, G2CommandMode};
    use crate::eef::{EefState, SingleEefCommand};
    use crate::protocol::motor::MotorProtocol;
    use crate::protocol::motor::dm::DmProtocol;
    use crate::types::{DecodedFrame, FrameKind, MotorState, ParamValue};

    #[test]
    fn g2_transform_roundtrip() {
        let motor = G2::eef_to_motor(0.04, 0.25, 3.0);
        let eef = G2::motor_to_eef(motor.0, motor.1, motor.2);

        assert!((eef.0 - 0.04).abs() < 1e-6);
        assert!((eef.1 - 0.25).abs() < 1e-6);
        assert!((eef.2 - 3.0).abs() < 1e-6);
    }

    #[test]
    fn g2_enable_preserves_dm_mit_mode_by_default() {
        let g2 = G2::new(7);
        let frames = g2
            .set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let protocol = DmProtocol::new(7);
        let mut expected = protocol.generate_reset_err().expect("reset frames");
        expected.extend(protocol.generate_enable().expect("enable frames"));
        expected.extend(
            protocol
                .generate_param_set("control_mode", &ParamValue::U32(0x01))
                .expect("control mode frames"),
        );
        assert_eq!(frames, expected);
        assert_eq!(g2.state(), EefState::Enabled);
    }

    #[test]
    fn g2_shutdown_emits_dm_disable_frame() {
        let g2 = G2::new(7);
        let frames = g2.shutdown_frames().expect("shutdown frames should build");

        assert_eq!(frames.len(), 1);
        assert_eq!(
            frames[0].payload(),
            &[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]
        );
        assert_eq!(g2.state(), EefState::Disabled);
        assert_eq!(
            g2.control_frames().expect("control gate should be readable"),
            None
        );
    }

    #[test]
    fn g2_control_frames_hold_latest_target() {
        let g2 = G2::new(7);
        g2.set_command_mode(G2CommandMode::Pvt)
            .expect("disabled G2 should accept PVT mode");
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2.complete_state_transition();
        g2.submit_target(&crate::eef::SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 30.0,
            mit_kd: 1.5,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");

        let frames = g2
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2 should emit control frames");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 0x307);
    }

    #[test]
    fn g2_configured_pvt_uses_motor_space_velocity_and_current() {
        let g2 = G2::new(7);
        g2.set_command_mode(G2CommandMode::Pvt)
            .expect("disabled G2 should accept PVT mode");
        g2.set_pvt_params(12.34, 5.130_597);
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2.complete_state_transition();
        let target = SingleEefCommand {
            position: 0.04,
            velocity: 99.0,
            effort: 99.0,
            mit_kp: 0.0,
            mit_kd: 0.0,
            current_threshold: 9.0,
        };
        g2.submit_target(&target).expect("target should be accepted");

        let frame = g2
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2 should emit control frames")
            .remove(0);
        let mut protocol = DmProtocol::new(7);
        match protocol.inspect(&frame).expect("PVT frame should decode") {
            DecodedFrame::MotionCommand { kind, command, .. } => {
                assert_eq!(kind, FrameKind::PvtReq);
                assert!((command.pos - G2::eef_to_motor(target.position, 0.0, 0.0).0).abs() < 1e-6);
                assert!((command.vel - 12.34).abs() < 1e-9);
                assert!((command.current_threshold - 5.130_597).abs() < 1e-6);
            }
            other => panic!("unexpected decoded frame: {other:?}"),
        }
    }

    #[test]
    fn g2_mit_mode_selects_dm_mit_for_activation_and_control() {
        let g2 = G2::new(7);
        g2.set_command_mode(G2CommandMode::Mit)
            .expect("disabled G2 should accept MIT mode");
        let activation = g2
            .set_state(EefState::Enabled)
            .expect("state transition should succeed");
        assert_eq!(activation.last().expect("mode frame").payload()[4], 0x01);
        g2.complete_state_transition();

        g2.submit_target(&SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 30.0,
            mit_kd: 1.5,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");
        let frame = g2
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2 should emit control frames")
            .remove(0);
        let mut protocol = DmProtocol::new(7);
        match protocol.inspect(&frame).expect("MIT frame should decode") {
            DecodedFrame::MotionCommand { kind, .. } => assert_eq!(kind, FrameKind::MitReq),
            other => panic!("unexpected decoded frame: {other:?}"),
        }
    }

    #[test]
    fn g2_free_drive_switches_to_mit_then_restores_configured_mode() {
        let g2 = G2::new(7);
        g2.set_command_mode(G2CommandMode::Pvt)
            .expect("disabled G2 should accept PVT mode");
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let free_drive = g2
            .set_state(EefState::FreeDrive)
            .expect("free-drive transition should succeed");
        assert_eq!(free_drive.last().expect("MIT mode frame").payload()[4], 0x01);

        let enabled = g2
            .set_state(EefState::Enabled)
            .expect("enabled transition should succeed");
        assert_eq!(enabled.last().expect("PVT mode frame").payload()[4], 0x04);
    }

    #[test]
    fn g2_pvt_params_clamp_to_native_dm_range() {
        let g2 = G2::new(7);
        g2.set_pvt_params(1_000.0, 1_000.0);
        assert_eq!(g2.pvt_params(), (100.0, 10.261_194));

        g2.set_pvt_params(-1.0, -1.0);
        assert_eq!(g2.pvt_params(), (0.0, 0.0));
    }

    #[test]
    fn g2_seeds_hold_target_from_feedback_when_enabled() {
        let g2 = G2::new(7);
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let feedback = g2.feedback_from_motor_state(&MotorState {
            is_valid: true,
            joint_id: 7,
            pos: G2::eef_to_motor(0.02, 0.0, 0.0).0,
            vel: 0.0,
            eff: 0.0,
            motor_temp: 0,
            mos_temp: 0,
            error_id: 0,
        });
        g2.seed_target_from_feedback_if_missing(&feedback);

        let target = g2.latest_target().expect("hold target should be seeded");
        assert!((target.position - 0.02).abs() < 1e-6);
        assert_eq!(target.mit_kp, 30.0);
        assert_eq!(target.mit_kd, 1.5);
    }

    #[test]
    fn g2_blocks_control_until_mode_transition_is_queued() {
        let g2 = G2::new(7);
        g2.set_command_mode(G2CommandMode::Pvt)
            .expect("disabled G2 should accept command mode configuration");
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2.submit_target(&SingleEefCommand {
            position: 0.04,
            ..SingleEefCommand::default()
        })
        .expect("target should be accepted");

        assert_eq!(
            g2.control_frames().expect("control gate should be readable"),
            None
        );

        g2.complete_state_transition();
        let frame = g2
            .control_frames()
            .expect("control frames should build")
            .expect("completed transition should release control frames")
            .remove(0);
        assert_eq!(frame.can_id, 0x307);
    }

    #[test]
    fn g2_rejects_command_mode_changes_while_active() {
        let g2 = G2::new(7);
        g2.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        g2.set_command_mode(G2CommandMode::Pvt)
            .expect_err("active G2 must reject command mode changes");
        assert_eq!(g2.command_mode(), G2CommandMode::Mit);
    }

    #[test]
    fn g2_retries_disable_transition_until_enqueue_is_confirmed() {
        let g2 = G2::new(7);
        g2.set_state(EefState::Enabled)
            .expect("enable transition should build");
        g2.complete_state_transition();

        assert_eq!(
            g2.set_state(EefState::Disabled)
                .expect("disable transition should build")
                .len(),
            1
        );
        assert_eq!(
            g2.set_state(EefState::Disabled)
                .expect("unconfirmed disable transition should rebuild")
                .len(),
            1
        );

        g2.complete_state_transition();
        assert!(
            g2.set_state(EefState::Disabled)
                .expect("confirmed disable transition should be idempotent")
                .is_empty()
        );
    }
}
