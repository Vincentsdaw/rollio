use super::{EefState, SingleEefCommand, SingleEefFeedback};
use crate::protocol::motor::MotorProtocol;
use crate::protocol::motor::od::OdProtocol;
use crate::types::{DecodedFrame, MotorCommand, MotorState, ProtocolNodeKind, RawCanFrame};
use std::sync::{Mutex, RwLock};
use std::time::{SystemTime, UNIX_EPOCH};
use thiserror::Error;
use tokio::sync::broadcast;

/// Motor angle (radians) at which the GT gripper is fully open. Derived from
/// the user-reported reading of `-0.2197` produced by the E2 control program
/// (`airbot-play-e2-ws`), whose `motor_to_eef` is `-motor_pos * 0.018`.
const MOTOR_RAD_AT_FULLY_OPEN: f64 = 0.2197 / 0.018;
/// Physical opening width of the GT gripper, expressed in meters.
const PHYSICAL_OPEN_WIDTH_METERS: f64 = 0.095;
/// Linear motor-to-EEF scale for GT. Positive sign convention (closed = 0,
/// open = +0.095 m), opposite of E2's negative convention.
const POSITION_SCALE: f64 = PHYSICAL_OPEN_WIDTH_METERS / MOTOR_RAD_AT_FULLY_OPEN;

/// EEF-space position when the GT gripper is fully closed.
pub const GT_FULLY_CLOSED_POSITION: f64 = 0.0;
/// EEF-space position when the GT gripper is fully open (in meters).
pub const GT_FULLY_OPEN_POSITION: f64 = PHYSICAL_OPEN_WIDTH_METERS;

pub const DEFAULT_MIT_KP: f64 = 1.0;
pub const DEFAULT_MIT_KD: f64 = 0.01;
const DEFAULT_MIT_EFFORT: f64 = 0.0;

#[derive(Debug, Error)]
pub enum GtError {
    #[error("invalid GT state command while disabled")]
    Disabled,
    #[error("protocol error: {0}")]
    Protocol(String),
}

#[derive(Debug)]
pub struct Gt {
    motor_id: u16,
    protocol: Mutex<OdProtocol>,
    state: RwLock<EefState>,
    target_command: Mutex<Option<SingleEefCommand>>,
    latest_feedback: RwLock<Option<SingleEefFeedback>>,
    feedback_tx: broadcast::Sender<SingleEefFeedback>,
}

impl Gt {
    pub fn new(motor_id: u16) -> Self {
        let (feedback_tx, _) = broadcast::channel(128);
        Self {
            motor_id,
            protocol: Mutex::new(OdProtocol::new(motor_id)),
            state: RwLock::new(EefState::Disabled),
            target_command: Mutex::new(None),
            latest_feedback: RwLock::new(None),
            feedback_tx,
        }
    }

    pub fn motor_id(&self) -> u16 {
        self.motor_id
    }

    pub fn state(&self) -> EefState {
        *self.state.read().expect("GT state lock poisoned")
    }

    pub fn set_state(&self, state: EefState) -> Result<Vec<RawCanFrame>, GtError> {
        let previous = self.state();
        *self.state.write().expect("GT state lock poisoned") = state;
        if previous != state {
            match state {
                EefState::Disabled | EefState::FreeDrive => self.clear_target(),
                EefState::Enabled => self.seed_target_from_latest_feedback_if_missing(),
            }
        }
        Ok(Vec::new())
    }

    pub fn latest_feedback(&self) -> Option<SingleEefFeedback> {
        self.latest_feedback
            .read()
            .expect("GT feedback lock poisoned")
            .clone()
    }

    pub fn subscribe_feedback(&self) -> broadcast::Receiver<SingleEefFeedback> {
        self.feedback_tx.subscribe()
    }

    pub fn handle_raw_frame(&self, frame: &RawCanFrame) {
        let decoded = self
            .protocol
            .lock()
            .expect("GT protocol lock poisoned")
            .inspect(frame);
        if let Some(DecodedFrame::MotionFeedback { node, state }) = decoded
            && node.kind == ProtocolNodeKind::OdMotor
            && node.id == self.motor_id
        {
            let feedback = self.feedback_from_motor_state(&state);
            *self
                .latest_feedback
                .write()
                .expect("GT feedback lock poisoned") = Some(feedback.clone());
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
    ) -> Result<Vec<RawCanFrame>, GtError> {
        if matches!(self.state(), EefState::Disabled) {
            return Err(GtError::Disabled);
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
            .expect("GT protocol lock poisoned")
            .generate_mit(&motor_command)
            .map_err(|err| GtError::Protocol(err.to_string()))
    }

    pub fn submit_target(&self, command: &SingleEefCommand) -> Result<(), GtError> {
        if self.state() != EefState::Enabled {
            return Err(GtError::Disabled);
        }
        *self
            .target_command
            .lock()
            .expect("GT target command lock poisoned") = Some(command.clone());
        Ok(())
    }

    pub fn latest_target(&self) -> Option<SingleEefCommand> {
        self.target_command
            .lock()
            .expect("GT target command lock poisoned")
            .clone()
    }

    pub fn control_frames(&self) -> Result<Option<Vec<RawCanFrame>>, GtError> {
        match self.state() {
            EefState::Disabled => Ok(None),
            EefState::FreeDrive => Ok(Some(self.build_mit_command(&SingleEefCommand::default())?)),
            EefState::Enabled => {
                self.seed_target_from_latest_feedback_if_missing();
                let target = self.latest_target().unwrap_or_default();
                Ok(Some(self.build_mit_command(&target)?))
            }
        }
    }

    pub fn shutdown_frames(&self) -> Result<Vec<RawCanFrame>, GtError> {
        self.clear_target();
        Ok(Vec::new())
    }

    pub fn motor_to_eef(motor_pos: f64, motor_vel: f64, _motor_eff: f64) -> (f64, f64, f64) {
        (motor_pos * POSITION_SCALE, motor_vel * POSITION_SCALE, 0.0)
    }

    pub fn eef_to_motor(eef_pos: f64, eef_vel: f64, _eef_eff: f64) -> (f64, f64, f64) {
        (eef_pos / POSITION_SCALE, eef_vel / POSITION_SCALE, 0.0)
    }

    fn clear_target(&self) {
        self.target_command
            .lock()
            .expect("GT target command lock poisoned")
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
            .expect("GT target command lock poisoned");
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
}

#[cfg(test)]
mod tests {
    use super::{GT_FULLY_OPEN_POSITION, Gt, MOTOR_RAD_AT_FULLY_OPEN, PHYSICAL_OPEN_WIDTH_METERS};
    use crate::eef::{EefState, SingleEefCommand};
    use crate::types::MotorState;

    #[test]
    fn gt_transform_roundtrip() {
        let motor = Gt::eef_to_motor(GT_FULLY_OPEN_POSITION, 0.5, 0.0);
        let eef = Gt::motor_to_eef(motor.0, motor.1, motor.2);

        assert!((eef.0 - GT_FULLY_OPEN_POSITION).abs() < 1e-9);
        assert!((eef.1 - 0.5).abs() < 1e-9);
        assert_eq!(eef.2, 0.0);
    }

    #[test]
    fn gt_open_value_matches_e2_measurement() {
        let (eef_pos, _, _) = Gt::motor_to_eef(MOTOR_RAD_AT_FULLY_OPEN, 0.0, 0.0);
        assert!((eef_pos - PHYSICAL_OPEN_WIDTH_METERS).abs() < 1e-9);
    }

    #[test]
    fn gt_state_changes_do_not_emit_frames() {
        let gt = Gt::new(9);
        let frames = gt
            .set_state(EefState::Enabled)
            .expect("state transition should succeed");

        assert!(frames.is_empty());
        assert_eq!(gt.state(), EefState::Enabled);
    }

    #[test]
    fn gt_control_frames_hold_latest_target() {
        let gt = Gt::new(9);
        gt.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        gt.submit_target(&SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 1.0,
            mit_kd: 0.01,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");

        let frames = gt
            .control_frames()
            .expect("control frames should build")
            .expect("enabled GT should emit control frames");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 9);
    }

    #[test]
    fn gt_emits_zero_mit_poll_when_enabled_without_target() {
        let gt = Gt::new(9);
        gt.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let frames = gt
            .control_frames()
            .expect("control frames should build")
            .expect("enabled GT with no target should still emit a feedback poll");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 9);
        assert!(gt.latest_target().is_none());
    }

    #[test]
    fn gt_seeds_hold_target_from_feedback_when_enabled() {
        let gt = Gt::new(9);
        gt.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let feedback = gt.feedback_from_motor_state(&MotorState {
            is_valid: true,
            joint_id: 9,
            pos: Gt::eef_to_motor(0.04, 0.0, 0.0).0,
            vel: 0.0,
            eff: 0.0,
            motor_temp: 0,
            mos_temp: 0,
            error_id: 0,
        });
        gt.seed_target_from_feedback_if_missing(&feedback);

        let target = gt.latest_target().expect("hold target should be seeded");
        assert!((target.position - 0.04).abs() < 1e-9);
        assert_eq!(target.mit_kp, 1.0);
        assert_eq!(target.mit_kd, 0.01);
    }
}
