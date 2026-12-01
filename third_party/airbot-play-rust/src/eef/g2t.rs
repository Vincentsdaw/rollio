use super::{EefState, SingleEefCommand, SingleEefFeedback};
use crate::protocol::motor::MotorProtocol;
use crate::protocol::motor::od::OdProtocol;
use crate::types::{DecodedFrame, MotorCommand, MotorState, ProtocolNodeKind, RawCanFrame};
use std::f64::consts::PI;
use std::sync::{Mutex, RwLock};
use std::time::{SystemTime, UNIX_EPOCH};
use thiserror::Error;
use tokio::sync::broadcast;

/// Maximum grip opening width in meters (from `grip_pos_to_mm(12.5 rad)`).
pub const G2T_FULLY_OPEN_POSITION: f64 = 0.0973;

const GRIP_N_MAX: f64 = 2.00404205;
const GRIP_N_MOTOR_MAX: f64 = 12.5 / (2.0 * PI);

/// The OD position field aliases motor angle onto [-12.5, +12.5] rad
/// (`OdProtocol` POS_MIN/POS_MAX). The G2T reaches full-open at ~+12.5 rad --
/// right on that seam -- so back-driving past full-open wraps the reading to
/// ~-12.5 rad, which the closed clamp would otherwise report as fully closed.
/// Any feedback reading below this threshold is interpreted as such an
/// overshoot wrap (the gripper can never sit ~6 rad *below* the hard closed
/// stop) and is unwrapped by one full aliasing window.
const MOTOR_POS_WRAP_THRESHOLD: f64 = -6.25;
/// Width of the OD aliasing window: POS_MAX - POS_MIN = 25.0 rad.
const MOTOR_POS_WRAP_SPAN: f64 = 25.0;

pub const DEFAULT_MIT_KP: f64 = 1.0;
pub const DEFAULT_MIT_KD: f64 = 0.02;
const DEFAULT_MIT_EFFORT: f64 = 0.0;

pub const DEFAULT_PVT_VELOCITY: f64 = 10.0;
pub const DEFAULT_PVT_CURRENT_THRESHOLD: f64 = 3.0;

const PVT_VEL_MIN: f64 = 0.0;
const PVT_VEL_MAX: f64 = 900.0;
const PVT_CURRENT_THRESHOLD_MIN: f64 = 0.0;
const PVT_CURRENT_THRESHOLD_MAX: f64 = 409.5;

#[derive(Debug, Clone, Copy, Default, Eq, PartialEq)]
pub enum G2tCommandMode {
    #[default]
    Pvt,
    Mit,
}

#[derive(Debug, Error)]
pub enum G2tError {
    #[error("invalid G2T state command while disabled")]
    Disabled,
    #[error("protocol error: {0}")]
    Protocol(String),
}

#[derive(Debug)]
pub struct G2t {
    motor_id: u16,
    protocol: Mutex<OdProtocol>,
    state: RwLock<EefState>,
    command_mode: RwLock<G2tCommandMode>,
    pvt_params: RwLock<(f64, f64)>,
    target_command: Mutex<Option<SingleEefCommand>>,
    latest_feedback: RwLock<Option<SingleEefFeedback>>,
    feedback_tx: broadcast::Sender<SingleEefFeedback>,
}

impl G2t {
    pub fn new(motor_id: u16) -> Self {
        let (feedback_tx, _) = broadcast::channel(128);
        Self {
            motor_id,
            protocol: Mutex::new(OdProtocol::new(motor_id)),
            state: RwLock::new(EefState::Disabled),
            command_mode: RwLock::new(G2tCommandMode::Pvt),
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
        *self.state.read().expect("G2T state lock poisoned")
    }

    pub fn command_mode(&self) -> G2tCommandMode {
        *self
            .command_mode
            .read()
            .expect("G2T command mode lock poisoned")
    }

    pub fn set_command_mode(&self, mode: G2tCommandMode) {
        *self
            .command_mode
            .write()
            .expect("G2T command mode lock poisoned") = mode;
    }

    pub fn set_pvt_params(&self, velocity: f64, current_threshold: f64) {
        *self
            .pvt_params
            .write()
            .expect("G2T PVT params lock poisoned") = (
            velocity.clamp(PVT_VEL_MIN, PVT_VEL_MAX),
            current_threshold.clamp(PVT_CURRENT_THRESHOLD_MIN, PVT_CURRENT_THRESHOLD_MAX),
        );
    }

    pub fn set_state(&self, state: EefState) -> Result<Vec<RawCanFrame>, G2tError> {
        let previous = self.state();
        *self.state.write().expect("G2T state lock poisoned") = state;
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
            .expect("G2T feedback lock poisoned")
            .clone()
    }

    pub fn subscribe_feedback(&self) -> broadcast::Receiver<SingleEefFeedback> {
        self.feedback_tx.subscribe()
    }

    pub fn handle_raw_frame(&self, frame: &RawCanFrame) {
        let decoded = self
            .protocol
            .lock()
            .expect("G2T protocol lock poisoned")
            .inspect(frame);
        if let Some(DecodedFrame::MotionFeedback { node, state }) = decoded
            && node.kind == ProtocolNodeKind::OdMotor
            && node.id == self.motor_id
        {
            let feedback = self.feedback_from_motor_state(&state);
            *self
                .latest_feedback
                .write()
                .expect("G2T feedback lock poisoned") = Some(feedback.clone());
            if self.state() == EefState::Enabled {
                self.seed_target_from_feedback_if_missing(&feedback);
            }
            let _ = self.feedback_tx.send(feedback);
        }
    }

    pub fn feedback_from_motor_state(&self, state: &MotorState) -> SingleEefFeedback {
        let pos = unwrap_motor_pos(state.pos);
        let (position, velocity, effort) = Self::motor_to_eef(pos, state.vel, state.eff);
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
    ) -> Result<Vec<RawCanFrame>, G2tError> {
        if matches!(self.state(), EefState::Disabled) {
            return Err(G2tError::Disabled);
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
            .expect("G2T protocol lock poisoned")
            .generate_mit(&motor_command)
            .map_err(|err| G2tError::Protocol(err.to_string()))
    }

    pub fn build_pvt_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, G2tError> {
        if matches!(self.state(), EefState::Disabled) {
            return Err(G2tError::Disabled);
        }

        let (motor_pos, _, _) =
            Self::eef_to_motor(command.position, command.velocity, command.effort);
        let (pvt_velocity, pvt_current_threshold) = *self
            .pvt_params
            .read()
            .expect("G2T PVT params lock poisoned");
        let motor_command = MotorCommand {
            pos: motor_pos,
            vel: pvt_velocity,
            eff: 0.0,
            mit_kp: 0.0,
            mit_kd: 0.0,
            current_threshold: pvt_current_threshold,
        };

        self.protocol
            .lock()
            .expect("G2T protocol lock poisoned")
            .generate_pv(&motor_command)
            .map_err(|err| G2tError::Protocol(err.to_string()))
    }

    pub fn submit_target(&self, command: &SingleEefCommand) -> Result<(), G2tError> {
        if self.state() != EefState::Enabled {
            return Err(G2tError::Disabled);
        }
        *self
            .target_command
            .lock()
            .expect("G2T target command lock poisoned") = Some(command.clone());
        Ok(())
    }

    pub fn latest_target(&self) -> Option<SingleEefCommand> {
        self.target_command
            .lock()
            .expect("G2T target command lock poisoned")
            .clone()
    }

    pub fn control_frames(&self) -> Result<Option<Vec<RawCanFrame>>, G2tError> {
        match self.state() {
            EefState::Disabled => Ok(None),
            EefState::FreeDrive => Ok(Some(self.build_mit_command(&SingleEefCommand::default())?)),
            EefState::Enabled => {
                self.seed_target_from_latest_feedback_if_missing();
                let target = self.latest_target().unwrap_or_default();
                let frames = match self.command_mode() {
                    G2tCommandMode::Pvt => self.build_pvt_command(&target)?,
                    G2tCommandMode::Mit => self.build_mit_command(&target)?,
                };
                Ok(Some(frames))
            }
        }
    }

    pub fn shutdown_frames(&self) -> Result<Vec<RawCanFrame>, G2tError> {
        self.clear_target();
        Ok(Vec::new())
    }

    pub fn motor_to_eef(motor_pos: f64, motor_vel: f64, motor_eff: f64) -> (f64, f64, f64) {
        let mm = grip_pos_to_mm(motor_pos);
        let eef_m = mm / 1000.0;
        let eef_m_s = grip_vel_rad_to_mm(mm, motor_vel) / 1000.0;
        let eef_n = grip_torque_to_force(mm, motor_eff);
        (eef_m, eef_m_s, eef_n)
    }

    pub fn eef_to_motor(eef_m: f64, eef_m_s: f64, eef_n: f64) -> (f64, f64, f64) {
        let mm = eef_m * 1000.0;
        let pos = grip_mm_to_pos(mm);
        let vel = grip_vel_mm_to_rad(mm, eef_m_s * 1000.0);
        let torque = grip_force_to_torque(mm, eef_n);
        (pos, vel, torque)
    }

    fn clear_target(&self) {
        self.target_command
            .lock()
            .expect("G2T target command lock poisoned")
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
            .expect("G2T target command lock poisoned");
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

fn grip_poly_eval(n: f64) -> f64 {
    let mut r = 0.21401892;
    r = r * n - 0.49277601;
    r = r * n + 3.92532413;
    r = r * n - 16.90450749;
    r = r * n - 30.17468821;
    r = r * n + 97.75153295;
    r
}

fn grip_inv_poly_eval(x: f64) -> f64 {
    let mut r = -1.45155965e-10;
    r = r * x + 2.92229449e-8;
    r = r * x - 2.72917502e-6;
    r = r * x + 1.24852183e-4;
    r = r * x - 0.0206430053;
    r = r * x + 2.00404205;
    r
}

fn grip_torque_coeff(x: f64) -> f64 {
    let mut r = -6.88825882e-11;
    r = r * x + 1.31332107e-8;
    r = r * x - 8.14703776e-7;
    r = r * x - 1.51909654e-5;
    r = r * x + 2.08353234e-3;
    r = r * x + 0.29735772;
    r
}

fn grip_dpos_dmm(grip_mm: f64) -> f64 {
    let mut dr = 5.0 * (-1.45155965e-10);
    dr = dr * grip_mm + 4.0 * 2.92229449e-8;
    dr = dr * grip_mm + 3.0 * (-2.72917502e-6);
    dr = dr * grip_mm + 2.0 * 1.24852183e-4;
    dr = dr * grip_mm + (-0.0206430053);
    -dr * 2.0 * PI
}

fn clamp(value: f64, min: f64, max: f64) -> f64 {
    value.clamp(min, max)
}

fn grip_mm_to_pos(grip_mm: f64) -> f64 {
    let raw_n = grip_inv_poly_eval(grip_mm);
    let mut motor_n = GRIP_N_MAX - raw_n;
    motor_n = clamp(motor_n, 0.0, GRIP_N_MOTOR_MAX);
    motor_n * 2.0 * PI
}

/// Undo the OD encoder's position aliasing for the G2T feedback path. A
/// reading below [`MOTOR_POS_WRAP_THRESHOLD`] is an overshoot past full-open
/// that wrapped to the negative half of the [-12.5, +12.5] rad field; shift it
/// back by one aliasing window so `grip_pos_to_mm` reports full-open instead of
/// snapping to closed. Readings at or above the threshold (all normal travel,
/// including near-closed noise) pass through unchanged.
fn unwrap_motor_pos(pos: f64) -> f64 {
    if pos < MOTOR_POS_WRAP_THRESHOLD {
        pos + MOTOR_POS_WRAP_SPAN
    } else {
        pos
    }
}

fn grip_pos_to_mm(pos: f64) -> f64 {
    let motor_n = pos / (2.0 * PI);
    let mut raw_n = GRIP_N_MAX - motor_n;
    raw_n = clamp(raw_n, 0.0, GRIP_N_MAX);
    grip_poly_eval(raw_n)
}

fn grip_vel_mm_to_rad(grip_mm: f64, grip_vel_mm_s: f64) -> f64 {
    grip_vel_mm_s * grip_dpos_dmm(grip_mm)
}

fn grip_vel_rad_to_mm(grip_mm: f64, motor_vel_rad_s: f64) -> f64 {
    let jac = grip_dpos_dmm(grip_mm);
    if jac.abs() < 1e-6 {
        return 0.0;
    }
    motor_vel_rad_s / jac
}

fn grip_force_to_torque(grip_mm: f64, force: f64) -> f64 {
    grip_torque_coeff(grip_mm) * force / 30.0
}

fn grip_torque_to_force(grip_mm: f64, torque: f64) -> f64 {
    let k = grip_torque_coeff(grip_mm);
    if k.abs() < 1e-6 {
        return 0.0;
    }
    torque * 30.0 / k
}

#[cfg(test)]
mod tests {
    use super::{G2T_FULLY_OPEN_POSITION, G2t, unwrap_motor_pos};
    use crate::eef::{EefState, SingleEefCommand};
    use crate::types::MotorState;

    #[test]
    fn g2t_position_roundtrip_at_sample_points() {
        for mm in [0.0, 20.0, 50.0, 90.0] {
            let eef_m = mm / 1000.0;
            let motor = G2t::eef_to_motor(eef_m, 0.0, 0.0);
            let eef = G2t::motor_to_eef(motor.0, motor.1, motor.2);
            assert!(
                (eef.0 - eef_m).abs() < 1e-4,
                "roundtrip failed at {mm} mm: got {} m",
                eef.0
            );
        }
    }

    #[test]
    fn g2t_endpoint_closed_is_zero() {
        let (eef_m, _, _) = G2t::motor_to_eef(0.0, 0.0, 0.0);
        // The closed-width polynomial bottoms out at ~-0.05 mm (the documented
        // closed offset), not exactly 0, so allow the same 1e-4 m tolerance
        // the roundtrip test uses.
        assert!(
            eef_m.abs() < 1e-4,
            "closed endpoint should be ~0 m, got {eef_m} m"
        );
    }

    #[test]
    fn g2t_endpoint_open_near_max() {
        let (eef_m, _, _) = G2t::motor_to_eef(12.5, 0.0, 0.0);
        assert!((eef_m - G2T_FULLY_OPEN_POSITION).abs() < 0.002);
    }

    #[test]
    fn g2t_state_changes_do_not_emit_frames() {
        let g2t = G2t::new(7);
        let frames = g2t
            .set_state(EefState::Enabled)
            .expect("state transition should succeed");

        assert!(frames.is_empty());
        assert_eq!(g2t.state(), EefState::Enabled);
    }

    #[test]
    fn g2t_control_frames_hold_latest_target() {
        let g2t = G2t::new(7);
        g2t.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2t.submit_target(&SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 10.0,
            mit_kd: 0.5,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");

        let frames = g2t
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2T should emit control frames");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 7);
    }

    #[test]
    fn g2t_seeds_hold_target_from_feedback_when_enabled() {
        let g2t = G2t::new(7);
        g2t.set_state(EefState::Enabled)
            .expect("state transition should succeed");

        let feedback = g2t.feedback_from_motor_state(&MotorState {
            is_valid: true,
            joint_id: 7,
            pos: G2t::eef_to_motor(0.04, 0.0, 0.0).0,
            vel: 0.0,
            eff: 0.0,
            motor_temp: 0,
            mos_temp: 0,
            error_id: 0,
        });
        g2t.seed_target_from_feedback_if_missing(&feedback);

        let target = g2t.latest_target().expect("hold target should be seeded");
        assert!((target.position - 0.04).abs() < 1e-3);
        assert_eq!(target.mit_kp, super::DEFAULT_MIT_KP);
        assert_eq!(target.mit_kd, super::DEFAULT_MIT_KD);
    }

    #[test]
    fn g2t_free_drive_emits_zero_mit_control_frames() {
        let g2t = G2t::new(7);
        g2t.set_state(EefState::FreeDrive)
            .expect("state transition should succeed");

        let frames = g2t
            .control_frames()
            .expect("control frames should build")
            .expect("free-drive G2T should emit control frames");
        assert_eq!(frames.len(), 1);
        assert!(g2t.latest_target().is_none());
    }

    #[test]
    fn g2t_pvt_is_default_and_emits_pv_frame() {
        let g2t = G2t::new(7);
        assert_eq!(g2t.command_mode(), super::G2tCommandMode::Pvt);
        g2t.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2t.submit_target(&SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 0.0,
            mit_kd: 0.0,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");

        let frames = g2t
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2T should emit control frames");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 7);
        assert_eq!(frames[0].data[0] & 0xE0, 0x20);
        assert_eq!(frames[0].data[7] & 0x03, 0x01);
    }

    #[test]
    fn g2t_mit_mode_emits_mit_frame() {
        let g2t = G2t::new(7);
        g2t.set_command_mode(super::G2tCommandMode::Mit);
        g2t.set_state(EefState::Enabled)
            .expect("state transition should succeed");
        g2t.submit_target(&SingleEefCommand {
            position: 0.04,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 10.0,
            mit_kd: 0.5,
            current_threshold: 0.0,
        })
        .expect("target should be accepted");

        let frames = g2t
            .control_frames()
            .expect("control frames should build")
            .expect("enabled G2T should emit control frames");
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].can_id, 7);
        assert_eq!(frames[0].data[0] & 0xE0, 0x00);
    }

    #[test]
    fn unwrap_motor_pos_shifts_only_overshoot_wrap() {
        // Wrapped overshoot (below the -6.25 rad threshold) is shifted +25.0.
        assert!((unwrap_motor_pos(-12.5) - 12.5).abs() < 1e-9);
        assert!((unwrap_motor_pos(-12.4) - 12.6).abs() < 1e-9);
        assert!((unwrap_motor_pos(-6.3) - 18.7).abs() < 1e-9);
        // At/above the threshold (all normal travel + near-closed noise) is
        // left untouched.
        assert!((unwrap_motor_pos(-6.2) - (-6.2)).abs() < 1e-9);
        assert!((unwrap_motor_pos(-0.05) - (-0.05)).abs() < 1e-9);
        assert!((unwrap_motor_pos(0.0)).abs() < 1e-9);
        assert!((unwrap_motor_pos(9.6) - 9.6).abs() < 1e-9);
        assert!((unwrap_motor_pos(12.5) - 12.5).abs() < 1e-9);
    }

    #[test]
    fn g2t_overshoot_wrap_reports_full_open_not_closed() {
        // A back-driven overshoot past full-open wraps the OD reading to
        // ~-12.5 rad; feedback must report ~full-open, not snap to closed.
        let g2t = G2t::new(7);
        let feedback = g2t.feedback_from_motor_state(&MotorState {
            is_valid: true,
            joint_id: 7,
            pos: -12.47,
            vel: 0.0,
            eff: 0.0,
            motor_temp: 0,
            mos_temp: 0,
            error_id: 0,
        });
        assert!(
            (feedback.position - G2T_FULLY_OPEN_POSITION).abs() < 0.002,
            "overshoot should report ~full-open, got {} m",
            feedback.position
        );
    }

    #[test]
    fn g2t_near_closed_feedback_still_reads_closed() {
        // Slightly-negative readings near the closed stop must stay closed,
        // i.e. the unwrap threshold does not misfire on normal noise.
        let g2t = G2t::new(7);
        let feedback = g2t.feedback_from_motor_state(&MotorState {
            is_valid: true,
            joint_id: 7,
            pos: -0.05,
            vel: 0.0,
            eff: 0.0,
            motor_temp: 0,
            mos_temp: 0,
            error_id: 0,
        });
        assert!(
            feedback.position.abs() < 1e-3,
            "near-closed reading should stay ~0 m, got {} m",
            feedback.position
        );
    }

    #[test]
    fn g2t_command_clamps_to_valid_motor_range() {
        // Control direction is asymmetric: an over-full-open or over-closed
        // commanded width must clamp the solved motor angle to [0, 12.5] rad,
        // never producing a negative/wrapped angle.
        for eef_m in [-0.05, 0.0, 0.04, G2T_FULLY_OPEN_POSITION, 0.15] {
            let (pos, _, _) = G2t::eef_to_motor(eef_m, 0.0, 0.0);
            assert!(
                (0.0..=12.5).contains(&pos),
                "commanded motor angle {pos} rad out of [0, 12.5] for {eef_m} m"
            );
        }
    }
}
