use super::{
    E2, E2Error, EefState, G2, G2CommandMode, G2Error, G2t, G2tError, Gt, GtError,
    SingleEefCommand, SingleEefFeedback,
};
use crate::can::worker::{CanTxPriority, CanWorker};
use crate::model::MountedEefType;
use crate::types::RawCanFrame;
use std::future::pending;
use std::sync::Arc;
use std::time::Duration;
use thiserror::Error;
use tokio::sync::{Mutex as AsyncMutex, MutexGuard as AsyncMutexGuard, broadcast, mpsc};
use tokio::task::JoinHandle;
use tokio::time::{MissedTickBehavior, interval};
use tracing::warn;

const DEFAULT_EEF_MOTOR_ID: u16 = 7;
const GT_EEF_MOTOR_ID: u16 = 9;
const E2_FEEDBACK_PUMP_INTERVAL: Duration = Duration::from_millis(20);
const MIT_CONTROL_INTERVAL: Duration = Duration::from_millis(4);

/// Returns the default CAN motor id for the given mounted end-effector. GT
/// lives on CAN id 0x09; everything else uses motor id 7.
pub fn default_motor_id_for_eef(mounted_eef: &MountedEefType) -> u16 {
    match mounted_eef {
        MountedEefType::Gt => GT_EEF_MOTOR_ID,
        _ => DEFAULT_EEF_MOTOR_ID,
    }
}

/// Returns the CAN motor id that the EEF runtime listens on for the given
/// mounted end-effector, or `None` if the runtime does not own a motor on the
/// CAN bus (e.g. unknown / no end-effector).
pub fn eef_motor_id_for(mounted_eef: &MountedEefType) -> Option<u16> {
    match mounted_eef {
        MountedEefType::E2B | MountedEefType::G2 | MountedEefType::G2t => {
            Some(DEFAULT_EEF_MOTOR_ID)
        }
        MountedEefType::Gt => Some(GT_EEF_MOTOR_ID),
        MountedEefType::None | MountedEefType::Other(_) => None,
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum EefRuntimeProfile {
    #[default]
    Generic,
    E2,
    G2,
    Gt,
}

impl EefRuntimeProfile {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Generic => "generic",
            Self::E2 => "e2",
            Self::G2 => "g2",
            Self::Gt => "gt",
        }
    }

    pub fn matches_mounted_eef(&self, mounted_eef: &MountedEefType) -> bool {
        match self {
            Self::Generic => true,
            Self::E2 => matches!(mounted_eef, MountedEefType::E2B),
            Self::G2 => matches!(mounted_eef, MountedEefType::G2),
            Self::Gt => matches!(mounted_eef, MountedEefType::Gt),
        }
    }
}

#[derive(Debug, Error)]
pub enum EefRuntimeError {
    #[error("mounted end-effector `{mounted}` is not compatible with runtime profile `{profile}`")]
    IncompatibleProfile {
        profile: &'static str,
        mounted: String,
    },
    #[error("mounted end-effector `{mounted}` is not managed by the runtime")]
    UnsupportedMountedEef { mounted: String },
    #[error("mounted end-effector `{mounted}` does not accept `{command}` commands")]
    UnsupportedCommand {
        command: &'static str,
        mounted: String,
    },
    #[error(transparent)]
    E2(#[from] E2Error),
    #[error(transparent)]
    G2(#[from] G2Error),
    #[error(transparent)]
    G2t(#[from] G2tError),
    #[error(transparent)]
    Gt(#[from] GtError),
}

#[derive(Debug)]
enum EefRuntimeInner {
    None,
    E2(E2),
    G2(G2),
    G2t(G2t),
    Gt(Gt),
}

#[derive(Debug)]
pub struct EefRuntime {
    mounted_eef: MountedEefType,
    inner: EefRuntimeInner,
    transmission_lock: AsyncMutex<()>,
}

impl EefRuntime {
    pub fn new(mounted_eef: MountedEefType) -> Self {
        let motor_id = default_motor_id_for_eef(&mounted_eef);
        Self::with_motor_id(mounted_eef, motor_id)
    }

    pub fn with_motor_id(mounted_eef: MountedEefType, motor_id: u16) -> Self {
        let inner = match &mounted_eef {
            MountedEefType::E2B => EefRuntimeInner::E2(E2::new(motor_id)),
            MountedEefType::G2 => EefRuntimeInner::G2(G2::new(motor_id)),
            MountedEefType::G2t => EefRuntimeInner::G2t(G2t::new(motor_id)),
            MountedEefType::Gt => EefRuntimeInner::Gt(Gt::new(motor_id)),
            _ => EefRuntimeInner::None,
        };
        Self {
            mounted_eef,
            inner,
            transmission_lock: AsyncMutex::new(()),
        }
    }

    pub(crate) async fn lock_transmission(&self) -> AsyncMutexGuard<'_, ()> {
        self.transmission_lock.lock().await
    }

    pub fn mounted_eef(&self) -> &MountedEefType {
        &self.mounted_eef
    }

    pub fn validate_profile(&self, profile: EefRuntimeProfile) -> Result<(), EefRuntimeError> {
        if profile.matches_mounted_eef(&self.mounted_eef) {
            Ok(())
        } else {
            Err(EefRuntimeError::IncompatibleProfile {
                profile: profile.label(),
                mounted: self.mounted_eef.as_label().to_owned(),
            })
        }
    }

    pub fn subscribe_feedback(&self) -> Option<broadcast::Receiver<SingleEefFeedback>> {
        match &self.inner {
            EefRuntimeInner::None => None,
            EefRuntimeInner::E2(runtime) => Some(runtime.subscribe_feedback()),
            EefRuntimeInner::G2(runtime) => Some(runtime.subscribe_feedback()),
            EefRuntimeInner::G2t(runtime) => Some(runtime.subscribe_feedback()),
            EefRuntimeInner::Gt(runtime) => Some(runtime.subscribe_feedback()),
        }
    }

    pub fn latest_feedback(&self) -> Option<SingleEefFeedback> {
        match &self.inner {
            EefRuntimeInner::None => None,
            EefRuntimeInner::E2(runtime) => runtime.latest_feedback(),
            EefRuntimeInner::G2(runtime) => runtime.latest_feedback(),
            EefRuntimeInner::G2t(runtime) => runtime.latest_feedback(),
            EefRuntimeInner::Gt(runtime) => runtime.latest_feedback(),
        }
    }

    pub fn handle_raw_frame(&self, frame: &RawCanFrame) {
        match &self.inner {
            EefRuntimeInner::None => {}
            EefRuntimeInner::E2(runtime) => runtime.handle_raw_frame(frame),
            EefRuntimeInner::G2(runtime) => runtime.handle_raw_frame(frame),
            EefRuntimeInner::G2t(runtime) => runtime.handle_raw_frame(frame),
            EefRuntimeInner::Gt(runtime) => runtime.handle_raw_frame(frame),
        }
    }

    pub fn set_state(&self, state: EefState) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(runtime) => Ok(runtime.set_state(state)?),
            EefRuntimeInner::G2(runtime) => Ok(runtime.set_state(state)?),
            EefRuntimeInner::G2t(runtime) => Ok(runtime.set_state(state)?),
            EefRuntimeInner::Gt(runtime) => Ok(runtime.set_state(state)?),
        }
    }

    pub fn build_e2_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(runtime) => Ok(runtime.build_mit_command(command)?),
            EefRuntimeInner::G2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("E2"))
            }
        }
    }

    pub fn build_g2_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2 MIT"))
            }
            EefRuntimeInner::G2(runtime) => Ok(runtime.build_configured_mit_command(command)?),
        }
    }

    pub fn submit_g2_target(&self, command: &SingleEefCommand) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2"))
            }
            EefRuntimeInner::G2(runtime) => Ok(runtime.submit_target(command)?),
        }
    }

    pub fn submit_g2_mit_target(&self, command: &SingleEefCommand) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2 MIT"))
            }
            EefRuntimeInner::G2(runtime) => {
                Ok(runtime.submit_target_for_mode(command, G2CommandMode::Mit)?)
            }
        }
    }

    pub fn submit_g2_pvt_target(&self, command: &SingleEefCommand) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2 PVT"))
            }
            EefRuntimeInner::G2(runtime) => {
                Ok(runtime.submit_target_for_mode(command, G2CommandMode::Pvt)?)
            }
        }
    }

    pub fn build_g2_pvt_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2 PVT"))
            }
            EefRuntimeInner::G2(runtime) => Ok(runtime.build_pvt_command(command)?),
        }
    }

    pub fn build_gt_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2(_) | EefRuntimeInner::G2t(_) => {
                Err(self.unsupported_command("GT MIT"))
            }
            EefRuntimeInner::Gt(runtime) => Ok(runtime.build_mit_command(command)?),
        }
    }

    pub fn submit_gt_mit_target(&self, command: &SingleEefCommand) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2(_) | EefRuntimeInner::G2t(_) => {
                Err(self.unsupported_command("GT MIT"))
            }
            EefRuntimeInner::Gt(runtime) => Ok(runtime.submit_target(command)?),
        }
    }

    pub fn build_g2t_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2T MIT"))
            }
            EefRuntimeInner::G2t(runtime) => Ok(runtime.build_mit_command(command)?),
        }
    }

    pub fn submit_g2t_mit_target(&self, command: &SingleEefCommand) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Err(self.unsupported_mounted_eef()),
            EefRuntimeInner::E2(_) | EefRuntimeInner::G2(_) | EefRuntimeInner::Gt(_) => {
                Err(self.unsupported_command("G2T MIT"))
            }
            EefRuntimeInner::G2t(runtime) => Ok(runtime.submit_target(command)?),
        }
    }

    pub fn set_g2t_command_mode(
        &self,
        mode: super::G2tCommandMode,
        velocity: f64,
        current_threshold: f64,
    ) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::G2t(runtime) => {
                runtime.set_command_mode(mode);
                runtime.set_pvt_params(velocity, current_threshold);
                Ok(())
            }
            EefRuntimeInner::None
            | EefRuntimeInner::E2(_)
            | EefRuntimeInner::G2(_)
            | EefRuntimeInner::Gt(_) => Ok(()),
        }
    }

    pub fn set_g2_command_mode(
        &self,
        mode: G2CommandMode,
        velocity: f64,
        current_threshold: f64,
    ) -> Result<(), EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::G2(runtime) => {
                runtime.set_command_mode(mode)?;
                runtime.set_pvt_params(velocity, current_threshold);
                Ok(())
            }
            EefRuntimeInner::None
            | EefRuntimeInner::E2(_)
            | EefRuntimeInner::G2t(_)
            | EefRuntimeInner::Gt(_) => Ok(()),
        }
    }

    pub fn shutdown_frames(&self) -> Result<Vec<RawCanFrame>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Ok(Vec::new()),
            EefRuntimeInner::E2(runtime) => Ok(runtime.shutdown_frames()?),
            EefRuntimeInner::G2(runtime) => Ok(runtime.shutdown_frames()?),
            EefRuntimeInner::G2t(runtime) => Ok(runtime.shutdown_frames()?),
            EefRuntimeInner::Gt(runtime) => Ok(runtime.shutdown_frames()?),
        }
    }

    pub fn complete_state_transition(&self) {
        if let EefRuntimeInner::G2(runtime) = &self.inner {
            runtime.complete_state_transition();
        }
    }

    pub fn feedback_pump_interval(&self) -> Option<Duration> {
        match &self.inner {
            EefRuntimeInner::E2(_) => Some(E2_FEEDBACK_PUMP_INTERVAL),
            EefRuntimeInner::None
            | EefRuntimeInner::G2(_)
            | EefRuntimeInner::G2t(_)
            | EefRuntimeInner::Gt(_) => None,
        }
    }

    pub fn realtime_control_interval(&self) -> Option<Duration> {
        match &self.inner {
            EefRuntimeInner::G2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => {
                Some(MIT_CONTROL_INTERVAL)
            }
            EefRuntimeInner::None | EefRuntimeInner::E2(_) => None,
        }
    }

    pub fn feedback_pump_frames(&self) -> Result<Option<Vec<RawCanFrame>>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Ok(None),
            EefRuntimeInner::G2(_) | EefRuntimeInner::G2t(_) | EefRuntimeInner::Gt(_) => Ok(None),
            EefRuntimeInner::E2(runtime) => {
                if !matches!(runtime.state(), EefState::Enabled | EefState::FreeDrive) {
                    return Ok(None);
                }
                Ok(Some(runtime.build_feedback_poll_command()?))
            }
        }
    }

    pub fn realtime_control_frames(&self) -> Result<Option<Vec<RawCanFrame>>, EefRuntimeError> {
        match &self.inner {
            EefRuntimeInner::None => Ok(None),
            EefRuntimeInner::E2(_) => Ok(None),
            EefRuntimeInner::G2(runtime) => Ok(runtime.control_frames()?),
            EefRuntimeInner::G2t(runtime) => Ok(runtime.control_frames()?),
            EefRuntimeInner::Gt(runtime) => Ok(runtime.control_frames()?),
        }
    }

    fn unsupported_command(&self, command: &'static str) -> EefRuntimeError {
        EefRuntimeError::UnsupportedCommand {
            command,
            mounted: self.mounted_eef.as_label().to_owned(),
        }
    }

    fn unsupported_mounted_eef(&self) -> EefRuntimeError {
        EefRuntimeError::UnsupportedMountedEef {
            mounted: self.mounted_eef.as_label().to_owned(),
        }
    }
}

pub fn spawn_eef_runtime_task(
    mut eef_rx: Option<mpsc::Receiver<RawCanFrame>>,
    eef: Arc<EefRuntime>,
    worker: Arc<CanWorker>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut feedback_tick = eef.feedback_pump_interval().map(interval);
        if let Some(tick) = feedback_tick.as_mut() {
            tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
        }

        let mut control_tick = eef.realtime_control_interval().map(interval);
        if let Some(tick) = control_tick.as_mut() {
            tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
        }

        loop {
            tokio::select! {
                frame = async {
                    match eef_rx.as_mut() {
                        Some(frames_rx) => frames_rx.recv().await,
                        None => pending().await,
                    }
                } => {
                    match frame {
                        Some(frame) => eef.handle_raw_frame(&frame),
                        None => {
                            eef_rx = None;
                            if feedback_tick.is_none() && control_tick.is_none() {
                                break;
                            }
                        }
                    }
                }
                _ = async {
                    match feedback_tick.as_mut() {
                        Some(tick) => tick.tick().await,
                        None => pending().await,
                    }
                }, if feedback_tick.is_some() => {
                    let _transmission = eef.lock_transmission().await;
                    match eef.feedback_pump_frames() {
                        Ok(Some(frames)) if !frames.is_empty() => {
                            if let Err(err) = worker.send_frames(CanTxPriority::Control, frames).await {
                                warn!(error = %err, "failed to send EEF feedback pump frames");
                                break;
                            }
                        }
                        Ok(_) => {}
                        Err(err) => warn!(error = %err, "failed to build EEF feedback pump frames"),
                    }
                }
                _ = async {
                    match control_tick.as_mut() {
                        Some(tick) => tick.tick().await,
                        None => pending().await,
                    }
                }, if control_tick.is_some() => {
                    let _transmission = eef.lock_transmission().await;
                    match eef.realtime_control_frames() {
                        Ok(Some(frames)) if !frames.is_empty() => {
                            if let Err(err) = worker.send_frames(CanTxPriority::Control, frames).await {
                                warn!(error = %err, "failed to send EEF realtime control frames");
                                break;
                            }
                        }
                        Ok(_) => {}
                        Err(err) => warn!(error = %err, "failed to build EEF realtime control frames"),
                    }
                }
                else => break,
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::{EefRuntime, EefRuntimeError, EefRuntimeProfile};
    use crate::eef::{EefState, G2CommandMode, SingleEefCommand};
    use crate::model::MountedEefType;
    use std::sync::Arc;
    use std::time::Duration;

    #[test]
    fn generic_profile_accepts_any_mounted_eef() {
        let runtime = EefRuntime::new(MountedEefType::Other("custom".to_owned()));
        assert!(runtime.validate_profile(EefRuntimeProfile::Generic).is_ok());
    }

    #[test]
    fn profile_validation_rejects_mismatched_eef() {
        let runtime = EefRuntime::new(MountedEefType::G2);
        let error = runtime
            .validate_profile(EefRuntimeProfile::E2)
            .expect_err("G2 runtime should reject the E2 profile");

        match error {
            EefRuntimeError::IncompatibleProfile { profile, mounted } => {
                assert_eq!(profile, "e2");
                assert_eq!(mounted, "G2");
            }
            other => panic!("unexpected error: {other:?}"),
        }
    }

    #[test]
    fn unsupported_command_reports_mounted_eef() {
        let runtime = EefRuntime::new(MountedEefType::G2);
        let error = runtime
            .build_e2_command(&SingleEefCommand::default())
            .expect_err("G2 runtime should reject E2 commands");

        match error {
            EefRuntimeError::UnsupportedCommand { command, mounted } => {
                assert_eq!(command, "E2");
                assert_eq!(mounted, "G2");
            }
            other => panic!("unexpected error: {other:?}"),
        }
    }

    #[test]
    fn unsupported_eef_has_no_feedback_stream() {
        let runtime = EefRuntime::new(MountedEefType::None);
        assert!(runtime.subscribe_feedback().is_none());
        assert!(runtime.latest_feedback().is_none());
    }

    #[test]
    fn e2_feedback_pump_only_runs_when_enabled() {
        let runtime = EefRuntime::new(MountedEefType::E2B);

        assert_eq!(
            runtime.feedback_pump_interval(),
            Some(Duration::from_millis(20))
        );
        assert!(
            runtime
                .feedback_pump_frames()
                .expect("feedback pump should not fail")
                .is_none()
        );

        runtime
            .set_state(EefState::Enabled)
            .expect("state transition should succeed");
        let frames = runtime
            .feedback_pump_frames()
            .expect("feedback pump frames should build")
            .expect("enabled E2 should emit poll frames");
        assert_eq!(frames.len(), 1);
    }

    #[test]
    fn profile_validation_accepts_gt() {
        let runtime = EefRuntime::new(MountedEefType::Gt);
        assert!(runtime.validate_profile(EefRuntimeProfile::Gt).is_ok());

        let g2_runtime = EefRuntime::new(MountedEefType::G2);
        let error = g2_runtime
            .validate_profile(EefRuntimeProfile::Gt)
            .expect_err("G2 runtime should reject the GT profile");
        match error {
            EefRuntimeError::IncompatibleProfile { profile, mounted } => {
                assert_eq!(profile, "gt");
                assert_eq!(mounted, "G2");
            }
            other => panic!("unexpected error: {other:?}"),
        }
    }

    #[test]
    fn gt_runtime_uses_motor_id_9_by_default() {
        let runtime = EefRuntime::new(MountedEefType::Gt);
        assert_eq!(super::default_motor_id_for_eef(runtime.mounted_eef()), 9);
        assert_eq!(super::eef_motor_id_for(&MountedEefType::Gt), Some(9));
        assert_eq!(super::eef_motor_id_for(&MountedEefType::E2B), Some(7));
        assert_eq!(super::eef_motor_id_for(&MountedEefType::G2), Some(7));
        assert_eq!(super::eef_motor_id_for(&MountedEefType::None), None);
    }

    #[test]
    fn gt_runtime_realtime_control_at_4ms() {
        let runtime = EefRuntime::new(MountedEefType::Gt);
        assert_eq!(
            runtime.realtime_control_interval(),
            Some(Duration::from_millis(4))
        );
        assert_eq!(runtime.feedback_pump_interval(), None);
    }

    #[test]
    fn gt_runtime_dispatches_set_state_and_target() {
        let runtime = EefRuntime::new(MountedEefType::Gt);
        let frames = runtime
            .set_state(EefState::Enabled)
            .expect("GT runtime should accept enable state");
        assert!(frames.is_empty());

        runtime
            .submit_gt_mit_target(&SingleEefCommand {
                position: 0.04,
                velocity: 0.0,
                effort: 0.0,
                mit_kp: 1.0,
                mit_kd: 0.01,
                current_threshold: 0.0,
            })
            .expect("GT target should be accepted");

        let frames = runtime
            .realtime_control_frames()
            .expect("control frames should build")
            .expect("enabled GT should emit control frames");
        assert_eq!(frames.len(), 1);
    }

    #[test]
    fn gt_command_rejected_by_g2_runtime() {
        let runtime = EefRuntime::new(MountedEefType::G2);
        let error = runtime
            .submit_gt_mit_target(&SingleEefCommand::default())
            .expect_err("G2 runtime should reject GT MIT commands");

        match error {
            EefRuntimeError::UnsupportedCommand { command, mounted } => {
                assert_eq!(command, "GT MIT");
                assert_eq!(mounted, "G2");
            }
            other => panic!("unexpected error: {other:?}"),
        }
    }

    #[test]
    fn g2_runtime_configures_mode_and_pvt_params_before_activation() {
        let runtime = EefRuntime::new(MountedEefType::G2);
        runtime
            .set_g2_command_mode(G2CommandMode::Pvt, 12.34, 5.130_597)
            .expect("G2 configuration should succeed");

        let activation = runtime
            .set_state(EefState::Enabled)
            .expect("G2 runtime should activate");
        assert_eq!(activation.last().expect("mode frame").payload()[4], 0x04);
        runtime.complete_state_transition();

        runtime
            .submit_g2_target(&SingleEefCommand {
                position: 0.04,
                ..SingleEefCommand::default()
            })
            .expect("G2 target should be accepted");
        let frame = runtime
            .realtime_control_frames()
            .expect("control frames should build")
            .expect("enabled G2 should emit control frames")
            .remove(0);
        assert_eq!(frame.can_id, 0x307);
        assert_eq!(u16::from_le_bytes([frame.data[4], frame.data[5]]), 1_234);
        assert_eq!(u16::from_le_bytes([frame.data[6], frame.data[7]]), 5_000);
    }

    #[test]
    fn g2_explicit_command_apis_reject_configured_mode_mismatch() {
        let runtime = EefRuntime::new(MountedEefType::G2);
        runtime
            .set_g2_command_mode(G2CommandMode::Pvt, 10.0, 3.0)
            .expect("disabled G2 should accept PVT configuration");
        runtime
            .set_state(EefState::Enabled)
            .expect("G2 runtime should activate");

        runtime
            .submit_g2_mit_target(&SingleEefCommand::default())
            .expect_err("explicit MIT target must reject configured PVT mode");
        runtime
            .submit_g2_pvt_target(&SingleEefCommand::default())
            .expect("explicit PVT target should match configured mode");
    }

    #[tokio::test]
    async fn eef_transmission_lock_serializes_build_and_enqueue_sequences() {
        let runtime = Arc::new(EefRuntime::new(MountedEefType::G2));
        let first = runtime.lock_transmission().await;
        let (acquired_tx, mut acquired_rx) = tokio::sync::oneshot::channel();
        let contender = Arc::clone(&runtime);
        let task = tokio::spawn(async move {
            let _second = contender.lock_transmission().await;
            let _ = acquired_tx.send(());
        });

        assert!(
            tokio::time::timeout(Duration::from_millis(10), &mut acquired_rx)
                .await
                .is_err(),
            "second transmission sequence must wait for the first"
        );
        drop(first);
        tokio::time::timeout(Duration::from_secs(1), &mut acquired_rx)
            .await
            .expect("second transmission sequence should acquire after release")
            .expect("lock contender should report acquisition");
        task.await.expect("lock contender task should finish");
    }
}
