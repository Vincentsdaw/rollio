use super::{
    EefRuntime, EefRuntimeProfile, EefState, SingleEefCommand, SingleEefFeedback,
    default_motor_id_for_eef, spawn_eef_runtime_task,
};
use crate::arm::PlayArm;
use crate::can::router::CanFrameRouter;
use crate::can::worker::{CanTxPriority, CanWorker, CanWorkerBackend, CanWorkerConfig};
use crate::client::{AccessMode, ClientError, ConnectedRobotInfo};
use crate::model::{ModelBackendKind, ModelError, MountedEefType};
use crate::warning_bus::WarningBus;
use crate::warnings::WarningEvent;
use std::sync::{Arc, Mutex};
use tokio::sync::broadcast;
use tokio::task::JoinHandle;
use tracing::warn;

fn runtime_mounted_eef_for_profile(
    reported: &MountedEefType,
    eef_profile: EefRuntimeProfile,
    force_eef_profile: bool,
) -> MountedEefType {
    if force_eef_profile {
        match eef_profile {
            EefRuntimeProfile::E2 => MountedEefType::E2B,
            EefRuntimeProfile::G2 => MountedEefType::G2,
            EefRuntimeProfile::Gt => MountedEefType::Gt,
            EefRuntimeProfile::Generic => reported.clone(),
        }
    } else {
        reported.clone()
    }
}

pub struct EefClient {
    info: ConnectedRobotInfo,
    worker: Arc<CanWorker>,
    frame_router: Arc<CanFrameRouter>,
    eef: Arc<EefRuntime>,
    warning_bus: WarningBus,
    runtime_task: Mutex<Option<JoinHandle<()>>>,
}

impl EefClient {
    pub async fn connect_readonly_with_backends(
        interface: impl Into<String>,
        can_backend: CanWorkerBackend,
        model_backend: ModelBackendKind,
        eef_profile: EefRuntimeProfile,
        force_eef_profile: bool,
        eef_motor_id: Option<u16>,
    ) -> Result<Self, ClientError> {
        Self::connect_with_backends(
            interface,
            AccessMode::Readonly,
            can_backend,
            model_backend,
            eef_profile,
            force_eef_profile,
            eef_motor_id,
        )
        .await
    }

    pub async fn connect_control_with_backends(
        interface: impl Into<String>,
        can_backend: CanWorkerBackend,
        model_backend: ModelBackendKind,
        eef_profile: EefRuntimeProfile,
        force_eef_profile: bool,
        eef_motor_id: Option<u16>,
    ) -> Result<Self, ClientError> {
        Self::connect_with_backends(
            interface,
            AccessMode::Control,
            can_backend,
            model_backend,
            eef_profile,
            force_eef_profile,
            eef_motor_id,
        )
        .await
    }

    async fn connect_with_backends(
        interface: impl Into<String>,
        access_mode: AccessMode,
        can_backend: CanWorkerBackend,
        model_backend: ModelBackendKind,
        eef_profile: EefRuntimeProfile,
        force_eef_profile: bool,
        eef_motor_id: Option<u16>,
    ) -> Result<Self, ClientError> {
        let interface = interface.into();
        let worker = CanWorker::open(CanWorkerConfig {
            interface: interface.clone(),
            backend: can_backend,
            ..CanWorkerConfig::default()
        })?;
        let bootstrap = PlayArm::bootstrap(worker.as_ref()).await?;
        let reported_mounted_eef = bootstrap.mounted_eef.clone();
        let mounted_eef =
            runtime_mounted_eef_for_profile(&reported_mounted_eef, eef_profile, force_eef_profile);
        if force_eef_profile && mounted_eef != reported_mounted_eef {
            warn!(
                reported = %reported_mounted_eef.as_label(),
                runtime_as = %mounted_eef.as_label(),
                "forcing end-effector runtime to match CLI profile despite robot report"
            );
        }
        let default_motor_id = default_motor_id_for_eef(&mounted_eef);
        let motor_id = eef_motor_id.unwrap_or(default_motor_id);
        if let Some(override_id) = eef_motor_id
            && override_id != default_motor_id
        {
            warn!(
                mounted_eef = %mounted_eef.as_label(),
                default = default_motor_id,
                requested = override_id,
                "using overridden EEF motor id instead of the per-EEF default"
            );
        }
        let eef = Arc::new(EefRuntime::with_motor_id(mounted_eef.clone(), motor_id));
        eef.validate_profile(eef_profile)?;

        let warning_bus = WarningBus::default();
        let (frame_router, routes) = CanFrameRouter::new(
            Arc::clone(&worker),
            std::iter::empty::<u16>(),
            Some(motor_id),
        );
        frame_router
            .start()
            .map_err(|err| ClientError::Model(ModelError::Backend(err.to_string())))?;
        let runtime_task =
            spawn_eef_runtime_task(routes.eef_rx, Arc::clone(&eef), Arc::clone(&worker));

        Ok(Self {
            info: ConnectedRobotInfo {
                interface,
                access_mode,
                mounted_eef,
                model_backend,
                gravity_coefficients: bootstrap.gravity_coefficients,
            },
            worker,
            frame_router,
            eef,
            warning_bus,
            runtime_task: Mutex::new(Some(runtime_task)),
        })
    }

    pub fn info(&self) -> &ConnectedRobotInfo {
        &self.info
    }

    pub fn subscribe_warnings(&self) -> broadcast::Receiver<WarningEvent> {
        self.warning_bus.subscribe()
    }

    pub fn subscribe_eef_feedback(&self) -> Option<broadcast::Receiver<SingleEefFeedback>> {
        self.eef.subscribe_feedback()
    }

    pub async fn set_eef_state(&self, state: EefState) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        let frames = self.eef.set_state(state)?;
        if !frames.is_empty() {
            self.worker
                .send_frames(CanTxPriority::Control, frames)
                .await?;
        }
        self.eef.complete_state_transition();
        Ok(())
    }

    pub async fn submit_e2_command(&self, command: &SingleEefCommand) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        let frames = self.eef.build_e2_command(command)?;
        if !frames.is_empty() {
            self.worker
                .send_frames(CanTxPriority::Control, frames)
                .await?;
        }
        Ok(())
    }

    pub async fn submit_g2_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        self.eef.submit_g2_target(command)?;
        Ok(())
    }

    pub async fn submit_g2_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        self.eef.submit_g2_mit_target(command)?;
        Ok(())
    }

    pub async fn set_g2_command_mode(
        &self,
        mode: super::G2CommandMode,
        velocity: f64,
        current_threshold: f64,
    ) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        self.eef
            .set_g2_command_mode(mode, velocity, current_threshold)?;
        Ok(())
    }

    pub async fn submit_gt_mit_command(
        &self,
        command: &SingleEefCommand,
    ) -> Result<(), ClientError> {
        self.require_control()?;
        let _transmission = self.eef.lock_transmission().await;
        self.eef.submit_gt_mit_target(command)?;
        Ok(())
    }

    pub async fn shutdown_gracefully(&self) -> Result<(), ClientError> {
        self.frame_router.stop();
        if let Some(task) = self
            .runtime_task
            .lock()
            .expect("EEF runtime task lock poisoned")
            .take()
        {
            task.abort();
        }

        let _transmission = self.eef.lock_transmission().await;
        let frames = self.eef.shutdown_frames()?;
        if !frames.is_empty() {
            self.worker
                .send_frames(CanTxPriority::Control, frames)
                .await?;
        }
        self.eef.complete_state_transition();
        self.worker.shutdown().await;
        Ok(())
    }

    pub fn shutdown(&self) {
        self.frame_router.stop();
        if let Some(task) = self
            .runtime_task
            .lock()
            .expect("EEF runtime task lock poisoned")
            .take()
        {
            task.abort();
        }
    }

    fn require_control(&self) -> Result<(), ClientError> {
        match self.info.access_mode {
            AccessMode::Readonly => Err(ClientError::PermissionDenied),
            AccessMode::Control => Ok(()),
        }
    }
}

impl Drop for EefClient {
    fn drop(&mut self) {
        self.frame_router.stop();
        if let Some(task) = self
            .runtime_task
            .get_mut()
            .expect("EEF runtime task lock poisoned")
            .take()
        {
            task.abort();
        }
    }
}
