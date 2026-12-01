use std::sync::Mutex;

use cxx::UniquePtr;
use nalgebra::DMatrix;

use super::backend::{GravityDirection, KinematicsDynamicsBackend, ModelError, Pose};
use super::pinocchio_ffi::ffi;
use super::urdf::MountedEefType;

pub struct PinocchioBackend {
    call_lock: Mutex<()>,
    inner: UniquePtr<ffi::PinocchioModel>,
    /// Joint position limits cached from the URDF model at load time, stored
    /// as `[lowers.., uppers..]` (each `dof` long).
    joint_limits: Vec<f64>,
}

// SAFETY: the underlying Pinocchio model is only accessed behind `call_lock`, which
// serializes FFI calls and avoids concurrent mutable access to the native `Data`.
unsafe impl Send for PinocchioBackend {}
unsafe impl Sync for PinocchioBackend {}

impl PinocchioBackend {
    pub fn load_from_urdf_xml(
        mounted_eef: MountedEefType,
        urdf_xml: impl AsRef<str>,
        frame_name: impl AsRef<str>,
    ) -> Result<Self, ModelError> {
        Self::load_from_urdf_xml_with_gravity(
            mounted_eef,
            urdf_xml,
            frame_name,
            GravityDirection::default(),
        )
    }

    pub fn load_from_urdf_xml_with_gravity(
        _mounted_eef: MountedEefType,
        urdf_xml: impl AsRef<str>,
        frame_name: impl AsRef<str>,
        gravity_direction: GravityDirection,
    ) -> Result<Self, ModelError> {
        let gravity_acceleration = gravity_direction.as_acceleration();
        let inner = ffi::load_model(
            urdf_xml.as_ref(),
            frame_name.as_ref(),
            &gravity_acceleration,
        )
        .map_err(|err| ModelError::Backend(err.to_string()))?;
        let joint_limits = inner
            .as_ref()
            .ok_or_else(|| ModelError::Backend("Pinocchio model handle is null".to_owned()))?
            .joint_limits()
            .as_slice()
            .to_vec();
        Ok(Self {
            call_lock: Mutex::new(()),
            inner,
            joint_limits,
        })
    }

    fn inner_ref(&self) -> Result<&ffi::PinocchioModel, ModelError> {
        self.inner
            .as_ref()
            .ok_or_else(|| ModelError::Backend("Pinocchio model handle is null".to_owned()))
    }

    fn validate_len(&self, label: &'static str, values: &[f64]) -> Result<(), ModelError> {
        let expected = self.dof();
        if values.len() != expected {
            return Err(ModelError::VectorLengthMismatch {
                label,
                expected,
                got: values.len(),
            });
        }
        Ok(())
    }
}

impl KinematicsDynamicsBackend for PinocchioBackend {
    fn backend_name(&self) -> &'static str {
        "pinocchio"
    }

    fn dof(&self) -> usize {
        self.inner
            .as_ref()
            .map(|inner| inner.dof())
            .unwrap_or_default()
    }

    fn forward_kinematics(&self, joints: &[f64]) -> Result<Pose, ModelError> {
        self.validate_len("joint vector", joints)?;
        let _guard = self
            .call_lock
            .lock()
            .map_err(|_| ModelError::Backend("Pinocchio call lock poisoned".to_owned()))?;
        let pose = self
            .inner_ref()?
            .forward_kinematics(joints)
            .map_err(|err| ModelError::Backend(err.to_string()))?;
        Pose::from_slice(&pose)
    }

    fn inverse_kinematics(
        &self,
        target: &Pose,
        seed: Option<&[f64]>,
    ) -> Result<Vec<f64>, ModelError> {
        let seed = match seed {
            Some(values) => {
                self.validate_len("IK seed", values)?;
                values
            }
            None => &[],
        };
        let target_pose = target.as_vec();
        let _guard = self
            .call_lock
            .lock()
            .map_err(|_| ModelError::Backend("Pinocchio call lock poisoned".to_owned()))?;
        self.inner_ref()?
            .inverse_kinematics(&target_pose, seed)
            .map_err(|err| ModelError::Backend(err.to_string()))
    }

    fn singularity_proximity(&self, joints: &[f64]) -> Result<f64, ModelError> {
        self.validate_len("joint vector", joints)?;
        let dof = self.dof();
        let jacobian = {
            let _guard = self
                .call_lock
                .lock()
                .map_err(|_| ModelError::Backend("Pinocchio call lock poisoned".to_owned()))?;
            self.inner_ref()?
                .frame_jacobian(joints)
                .map_err(|err| ModelError::Backend(err.to_string()))?
        };
        if dof == 0 || jacobian.len() != 6 * dof {
            return Err(ModelError::Backend(format!(
                "unexpected Jacobian size {}, expected {}",
                jacobian.len(),
                6 * dof
            )));
        }
        // Smallest singular value of the 6 x dof geometric Jacobian: the
        // worst-case Cartesian-velocity gain, which vanishes at a singularity.
        let matrix = DMatrix::from_row_slice(6, dof, jacobian.as_slice());
        let sigma_min = matrix
            .singular_values()
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        Ok(sigma_min)
    }

    fn joint_limit_proximity(&self, joints: &[f64]) -> Result<f64, ModelError> {
        self.validate_len("joint vector", joints)?;
        let dof = self.dof();
        if self.joint_limits.len() != 2 * dof {
            return Err(ModelError::Backend(
                "Pinocchio joint limits unavailable".to_owned(),
            ));
        }
        let (lowers, uppers) = self.joint_limits.split_at(dof);
        let mut margin = f64::INFINITY;
        for ((&joint, &lower), &upper) in joints.iter().zip(lowers).zip(uppers) {
            let half_range = (upper - lower) / 2.0;
            // Unconstrained (continuous) joints report infinite ranges; treat
            // them as having no limit so they do not dominate the margin.
            if !half_range.is_finite() || half_range <= 0.0 {
                continue;
            }
            let joint_margin = (joint - lower).min(upper - joint) / half_range;
            margin = margin.min(joint_margin);
        }
        // Normalized margin saturates at 1.0 (mid-range); fall back to 1.0 when
        // every joint is unconstrained.
        Ok(margin.min(1.0))
    }

    fn forward_dynamics(
        &self,
        joints: &[f64],
        vel: &[f64],
        torque: &[f64],
    ) -> Result<Vec<f64>, ModelError> {
        self.validate_len("joint vector", joints)?;
        self.validate_len("velocity vector", vel)?;
        self.validate_len("torque vector", torque)?;
        let _guard = self
            .call_lock
            .lock()
            .map_err(|_| ModelError::Backend("Pinocchio call lock poisoned".to_owned()))?;
        self.inner_ref()?
            .forward_dynamics(joints, vel, torque)
            .map_err(|err| ModelError::Backend(err.to_string()))
    }

    fn inverse_dynamics(
        &self,
        joints: &[f64],
        vel: &[f64],
        acc: &[f64],
    ) -> Result<Vec<f64>, ModelError> {
        self.validate_len("joint vector", joints)?;
        self.validate_len("velocity vector", vel)?;
        self.validate_len("acceleration vector", acc)?;
        let _guard = self
            .call_lock
            .lock()
            .map_err(|_| ModelError::Backend("Pinocchio call lock poisoned".to_owned()))?;
        self.inner_ref()?
            .inverse_dynamics(joints, vel, acc)
            .map_err(|err| ModelError::Backend(err.to_string()))
    }
}
