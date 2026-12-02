use serde::{Deserialize, Serialize};
use thiserror::Error;

const GRAVITY_ACCELERATION_MPS2: f64 = 9.81;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub translation: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

impl Pose {
    pub fn from_components(
        translation: [f64; 3],
        rotation_xyzw: [f64; 4],
    ) -> Result<Self, ModelError> {
        let norm = rotation_xyzw
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        if norm <= f64::EPSILON {
            return Err(ModelError::InvalidQuaternion);
        }

        Ok(Self {
            translation,
            rotation_xyzw: [
                rotation_xyzw[0] / norm,
                rotation_xyzw[1] / norm,
                rotation_xyzw[2] / norm,
                rotation_xyzw[3] / norm,
            ],
        })
    }

    pub fn from_slice(values: &[f64]) -> Result<Self, ModelError> {
        if values.len() != 7 {
            return Err(ModelError::InvalidPoseVectorLength(values.len()));
        }

        Self::from_components(
            [values[0], values[1], values[2]],
            [values[3], values[4], values[5], values[6]],
        )
    }

    pub fn as_vec(&self) -> Vec<f64> {
        vec![
            self.translation[0],
            self.translation[1],
            self.translation[2],
            self.rotation_xyzw[0],
            self.rotation_xyzw[1],
            self.rotation_xyzw[2],
            self.rotation_xyzw[3],
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GravityDirection {
    unit_vector: [f64; 3],
}

impl GravityDirection {
    pub fn new(direction: [f64; 3]) -> Result<Self, ModelError> {
        if let Some((index, _)) = direction
            .iter()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(ModelError::InvalidGravityDirectionNonFinite {
                index,
                value: direction[index],
            });
        }

        let norm = direction
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        if norm <= f64::EPSILON {
            return Err(ModelError::InvalidGravityDirectionZero);
        }

        Ok(Self {
            unit_vector: [
                direction[0] / norm,
                direction[1] / norm,
                direction[2] / norm,
            ],
        })
    }

    pub fn from_slice(values: &[f64]) -> Result<Self, ModelError> {
        if values.len() != 3 {
            return Err(ModelError::InvalidGravityDirectionLength(values.len()));
        }
        Self::new([values[0], values[1], values[2]])
    }

    pub fn as_unit_vector(self) -> [f64; 3] {
        self.unit_vector
    }

    pub fn as_acceleration(self) -> [f64; 3] {
        [
            self.unit_vector[0] * GRAVITY_ACCELERATION_MPS2,
            self.unit_vector[1] * GRAVITY_ACCELERATION_MPS2,
            self.unit_vector[2] * GRAVITY_ACCELERATION_MPS2,
        ]
    }
}

impl Default for GravityDirection {
    fn default() -> Self {
        Self {
            unit_vector: [0.0, 0.0, -1.0],
        }
    }
}

impl TryFrom<[f64; 3]> for GravityDirection {
    type Error = ModelError;

    fn try_from(direction: [f64; 3]) -> Result<Self, Self::Error> {
        Self::new(direction)
    }
}

#[derive(Debug, Error)]
pub enum ModelError {
    #[error("invalid pose vector length {0}, expected 7")]
    InvalidPoseVectorLength(usize),
    #[error("pose quaternion must be non-zero")]
    InvalidQuaternion,
    #[error("vector length mismatch for {label}: expected {expected}, got {got}")]
    VectorLengthMismatch {
        label: &'static str,
        expected: usize,
        got: usize,
    },
    #[error("missing bundled URDF for `{0}`")]
    MissingBundledUrdf(String),
    #[error("unsupported model backend `{0}`")]
    UnsupportedBackend(String),
    #[error("invalid gravity direction length {0}, expected 3")]
    InvalidGravityDirectionLength(usize),
    #[error("gravity direction component {index} must be finite, got {value}")]
    InvalidGravityDirectionNonFinite { index: usize, value: f64 },
    #[error("gravity direction must be non-zero")]
    InvalidGravityDirectionZero,
    #[error("model backend failure: {0}")]
    Backend(String),
}

pub trait KinematicsDynamicsBackend: Send + Sync {
    fn backend_name(&self) -> &'static str;
    fn dof(&self) -> usize;
    fn forward_kinematics(&self, joints: &[f64]) -> Result<Pose, ModelError>;
    fn inverse_kinematics(
        &self,
        target: &Pose,
        seed: Option<&[f64]>,
    ) -> Result<Vec<f64>, ModelError>;
    /// Enumerate all in-limit inverse-kinematics branch candidates for
    /// `target`. The default implementation returns at most the single ranked
    /// solution from [`Self::inverse_kinematics`] (suitable for numeric
    /// backends that expose only one solution); closed-form backends override
    /// this to return every branch so a global trajectory search can choose a
    /// branch-consistent path. An empty result means the pose has no in-limit
    /// solution. `force_calculate` mirrors the analytical backend's clamping
    /// behaviour for unreachable targets and is ignored by the default.
    fn inverse_kinematics_candidates(
        &self,
        target: &Pose,
        force_calculate: bool,
    ) -> Result<Vec<Vec<f64>>, ModelError> {
        let _ = force_calculate;
        match self.inverse_kinematics(target, None) {
            Ok(solution) => Ok(vec![solution]),
            Err(_) => Ok(Vec::new()),
        }
    }
    /// Distance from `joints` to the nearest kinematic singularity. Larger is
    /// safer; `0` means at a singularity. The scale is backend-specific
    /// (closed-form geometric margin for the analytical backend, smallest
    /// Jacobian singular value for the Pinocchio backend), so values are only
    /// comparable within a single backend.
    fn singularity_proximity(&self, joints: &[f64]) -> Result<f64, ModelError> {
        let _ = joints;
        Ok(f64::INFINITY)
    }
    /// Minimum normalized joint-limit margin across all joints, in `[0, 1]`
    /// (`1` = mid-range, `0` = at a limit; negative when outside the limits).
    fn joint_limit_proximity(&self, joints: &[f64]) -> Result<f64, ModelError> {
        let _ = joints;
        Ok(1.0)
    }
    fn forward_dynamics(
        &self,
        joints: &[f64],
        vel: &[f64],
        torque: &[f64],
    ) -> Result<Vec<f64>, ModelError>;
    fn inverse_dynamics(
        &self,
        joints: &[f64],
        vel: &[f64],
        acc: &[f64],
    ) -> Result<Vec<f64>, ModelError>;
}
