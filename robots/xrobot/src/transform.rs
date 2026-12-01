use nalgebra::{Matrix3, Quaternion, Rotation3, UnitQuaternion, Vector3};
use thiserror::Error;

/// Official XRoboToolkit Sample basis (`R_HEADSET_TO_WORLD`).
pub const XR_ROBOTICS_HEADSET_TO_WORLD: [f64; 9] = [
    0.0, 0.0, -1.0, // world x = -XR z
    -1.0, 0.0, 0.0, // world y = -XR x
    0.0, 1.0, 0.0, // world z = XR y
];

#[derive(Debug, Error, PartialEq)]
pub enum TransformError {
    #[error("basis matrix values must be finite")]
    NonFiniteBasis,
    #[error("basis matrix must be orthonormal with determinant +1")]
    InvalidBasis,
    #[error("pose values must be finite and quaternion norm must be nonzero")]
    InvalidPose,
}

#[derive(Debug, Clone, Copy)]
pub struct PoseBasis {
    matrix: Matrix3<f64>,
}

impl PoseBasis {
    pub fn new(row_major: [f64; 9]) -> Result<Self, TransformError> {
        if row_major.iter().any(|value| !value.is_finite()) {
            return Err(TransformError::NonFiniteBasis);
        }
        let matrix = Matrix3::from_row_slice(&row_major);
        let orthogonality = matrix.transpose() * matrix - Matrix3::identity();
        if orthogonality.norm() > 1e-9 || (matrix.determinant() - 1.0).abs() > 1e-9 {
            return Err(TransformError::InvalidBasis);
        }
        Ok(Self { matrix })
    }

    /// Change pose coordinates into the configured right-handed Rollio basis.
    pub fn apply(&self, pose: [f64; 7]) -> Result<[f64; 7], TransformError> {
        if pose.iter().any(|value| !value.is_finite()) {
            return Err(TransformError::InvalidPose);
        }
        let quaternion = Quaternion::new(pose[6], pose[3], pose[4], pose[5]);
        if quaternion.norm() < 1e-9 {
            return Err(TransformError::InvalidPose);
        }
        let source = UnitQuaternion::new_normalize(quaternion);
        let source_rotation = source.to_rotation_matrix();
        let transformed_matrix = self.matrix * source_rotation.matrix() * self.matrix.transpose();
        let transformed_rotation = Rotation3::from_matrix_unchecked(transformed_matrix);
        let transformed = UnitQuaternion::from_rotation_matrix(&transformed_rotation);
        let position = self.matrix * Vector3::new(pose[0], pose[1], pose[2]);
        let quaternion = transformed.quaternion();
        Ok([
            position.x,
            position.y,
            position.z,
            quaternion.i,
            quaternion.j,
            quaternion.k,
            quaternion.w,
        ])
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    #[test]
    fn identity_preserves_pose() {
        let pose = [0.1, -0.2, 0.3, 0.0, 0.0, 0.0, 1.0];
        let output = PoseBasis::new([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
            .unwrap()
            .apply(pose)
            .unwrap();
        for (actual, expected) in output.into_iter().zip(pose) {
            assert_relative_eq!(actual, expected, epsilon = 1e-12);
        }
    }

    #[test]
    fn official_sample_basis_rotates_position() {
        let basis = PoseBasis::new(XR_ROBOTICS_HEADSET_TO_WORLD).unwrap();
        let output = basis.apply([1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]).unwrap();
        assert_eq!(&output[..3], &[-3.0, -1.0, 2.0]);
    }

    #[test]
    fn official_sample_basis_conjugates_rotation_axes() {
        let basis = PoseBasis::new(XR_ROBOTICS_HEADSET_TO_WORLD).unwrap();
        let half_angle = 0.35_f64;
        let sine = half_angle.sin();
        let cosine = half_angle.cos();

        // B R B^T maps XR +X/+Y/+Z rotations onto world -Y/+Z/-X.
        let cases = [
            ([sine, 0.0, 0.0, cosine], [0.0, -sine, 0.0, cosine]),
            ([0.0, sine, 0.0, cosine], [0.0, 0.0, sine, cosine]),
            ([0.0, 0.0, sine, cosine], [-sine, 0.0, 0.0, cosine]),
        ];
        for (source_quat, expected_quat) in cases {
            let output = basis
                .apply([
                    0.0,
                    0.0,
                    0.0,
                    source_quat[0],
                    source_quat[1],
                    source_quat[2],
                    source_quat[3],
                ])
                .unwrap();
            let dot = output[3..]
                .iter()
                .zip(expected_quat)
                .map(|(actual, expected)| actual * expected)
                .sum::<f64>()
                .abs();
            assert_relative_eq!(dot, 1.0, epsilon = 1e-12);
        }
    }

    #[test]
    fn reflection_is_rejected() {
        assert!(matches!(
            PoseBasis::new([-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
            Err(TransformError::InvalidBasis)
        ));
    }
}
