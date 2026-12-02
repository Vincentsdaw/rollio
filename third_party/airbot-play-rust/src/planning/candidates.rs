//! Per dense-pose inverse-kinematics candidate enumeration. For every dense
//! pose we enumerate all in-limit IK branch candidates; at waypoints with a
//! pose `tolerance` we additionally sample tolerance poses and union their
//! candidates, widening the search's room to avoid flips without changing task
//! intent. A dense pose with zero candidates is recorded so the search can
//! treat it as a non-trackable point (and, at a waypoint, a hard
//! infeasibility).

use nalgebra::{UnitQuaternion, Vector3};

use crate::model::{KinematicsDynamicsBackend, Pose};

use super::cartesian::{DensePose, unit_quat};
use super::io::{DOF, Tolerance, Waypoint};

/// Weight on the singularity penalty in a candidate's node cost.
const SINGULARITY_WEIGHT: f64 = 0.02;
/// Weight on the joint-limit penalty in a candidate's node cost.
const LIMIT_WEIGHT: f64 = 0.1;

/// A single IK branch candidate at a dense pose.
#[derive(Clone, Debug)]
pub struct Candidate {
    pub joints: [f64; DOF],
    /// Soft node cost (prefers interior, away-from-singularity branches).
    pub node_penalty: f64,
    pub singularity_proximity: f64,
    pub joint_limit_proximity: f64,
}

/// Candidate lists for every dense pose, index-aligned with the dense grid.
pub type DenseCandidates = Vec<Vec<Candidate>>;

fn node_penalty(singularity_proximity: f64, joint_limit_proximity: f64) -> f64 {
    let singularity_penalty = 1.0 / (1.0 + singularity_proximity.max(0.0));
    let limit_penalty = (1.0 - joint_limit_proximity).clamp(0.0, 1.0);
    SINGULARITY_WEIGHT * singularity_penalty + LIMIT_WEIGHT * limit_penalty
}

fn to_array(joints: &[f64]) -> Option<[f64; DOF]> {
    if joints.len() != DOF {
        return None;
    }
    let mut array = [0.0; DOF];
    array.copy_from_slice(joints);
    Some(array)
}

/// Sample poses spanning a waypoint's pose tolerance (always includes the base
/// pose). Free-axis rotation is the dominant lever; orientation / position
/// slacks add small principal-axis wiggle room.
fn tolerance_poses(base: &[f64; 7], tolerance: &Tolerance) -> Vec<[f64; 7]> {
    let mut poses = vec![*base];
    let base_quat = unit_quat([base[3], base[4], base[5], base[6]]);

    let push_quat = |quat: UnitQuaternion<f64>, poses: &mut Vec<[f64; 7]>| {
        let q = quat.into_inner();
        poses.push([base[0], base[1], base[2], q.i, q.j, q.k, q.w]);
    };

    // Free-axis rotation (axis expressed in the end-effector frame).
    if let Some(axis) = tolerance.free_axis
        && tolerance.free_axis_range > 0.0
        && tolerance.tol_step > 0.0
    {
        let axis_vec = Vector3::new(axis[0], axis[1], axis[2]);
        if let Some(unit_axis) = nalgebra::Unit::try_new(axis_vec, 1e-9) {
            let steps = (tolerance.free_axis_range / tolerance.tol_step).floor() as i64;
            for step in -steps..=steps {
                if step == 0 {
                    continue;
                }
                let angle = step as f64 * tolerance.tol_step;
                let rotation = UnitQuaternion::from_axis_angle(&unit_axis, angle);
                push_quat(base_quat * rotation, &mut poses);
            }
        }
    }

    // Orientation slack about each principal axis of the end-effector frame.
    if tolerance.orientation_slack > 0.0 {
        for axis in [Vector3::x_axis(), Vector3::y_axis(), Vector3::z_axis()] {
            for sign in [1.0, -1.0] {
                let rotation =
                    UnitQuaternion::from_axis_angle(&axis, sign * tolerance.orientation_slack);
                push_quat(base_quat * rotation, &mut poses);
            }
        }
    }

    // Position slack along each base-frame axis.
    if tolerance.position_slack > 0.0 {
        for axis in 0..3 {
            for sign in [1.0, -1.0] {
                let mut pose = *base;
                pose[axis] += sign * tolerance.position_slack;
                poses.push(pose);
            }
        }
    }

    poses
}

fn collect_for_pose(
    backend: &dyn KinematicsDynamicsBackend,
    pose: &Pose,
    sink: &mut Vec<Candidate>,
) {
    let branches = backend
        .inverse_kinematics_candidates(pose, false)
        .unwrap_or_default();
    for branch in branches {
        let Some(joints) = to_array(&branch) else {
            continue;
        };
        // Skip near-duplicates already collected (tolerance unions overlap).
        let duplicate = sink.iter().any(|existing| {
            existing
                .joints
                .iter()
                .zip(joints.iter())
                .all(|(a, b)| (a - b).abs() <= 1e-6)
        });
        if duplicate {
            continue;
        }
        let singularity_proximity = backend.singularity_proximity(&joints).unwrap_or(0.0);
        let joint_limit_proximity = backend.joint_limit_proximity(&joints).unwrap_or(0.0);
        sink.push(Candidate {
            joints,
            node_penalty: node_penalty(singularity_proximity, joint_limit_proximity),
            singularity_proximity,
            joint_limit_proximity,
        });
    }
}

/// Enumerate IK candidates for every dense pose, unioning tolerance-sampled
/// candidates at waypoints that declare a tolerance.
pub fn enumerate(
    backend: &dyn KinematicsDynamicsBackend,
    dense: &[DensePose],
    waypoints: &[Waypoint],
) -> DenseCandidates {
    dense
        .iter()
        .map(|sample| {
            let mut candidates = Vec::new();
            collect_for_pose(backend, &sample.pose, &mut candidates);

            if let Some(waypoint_index) = sample.waypoint_index
                && let Some(tolerance) = waypoints
                    .get(waypoint_index)
                    .and_then(|waypoint| waypoint.tolerance.as_ref())
            {
                let base = &waypoints[waypoint_index].pose;
                for tol_pose in tolerance_poses(base, tolerance) {
                    if let Ok(pose) = Pose::from_slice(&tol_pose) {
                        collect_for_pose(backend, &pose, &mut candidates);
                    }
                }
            }

            candidates
        })
        .collect()
}
