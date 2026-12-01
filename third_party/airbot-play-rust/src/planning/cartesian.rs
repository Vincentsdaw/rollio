//! Cartesian path densification: turn the sparse timed waypoints into a dense
//! grid of `(time, pose)` samples by linearly interpolating position and
//! spherically interpolating orientation, generalising the prototype in
//! `examples/replay_open_door.rs`. The dense grid is what the trellis search
//! runs on, so its granularity bounds how finely joint-limit / branch
//! feasibility is checked along the line.

use nalgebra::{Quaternion, UnitQuaternion};

use crate::model::Pose;

use super::io::Waypoint;

/// One densified pose on the path.
#[derive(Clone, Debug)]
pub struct DensePose {
    /// Advisory time (seconds) from the start of the trajectory.
    pub time: f64,
    pub pose: Pose,
    /// `Some(i)` when this dense sample coincides with input waypoint `i`.
    pub waypoint_index: Option<usize>,
}

/// Build a `UnitQuaternion` from an `[x, y, z, w]` array.
pub(crate) fn unit_quat(q: [f64; 4]) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(q[3], q[0], q[1], q[2]))
}

/// Interpolate between two `[x, y, z, qx, qy, qz, qw]` poses at parameter
/// `u ∈ [0, 1]` (lerp position, slerp orientation).
pub(crate) fn pose_lerp(a: &[f64; 7], b: &[f64; 7], u: f64) -> Pose {
    let pos = [
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + (b[2] - a[2]) * u,
    ];
    let qa = unit_quat([a[3], a[4], a[5], a[6]]);
    let qb = unit_quat([b[3], b[4], b[5], b[6]]);
    let q = qa.try_slerp(&qb, u, 1e-6).unwrap_or(qa);
    let qi = q.into_inner();
    // `qi` is already unit-norm; `from_components` re-normalizes defensively.
    Pose::from_components(pos, [qi.i, qi.j, qi.k, qi.w]).expect("interpolated pose is valid")
}

/// Densify the waypoint path. Each segment `[i, i+1]` is split into
/// `max(1, round(Δt / cartesian_sample_dt))` steps; the final sample of each
/// segment is tagged as waypoint `i + 1`, and the very first sample is tagged
/// as waypoint `0`.
pub fn densify(waypoints: &[Waypoint], cartesian_sample_dt: f64) -> Vec<DensePose> {
    let mut dense = Vec::new();
    if waypoints.is_empty() {
        return dense;
    }

    dense.push(DensePose {
        time: waypoints[0].time_from_start,
        pose: pose_lerp(&waypoints[0].pose, &waypoints[0].pose, 0.0),
        waypoint_index: Some(0),
    });

    for index in 0..waypoints.len() - 1 {
        let start = &waypoints[index];
        let end = &waypoints[index + 1];
        let dt = (end.time_from_start - start.time_from_start).max(0.0);
        let steps = ((dt / cartesian_sample_dt).round() as usize).max(1);
        for step in 1..=steps {
            let u = step as f64 / steps as f64;
            let time = start.time_from_start + u * dt;
            let pose = pose_lerp(&start.pose, &end.pose, u);
            let waypoint_index = if step == steps { Some(index + 1) } else { None };
            dense.push(DensePose {
                time,
                pose,
                waypoint_index,
            });
        }
    }

    dense
}

/// Dense-pose indices that coincide with each input waypoint, in waypoint
/// order. `result[k]` is the dense index of waypoint `k`.
pub fn waypoint_dense_indices(dense: &[DensePose]) -> Vec<usize> {
    let mut indices = Vec::new();
    for (dense_index, sample) in dense.iter().enumerate() {
        if let Some(waypoint_index) = sample.waypoint_index {
            debug_assert_eq!(waypoint_index, indices.len());
            indices.push(dense_index);
        }
    }
    indices
}
