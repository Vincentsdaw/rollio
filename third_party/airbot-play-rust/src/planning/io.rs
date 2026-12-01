//! JSON input / output schemas for the offline Cartesian-to-joint planner and
//! their validation. See [`crate::planning`] for the pipeline that consumes
//! them.

use serde::{Deserialize, Serialize};

use crate::model::ModelBackendKind;

use super::PlanError;

/// Degrees of freedom of the AIRBOT Play arm. The planner is specialised for
/// this 6-DOF arm.
pub const DOF: usize = 6;

fn default_cartesian_sample_dt() -> f64 {
    0.02
}

fn default_output_dt() -> f64 {
    0.01
}

fn default_allow_path_deviation() -> bool {
    true
}

/// A single timed Cartesian waypoint the trajectory must pass through.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Waypoint {
    /// Time (seconds) from the start of the trajectory. Advisory for the
    /// retiming (Ruckig picks the time-optimal synchronized timing) but used to
    /// derive densification granularity and pass-through velocities.
    pub time_from_start: f64,
    /// `[x, y, z, qx, qy, qz, qw]` pose of the end effector.
    pub pose: [f64; 7],
    /// Optional pose tolerance that widens the IK candidate set at this
    /// waypoint without changing task intent.
    #[serde(default)]
    pub tolerance: Option<Tolerance>,
}

/// Per-waypoint pose tolerance. The free axis is the dominant lever for giving
/// the search wrist-roll alternatives; the slacks add small position /
/// orientation wiggle room.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Tolerance {
    /// Axis (in the end-effector frame) about which orientation is free, e.g.
    /// the gripper approach axis. Sampled in `tol_step` increments across
    /// `±free_axis_range`.
    #[serde(default)]
    pub free_axis: Option<[f64; 3]>,
    /// Half-range (radians) of the free-axis rotation. Defaults to `0`.
    #[serde(default)]
    pub free_axis_range: f64,
    /// Sampling step (radians) for the free-axis / orientation tolerance.
    #[serde(default)]
    pub tol_step: f64,
    /// Symmetric position slack (metres) sampled along each principal axis.
    #[serde(default)]
    pub position_slack: f64,
    /// Symmetric orientation slack (radians) sampled about each principal axis.
    #[serde(default)]
    pub orientation_slack: f64,
}

/// Per-joint kinematic rate limits for the retiming pass.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Limits {
    pub max_velocity: [f64; DOF],
    pub max_acceleration: [f64; DOF],
    pub max_jerk: [f64; DOF],
}

/// Planner request (JSON input).
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct PlanRequest {
    /// End effector label: `none | e2b | g2 | g2t | gt` (see
    /// [`crate::model::MountedEefType::from_label`]).
    pub eef: String,
    /// Kinematics backend. Defaults to `play_analytical`.
    #[serde(default)]
    pub backend: ModelBackendKind,
    /// Time-sorted Cartesian waypoints (at least two).
    pub waypoints: Vec<Waypoint>,
    /// Optional per-joint rate limits. Defaults mirror the airbot driver
    /// constants (see [`super::retime`]).
    #[serde(default)]
    pub limits: Option<Limits>,
    /// Densification step (seconds) used to build the dense pose grid the
    /// trellis search runs on.
    #[serde(default = "default_cartesian_sample_dt")]
    pub cartesian_sample_dt: f64,
    /// Per-joint delta (radians) above which a trellis track-edge is treated as
    /// a flip and disallowed. Defaults to `min(max_velocity) *
    /// cartesian_sample_dt`.
    #[serde(default)]
    pub max_joint_step: Option<f64>,
    /// Permit the joint-space reconfiguration fallback when the direct line
    /// cannot be tracked flip-free. Defaults to `true`.
    #[serde(default = "default_allow_path_deviation")]
    pub allow_path_deviation: bool,
    /// Optional current joint configuration; biases the trellis start so the
    /// arm does not jump at `t = 0`.
    #[serde(default)]
    pub seed_joints: Option<[f64; DOF]>,
    /// Output sample period (seconds). Defaults to `0.01`.
    #[serde(default = "default_output_dt")]
    pub output_dt: f64,
    /// When true the planner exits with a clear "not supported yet" error.
    #[serde(default)]
    pub avoid_collisions: bool,
}

impl PlanRequest {
    /// Validate the request, returning a descriptive [`PlanError::InvalidRequest`]
    /// on the first problem found.
    pub fn validate(&self) -> Result<(), PlanError> {
        if self.waypoints.len() < 2 {
            return Err(PlanError::InvalidRequest(format!(
                "at least two waypoints are required, got {}",
                self.waypoints.len()
            )));
        }
        if !(self.cartesian_sample_dt.is_finite() && self.cartesian_sample_dt > 0.0) {
            return Err(PlanError::InvalidRequest(
                "cartesian_sample_dt must be a positive, finite number".to_owned(),
            ));
        }
        if !(self.output_dt.is_finite() && self.output_dt > 0.0) {
            return Err(PlanError::InvalidRequest(
                "output_dt must be a positive, finite number".to_owned(),
            ));
        }
        if let Some(step) = self.max_joint_step
            && !(step.is_finite() && step > 0.0)
        {
            return Err(PlanError::InvalidRequest(
                "max_joint_step must be a positive, finite number when given".to_owned(),
            ));
        }
        for (index, waypoint) in self.waypoints.iter().enumerate() {
            if !waypoint.time_from_start.is_finite() || waypoint.time_from_start < 0.0 {
                return Err(PlanError::InvalidRequest(format!(
                    "waypoint {index} time_from_start must be finite and non-negative"
                )));
            }
            if !waypoint.pose.iter().all(|value| value.is_finite()) {
                return Err(PlanError::InvalidRequest(format!(
                    "waypoint {index} pose contains a non-finite value"
                )));
            }
            let quat_norm_sq = waypoint.pose[3..7].iter().map(|q| q * q).sum::<f64>();
            if quat_norm_sq <= 1e-12 {
                return Err(PlanError::InvalidRequest(format!(
                    "waypoint {index} quaternion must be non-zero"
                )));
            }
            if index > 0 {
                let previous = self.waypoints[index - 1].time_from_start;
                if waypoint.time_from_start < previous {
                    return Err(PlanError::InvalidRequest(format!(
                        "waypoint times must be non-decreasing: waypoint {index} \
                         ({}) precedes waypoint {} ({previous})",
                        waypoint.time_from_start,
                        index - 1
                    )));
                }
            }
        }
        if let Some(limits) = &self.limits {
            for (label, values) in [
                ("max_velocity", &limits.max_velocity),
                ("max_acceleration", &limits.max_acceleration),
                ("max_jerk", &limits.max_jerk),
            ] {
                if !values.iter().all(|value| value.is_finite() && *value > 0.0) {
                    return Err(PlanError::InvalidRequest(format!(
                        "limits.{label} must contain positive, finite values"
                    )));
                }
            }
        }
        if let Some(seed) = &self.seed_joints
            && !seed.iter().all(|value| value.is_finite())
        {
            return Err(PlanError::InvalidRequest(
                "seed_joints contains a non-finite value".to_owned(),
            ));
        }
        Ok(())
    }
}

/// One timestamped sample of the retimed joint trajectory.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct TrajectorySample {
    pub time: f64,
    pub positions: [f64; DOF],
    pub velocities: [f64; DOF],
    pub accelerations: [f64; DOF],
}

/// A reported infeasibility (only present when `feasible == false`).
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Infeasibility {
    /// Dense-pose index where the problem was detected.
    pub pose_index: usize,
    /// Advisory time of that dense pose.
    pub time: f64,
    /// Offending joint, when one can be identified.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joint: Option<usize>,
    pub reason: String,
}

/// A segment where the end effector deviated from the direct Cartesian line to
/// reconfigure smoothly in joint space.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Reconfiguration {
    /// `[i, i + 1]` indices of the bracketing input waypoints.
    pub between_waypoints: [usize; 2],
    /// Joints that moved more than the flip threshold across the segment.
    pub joints_moved: Vec<usize>,
    pub max_delta_rad: f64,
}

/// Diagnostics surfaced alongside the trajectory.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Diagnostics {
    /// Singularity proximity of the selected joint solution at each waypoint.
    pub waypoint_singularity_proximity: Vec<f64>,
    /// Joint-limit proximity of the selected joint solution at each waypoint.
    pub waypoint_joint_limit_proximity: Vec<f64>,
    /// Number of IK candidates enumerated at each dense pose.
    pub candidate_counts: Vec<usize>,
    /// Total joint-space travel (radians, L2 over consecutive waypoint knots).
    pub total_joint_travel: f64,
    /// Number of dense poses on the densified path.
    pub dense_pose_count: usize,
    /// Realized trajectory duration after retiming (seconds).
    pub realized_duration: f64,
    /// End effector resolved from the `eef` label.
    pub resolved_eef: String,
    /// True when the retimer fell back to rest-to-rest segments (the arm stops
    /// at intermediate waypoints) because smooth pass-through retiming failed.
    pub retime_rest_to_rest_fallback: bool,
}

/// Planner response (JSON output).
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct PlanResponse {
    pub feasible: bool,
    pub trajectory: Vec<TrajectorySample>,
    pub waypoint_joints: Vec<[f64; DOF]>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub infeasible: Vec<Infeasibility>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub reconfigurations: Vec<Reconfiguration>,
    pub diagnostics: Diagnostics,
}
