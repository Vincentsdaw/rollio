//! Offline Cartesian-to-joint trajectory planner.
//!
//! Turns timed Cartesian waypoints (JSON in) into an executable, smooth,
//! synchronized joint trajectory (JSON out). The approach is semi-constrained
//! (ROS-Industrial Descartes style): hit each waypoint pose with all joints
//! synchronized (hard), while minimizing joint motion and preferring the direct
//! Cartesian line (soft).
//!
//! Pipeline:
//! 1. [`cartesian::densify`] — lerp position + slerp orientation into a dense
//!    pose grid.
//! 2. [`candidates::enumerate`] — all in-limit IK branch candidates per dense
//!    pose (plus per-waypoint pose-tolerance samples).
//! 3. [`search::search`] — global trellis DP for a branch-consistent, in-limit,
//!    minimal-motion joint path, with a joint-space reconfiguration fallback
//!    for direct-line-infeasible segments.
//! 4. [`retime::retime`] — fully offline per-segment point-to-point Ruckig
//!    retiming (never the online cloud waypoints feature), synchronized, with
//!    smooth pass-through at intermediate waypoints.
//!
//! Collision avoidance is out of scope for this phase; `avoid_collisions`
//! returns a clear "not supported yet" error.

pub mod candidates;
pub mod cartesian;
pub mod io;
pub mod retime;
pub mod search;

use thiserror::Error;

use crate::model::{KinematicsDynamicsBackend, ModelError, ModelRegistry, MountedEefType};

pub use io::{
    DOF, Diagnostics, Infeasibility, Limits, PlanRequest, PlanResponse, Reconfiguration, Tolerance,
    TrajectorySample, Waypoint,
};
pub use retime::{
    DEFAULT_MAX_ACCELERATION, DEFAULT_MAX_JERK, DEFAULT_MAX_VELOCITY, EffectiveLimits,
};

/// Errors that abort planning. Infeasibility (no in-limit IK, or a forced flip
/// with `allow_path_deviation == false`) is *not* an error: it is reported in
/// [`PlanResponse::feasible`] / [`PlanResponse::infeasible`].
#[derive(Debug, Error)]
pub enum PlanError {
    #[error("collision avoidance is not supported yet")]
    CollisionAvoidanceUnsupported,
    #[error("invalid request: {0}")]
    InvalidRequest(String),
    #[error(transparent)]
    Model(#[from] ModelError),
    #[error("retiming failed: {0}")]
    Retime(String),
}

fn effective_limits(request: &PlanRequest) -> EffectiveLimits {
    match &request.limits {
        Some(limits) => EffectiveLimits {
            max_velocity: limits.max_velocity,
            max_acceleration: limits.max_acceleration,
            max_jerk: limits.max_jerk,
        },
        None => EffectiveLimits::default(),
    }
}

/// Run the full planning pipeline for `request`.
pub fn plan(request: &PlanRequest) -> Result<PlanResponse, PlanError> {
    if request.avoid_collisions {
        return Err(PlanError::CollisionAvoidanceUnsupported);
    }
    request.validate()?;

    let eef = MountedEefType::from_label(&request.eef);
    let backend = ModelRegistry::load(request.backend, eef.clone())?;
    let backend_ref: &dyn KinematicsDynamicsBackend = backend.as_ref();

    let limits = effective_limits(request);
    let max_joint_step = request.max_joint_step.unwrap_or_else(|| {
        let min_velocity = limits
            .max_velocity
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        min_velocity * request.cartesian_sample_dt
    });

    let dense = cartesian::densify(&request.waypoints, request.cartesian_sample_dt);
    let waypoint_indices = cartesian::waypoint_dense_indices(&dense);
    let candidates = candidates::enumerate(backend_ref, &dense, &request.waypoints);
    let candidate_counts: Vec<usize> = candidates.iter().map(Vec::len).collect();

    let outcome = search::search(
        backend_ref,
        &dense,
        &candidates,
        &waypoint_indices,
        max_joint_step,
        request.seed_joints,
        request.allow_path_deviation,
    );

    if !outcome.feasible {
        return Ok(PlanResponse {
            feasible: false,
            trajectory: Vec::new(),
            waypoint_joints: Vec::new(),
            infeasible: outcome.infeasible,
            reconfigurations: outcome.reconfigurations,
            diagnostics: Diagnostics {
                waypoint_singularity_proximity: Vec::new(),
                waypoint_joint_limit_proximity: Vec::new(),
                candidate_counts,
                total_joint_travel: 0.0,
                dense_pose_count: dense.len(),
                realized_duration: 0.0,
                resolved_eef: eef.as_label().to_owned(),
                retime_rest_to_rest_fallback: false,
            },
        });
    }

    let waypoint_times: Vec<f64> = request
        .waypoints
        .iter()
        .map(|waypoint| waypoint.time_from_start)
        .collect();
    let retimed = retime::retime(
        backend_ref,
        &outcome.waypoint_joints,
        &waypoint_times,
        &limits,
        request.output_dt,
    )?;

    Ok(PlanResponse {
        feasible: true,
        trajectory: retimed.samples,
        waypoint_joints: outcome.waypoint_joints,
        infeasible: Vec::new(),
        reconfigurations: outcome.reconfigurations,
        diagnostics: Diagnostics {
            waypoint_singularity_proximity: outcome.waypoint_singularity,
            waypoint_joint_limit_proximity: outcome.waypoint_limit,
            candidate_counts,
            total_joint_travel: outcome.total_joint_travel,
            dense_pose_count: dense.len(),
            realized_duration: retimed.realized_duration,
            resolved_eef: eef.as_label().to_owned(),
            retime_rest_to_rest_fallback: retimed.rest_to_rest_fallback,
        },
    })
}
