//! Trajectory retiming with Ruckig, **fully offline**.
//!
//! The vendored community Ruckig routes the through-waypoints feature
//! (`InputParameter::intermediate_positions`) to its online cloud service
//! (`http://api.ruckig.com`). To stay offline we therefore **never** set
//! `intermediate_positions`. Instead we retime each consecutive waypoint-knot
//! pair with an independent offline point-to-point Ruckig pass (which is free
//! and local) and concatenate the segments onto one shared timeline.
//!
//! Smooth pass-through (no stop) at intermediate waypoints is preserved by
//! giving each interior knot a non-zero boundary velocity: a clamped,
//! overshoot-avoiding finite difference of the knot positions. The previous
//! segment ends and the next segment starts at that shared velocity, so the
//! concatenation is continuous in position and velocity (and in acceleration,
//! which is zero at every knot). Only the very first and last knots rest.
//!
//! `Synchronization::Time` keeps all joints arriving together at each waypoint.
//! If any segment's point-to-point solve fails or a sample leaves the joint
//! position limits, the whole pass falls back to rest-to-rest segments (the arm
//! stops at intermediate waypoints) — still offline, synchronized and in-limit.

use ruckig::{InputParameter, Result as RuckigResult, Ruckig, Synchronization, Trajectory};

use crate::model::KinematicsDynamicsBackend;

use super::PlanError;
use super::io::{DOF, TrajectorySample};

// Per-joint kinematic rate-limit defaults, mirrored from the airbot driver
// constants in `robots/airbot_play_rust/src/bin/device.rs`
// (`ARM_JOINT_VELOCITY_BOUND = PI`, `ARM_JOINT_MAX_ACCELERATION = 10.0`,
// `ARM_JOINT_MAX_JERK = 100.0`). That crate depends on this one, so the values
// cannot be imported across the crate boundary; keep them in sync by hand.
/// Default per-joint maximum velocity (rad/s).
pub const DEFAULT_MAX_VELOCITY: f64 = std::f64::consts::PI;
/// Default per-joint maximum acceleration (rad/s²).
pub const DEFAULT_MAX_ACCELERATION: f64 = 10.0;
/// Default per-joint maximum jerk (rad/s³).
pub const DEFAULT_MAX_JERK: f64 = 100.0;

/// Fraction of `max_velocity` an interior knot's pass-through velocity is
/// clamped to, leaving the solver headroom to satisfy the boundary condition.
const PASS_THROUGH_VELOCITY_FRACTION: f64 = 0.95;
/// Joint-limit margin tolerance for the re-validation pass (rad-equivalent in
/// the backend's normalized units).
const LIMIT_MARGIN_TOLERANCE: f64 = 1e-6;

/// Effective per-joint rate limits for the retiming pass.
#[derive(Clone, Debug)]
pub struct EffectiveLimits {
    pub max_velocity: [f64; DOF],
    pub max_acceleration: [f64; DOF],
    pub max_jerk: [f64; DOF],
}

impl Default for EffectiveLimits {
    fn default() -> Self {
        Self {
            max_velocity: [DEFAULT_MAX_VELOCITY; DOF],
            max_acceleration: [DEFAULT_MAX_ACCELERATION; DOF],
            max_jerk: [DEFAULT_MAX_JERK; DOF],
        }
    }
}

/// Output of the retiming pass.
pub struct RetimeResult {
    pub samples: Vec<TrajectorySample>,
    pub realized_duration: f64,
    /// True when smooth pass-through retiming failed and the planner fell back
    /// to rest-to-rest segments.
    pub rest_to_rest_fallback: bool,
}

fn is_success(result: &RuckigResult) -> bool {
    matches!(result, RuckigResult::Working | RuckigResult::Finished)
}

/// Overshoot-avoiding pass-through velocities at each knot: zero at the
/// endpoints, and a clamped monotone finite difference in between (zero at a
/// local extremum so the joint reverses through a velocity zero).
fn knot_velocities(
    knots: &[[f64; DOF]],
    times: &[f64],
    limits: &EffectiveLimits,
) -> Vec<[f64; DOF]> {
    let count = knots.len();
    let mut velocities = vec![[0.0; DOF]; count];
    if count < 3 {
        return velocities;
    }
    for index in 1..count - 1 {
        let dt_prev = (times[index] - times[index - 1]).max(1e-6);
        let dt_next = (times[index + 1] - times[index]).max(1e-6);
        for joint in 0..DOF {
            let left = (knots[index][joint] - knots[index - 1][joint]) / dt_prev;
            let right = (knots[index + 1][joint] - knots[index][joint]) / dt_next;
            let velocity = if left * right <= 0.0 {
                0.0
            } else {
                let bound = PASS_THROUGH_VELOCITY_FRACTION * limits.max_velocity[joint];
                left.abs()
                    .min(right.abs())
                    .copysign(left)
                    .clamp(-bound, bound)
            };
            velocities[index][joint] = velocity;
        }
    }
    velocities
}

/// Solve one offline point-to-point segment. Returns the trajectory and its
/// duration, or `None` if Ruckig reported an error.
fn solve_segment(
    start: &[f64; DOF],
    end: &[f64; DOF],
    start_velocity: &[f64; DOF],
    end_velocity: &[f64; DOF],
    limits: &EffectiveLimits,
) -> Option<(Trajectory, f64)> {
    let mut input = InputParameter::new(DOF);
    input.synchronization = Synchronization::Time;
    input.current_position = start.to_vec();
    input.target_position = end.to_vec();
    input.current_velocity = start_velocity.to_vec();
    input.target_velocity = end_velocity.to_vec();
    input.current_acceleration = vec![0.0; DOF];
    input.target_acceleration = vec![0.0; DOF];
    input.max_velocity = limits.max_velocity.to_vec();
    input.max_acceleration = limits.max_acceleration.to_vec();
    input.max_jerk = limits.max_jerk.to_vec();
    // Intentionally left empty: setting intermediate_positions would invoke the
    // Ruckig online cloud service. This planner is strictly offline.
    debug_assert!(input.intermediate_positions.is_empty());

    let mut ruckig = Ruckig::new_direct_and_offline(DOF);
    let mut trajectory = Trajectory::new_direct(DOF);
    let result = ruckig.calculate(&mut input, &mut trajectory);
    if !is_success(&result) {
        return None;
    }
    let duration = trajectory.get_duration();
    if !duration.is_finite() || duration < 0.0 {
        return None;
    }
    Some((trajectory, duration))
}

fn to_array(values: &[f64]) -> [f64; DOF] {
    let mut array = [0.0; DOF];
    for (slot, value) in array.iter_mut().zip(values.iter()) {
        *slot = *value;
    }
    array
}

/// Build all segment trajectories for the given knot velocities.
fn build_segments(
    knots: &[[f64; DOF]],
    velocities: &[[f64; DOF]],
    limits: &EffectiveLimits,
) -> Option<Vec<(Trajectory, f64)>> {
    let mut segments = Vec::with_capacity(knots.len() - 1);
    for index in 0..knots.len() - 1 {
        let segment = solve_segment(
            &knots[index],
            &knots[index + 1],
            &velocities[index],
            &velocities[index + 1],
            limits,
        )?;
        segments.push(segment);
    }
    Some(segments)
}

/// Sample the concatenated segment trajectories at `output_dt` onto one shared
/// timeline, always emitting a final sample at the total duration (rest).
fn sample_segments(segments: &[(Trajectory, f64)], output_dt: f64) -> (Vec<TrajectorySample>, f64) {
    let segment_count = segments.len();
    let mut starts = vec![0.0; segment_count];
    for index in 1..segment_count {
        starts[index] = starts[index - 1] + segments[index - 1].1;
    }
    let total = starts[segment_count - 1] + segments[segment_count - 1].1;

    let mut samples = Vec::new();
    let mut push_sample = |global_time: f64, segments: &[(Trajectory, f64)], starts: &[f64]| {
        // Locate the segment containing global_time.
        let mut segment = 0;
        while segment + 1 < segment_count && global_time >= starts[segment + 1] {
            segment += 1;
        }
        let local = (global_time - starts[segment]).clamp(0.0, segments[segment].1);
        let (position, velocity, acceleration) = segments[segment].0.at_time(local);
        samples.push(TrajectorySample {
            time: global_time,
            positions: to_array(&position),
            velocities: to_array(&velocity),
            accelerations: to_array(&acceleration),
        });
    };

    if total <= 0.0 {
        push_sample(0.0, segments, &starts);
        return (samples, total.max(0.0));
    }

    let step_count = (total / output_dt).floor() as usize;
    let mut last_time = 0.0;
    for step in 0..=step_count {
        let time = step as f64 * output_dt;
        push_sample(time, segments, &starts);
        last_time = time;
    }
    if last_time < total - 1e-9 {
        push_sample(total, segments, &starts);
    }

    (samples, total)
}

/// True when every sample stays within the backend's joint position limits.
fn samples_in_limits(
    backend: &dyn KinematicsDynamicsBackend,
    samples: &[TrajectorySample],
) -> bool {
    samples.iter().all(|sample| {
        backend
            .joint_limit_proximity(&sample.positions)
            .map(|margin| margin >= -LIMIT_MARGIN_TOLERANCE)
            .unwrap_or(true)
    })
}

/// Retime the searched waypoint knots into a smooth, synchronized, offline
/// joint trajectory.
pub fn retime(
    backend: &dyn KinematicsDynamicsBackend,
    knots: &[[f64; DOF]],
    waypoint_times: &[f64],
    limits: &EffectiveLimits,
    output_dt: f64,
) -> Result<RetimeResult, PlanError> {
    if knots.is_empty() {
        return Err(PlanError::Retime("no joint knots to retime".to_owned()));
    }
    if knots.len() == 1 {
        return Ok(RetimeResult {
            samples: vec![TrajectorySample {
                time: 0.0,
                positions: knots[0],
                velocities: [0.0; DOF],
                accelerations: [0.0; DOF],
            }],
            realized_duration: 0.0,
            rest_to_rest_fallback: false,
        });
    }

    let rest = vec![[0.0; DOF]; knots.len()];

    // Primary attempt: smooth pass-through with finite-difference velocities.
    let pass_through_velocities = knot_velocities(knots, waypoint_times, limits);
    if let Some(segments) = build_segments(knots, &pass_through_velocities, limits) {
        let (samples, total) = sample_segments(&segments, output_dt);
        if samples_in_limits(backend, &samples) {
            return Ok(RetimeResult {
                samples,
                realized_duration: total,
                rest_to_rest_fallback: false,
            });
        }
    }

    // Fallback: rest-to-rest segments (the arm stops at each waypoint). A
    // point-to-point rest-to-rest move between two in-limit knots is monotone
    // per joint and therefore stays within the joint position box.
    let segments = build_segments(knots, &rest, limits)
        .ok_or_else(|| PlanError::Retime("offline point-to-point retiming failed".to_owned()))?;
    let (samples, total) = sample_segments(&segments, output_dt);
    Ok(RetimeResult {
        samples,
        realized_duration: total,
        rest_to_rest_fallback: true,
    })
}
