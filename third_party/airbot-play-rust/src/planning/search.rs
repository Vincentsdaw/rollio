//! Global joint-space search (the heart of the planner).
//!
//! One trellis layer per dense pose, nodes = that pose's IK candidates. A
//! *track edge* between consecutive dense candidates is feasible only when the
//! per-joint step stays within `max_joint_step` (a π/2π flip exceeds it). We
//! decompose the problem at the waypoint "cut vertices": for each segment we
//! compute, per (start config, end config) pair, the minimum-motion continuous
//! track path through the dense poses; then a waypoint-level DP chains those to
//! pick a globally branch-consistent, in-limit, minimal-motion configuration at
//! every waypoint. A locally-wrong IK pick therefore cannot force a later flip
//! when an end-to-end consistent branch exists.
//!
//! Where the direct line cannot be tracked flip-free through a segment, and
//! `allow_path_deviation` is set, the two bracketing waypoint configs are
//! connected by a smooth joint-space interpolation (deviating from the line);
//! this is recorded as a reconfiguration. With it disabled such a segment is
//! reported infeasible. Because the waypoint branch choice is global, a heavy
//! reconfiguration penalty ensures reconfiguration only fires when a turn is
//! genuinely unavoidable.

use std::f64::consts::FRAC_PI_4;

use crate::model::KinematicsDynamicsBackend;

use super::candidates::DenseCandidates;
use super::cartesian::DensePose;
use super::io::{DOF, Infeasibility, Reconfiguration};

/// Cost added to a reconfiguration edge so a fully-trackable global path is
/// always preferred when one exists (reconfiguration is a genuine last resort).
const RECONFIG_PENALTY: f64 = 1.0e6;
/// Weight biasing the trellis start toward `seed_joints` (avoids a t=0 jump).
const SEED_WEIGHT: f64 = 1.0;
/// Per-joint delta above which a reconfiguration segment lists a joint as
/// "moved" in the report.
const RECONFIG_REPORT_THRESHOLD: f64 = FRAC_PI_4;

/// Result of the global search.
pub struct SearchOutcome {
    pub feasible: bool,
    /// Selected joint configuration at each input waypoint (empty when
    /// infeasible).
    pub waypoint_joints: Vec<[f64; DOF]>,
    pub reconfigurations: Vec<Reconfiguration>,
    pub infeasible: Vec<Infeasibility>,
    pub total_joint_travel: f64,
    /// Singularity proximity of the selected config at each waypoint.
    pub waypoint_singularity: Vec<f64>,
    /// Joint-limit proximity of the selected config at each waypoint.
    pub waypoint_limit: Vec<f64>,
}

fn l2(a: &[f64; DOF], b: &[f64; DOF]) -> f64 {
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y) * (x - y))
        .sum::<f64>()
        .sqrt()
}

fn max_abs_step(a: &[f64; DOF], b: &[f64; DOF]) -> (f64, usize) {
    let mut worst = 0.0;
    let mut joint = 0;
    for (index, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        let delta = (x - y).abs();
        if delta > worst {
            worst = delta;
            joint = index;
        }
    }
    (worst, joint)
}

/// Minimum-motion continuous track cost from each start candidate at dense
/// index `lo` to each end candidate at dense index `hi`, or `INFINITY` when no
/// continuous (per-joint step ≤ `max_joint_step`) path exists.
fn segment_track_costs(
    candidates: &DenseCandidates,
    lo: usize,
    hi: usize,
    max_joint_step: f64,
) -> Vec<Vec<f64>> {
    let start_count = candidates[lo].len();
    let end_count = candidates[hi].len();
    let mut costs = vec![vec![f64::INFINITY; end_count]; start_count];

    for (start_index, costs_row) in costs.iter_mut().enumerate() {
        // Forward DP across the segment from this single start node.
        let mut current = vec![f64::INFINITY; start_count];
        current[start_index] = 0.0;

        for layer in lo..hi {
            let next_nodes = &candidates[layer + 1];
            let current_nodes = &candidates[layer];
            let mut next = vec![f64::INFINITY; next_nodes.len()];
            for (u_index, u) in current_nodes.iter().enumerate() {
                let reached = current[u_index];
                if !reached.is_finite() {
                    continue;
                }
                for (v_index, v) in next_nodes.iter().enumerate() {
                    if max_abs_step(&u.joints, &v.joints).0 <= max_joint_step {
                        let candidate_cost = reached + l2(&u.joints, &v.joints);
                        if candidate_cost < next[v_index] {
                            next[v_index] = candidate_cost;
                        }
                    }
                }
            }
            current = next;
        }

        costs_row.copy_from_slice(&current);
    }

    costs
}

fn identify_offending_joint(
    backend: &dyn KinematicsDynamicsBackend,
    pose: &crate::model::Pose,
) -> Option<usize> {
    // A forced (clamped) solve still in joint limits points at the joint
    // pressed against its bound; if even that fails the pose is unreachable.
    let forced = backend.inverse_kinematics_candidates(pose, true).ok()?;
    let solution = forced.into_iter().next()?;
    let joints: [f64; DOF] = {
        let mut array = [0.0; DOF];
        if solution.len() != DOF {
            return None;
        }
        array.copy_from_slice(&solution);
        array
    };
    // Report the joint nearest a limit (smallest whole-vector margin is
    // dominated by it); approximate per-joint by the largest |angle|.
    let _ = backend.joint_limit_proximity(&joints);
    let mut worst = 0;
    let mut worst_abs = 0.0;
    for (index, value) in joints.iter().enumerate() {
        if value.abs() > worst_abs {
            worst_abs = value.abs();
            worst = index;
        }
    }
    Some(worst)
}

/// Run the global trellis search.
pub fn search(
    backend: &dyn KinematicsDynamicsBackend,
    dense: &[DensePose],
    candidates: &DenseCandidates,
    waypoint_dense_indices: &[usize],
    max_joint_step: f64,
    seed: Option<[f64; DOF]>,
    allow_path_deviation: bool,
) -> SearchOutcome {
    let waypoint_count = waypoint_dense_indices.len();

    // Hard infeasibility: a waypoint pose with no in-limit IK candidate.
    let mut infeasible = Vec::new();
    for (waypoint_index, &dense_index) in waypoint_dense_indices.iter().enumerate() {
        if candidates[dense_index].is_empty() {
            infeasible.push(Infeasibility {
                pose_index: dense_index,
                time: dense[dense_index].time,
                joint: identify_offending_joint(backend, &dense[dense_index].pose),
                reason: format!(
                    "waypoint {waypoint_index} has no in-limit IK solution \
                     (pose unreachable or a joint would be driven past its limit)"
                ),
            });
        }
    }
    if !infeasible.is_empty() {
        return SearchOutcome {
            feasible: false,
            waypoint_joints: Vec::new(),
            reconfigurations: Vec::new(),
            infeasible,
            total_joint_travel: 0.0,
            waypoint_singularity: Vec::new(),
            waypoint_limit: Vec::new(),
        };
    }

    // Per-segment all-pairs track costs.
    let segment_costs: Vec<Vec<Vec<f64>>> = (0..waypoint_count - 1)
        .map(|segment| {
            segment_track_costs(
                candidates,
                waypoint_dense_indices[segment],
                waypoint_dense_indices[segment + 1],
                max_joint_step,
            )
        })
        .collect();

    // Waypoint-level DP over candidate configs.
    let first_candidates = &candidates[waypoint_dense_indices[0]];
    let mut dp: Vec<f64> = first_candidates
        .iter()
        .map(|candidate| {
            let seed_term = seed
                .map(|seed| SEED_WEIGHT * l2(&candidate.joints, &seed))
                .unwrap_or(0.0);
            candidate.node_penalty + seed_term
        })
        .collect();
    // back[s] holds, for each candidate at waypoint s+1, (prev index, reconfig).
    let mut back: Vec<Vec<(usize, bool)>> = Vec::with_capacity(waypoint_count - 1);

    for segment in 0..waypoint_count - 1 {
        let from = &candidates[waypoint_dense_indices[segment]];
        let to = &candidates[waypoint_dense_indices[segment + 1]];
        let mut next_dp = vec![f64::INFINITY; to.len()];
        let mut next_back = vec![(usize::MAX, false); to.len()];

        for (to_index, to_candidate) in to.iter().enumerate() {
            for (from_index, from_candidate) in from.iter().enumerate() {
                if !dp[from_index].is_finite() {
                    continue;
                }
                let track = segment_costs[segment][from_index][to_index];
                let (edge, reconfig) = if track.is_finite() {
                    (track, false)
                } else if allow_path_deviation {
                    (
                        l2(&from_candidate.joints, &to_candidate.joints) + RECONFIG_PENALTY,
                        true,
                    )
                } else {
                    (f64::INFINITY, false)
                };
                if !edge.is_finite() {
                    continue;
                }
                let total = dp[from_index] + edge + to_candidate.node_penalty;
                if total < next_dp[to_index] {
                    next_dp[to_index] = total;
                    next_back[to_index] = (from_index, reconfig);
                }
            }
        }

        dp = next_dp;
        back.push(next_back);
    }

    // Pick the best terminal config.
    let last = &candidates[waypoint_dense_indices[waypoint_count - 1]];
    let best_terminal = dp
        .iter()
        .enumerate()
        .filter(|(_, cost)| cost.is_finite())
        .min_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(index, _)| index);

    let Some(mut current_index) = best_terminal else {
        // No globally consistent path: a forced flip with deviation disabled.
        return forced_flip_infeasibility(
            dense,
            candidates,
            waypoint_dense_indices,
            &segment_costs,
        );
    };

    // Backtrack to recover the chosen candidate index at each waypoint and the
    // reconfiguration flag of each segment.
    let mut chosen_indices = vec![0usize; waypoint_count];
    let mut segment_reconfig = vec![false; waypoint_count - 1];
    chosen_indices[waypoint_count - 1] = current_index;
    for segment in (0..waypoint_count - 1).rev() {
        let (prev_index, reconfig) = back[segment][current_index];
        segment_reconfig[segment] = reconfig;
        chosen_indices[segment] = prev_index;
        current_index = prev_index;
    }

    let _ = last;

    let mut waypoint_joints = Vec::with_capacity(waypoint_count);
    let mut waypoint_singularity = Vec::with_capacity(waypoint_count);
    let mut waypoint_limit = Vec::with_capacity(waypoint_count);
    for (waypoint_index, &dense_index) in waypoint_dense_indices.iter().enumerate() {
        let candidate = &candidates[dense_index][chosen_indices[waypoint_index]];
        waypoint_joints.push(candidate.joints);
        waypoint_singularity.push(candidate.singularity_proximity);
        waypoint_limit.push(candidate.joint_limit_proximity);
    }

    let mut reconfigurations = Vec::new();
    let mut total_joint_travel = 0.0;
    for segment in 0..waypoint_count - 1 {
        let from = &waypoint_joints[segment];
        let to = &waypoint_joints[segment + 1];
        total_joint_travel += l2(from, to);
        if segment_reconfig[segment] {
            let mut joints_moved = Vec::new();
            let mut max_delta = 0.0;
            for joint in 0..DOF {
                let delta = (to[joint] - from[joint]).abs();
                if delta > RECONFIG_REPORT_THRESHOLD {
                    joints_moved.push(joint);
                }
                if delta > max_delta {
                    max_delta = delta;
                }
            }
            reconfigurations.push(Reconfiguration {
                between_waypoints: [segment, segment + 1],
                joints_moved,
                max_delta_rad: max_delta,
            });
        }
    }

    SearchOutcome {
        feasible: true,
        waypoint_joints,
        reconfigurations,
        infeasible: Vec::new(),
        total_joint_travel,
        waypoint_singularity,
        waypoint_limit,
    }
}

/// Build the infeasibility report when no globally consistent path exists with
/// `allow_path_deviation == false`: locate the first segment that admits no
/// continuous track path between any candidate pair.
fn forced_flip_infeasibility(
    dense: &[DensePose],
    candidates: &DenseCandidates,
    waypoint_dense_indices: &[usize],
    segment_costs: &[Vec<Vec<f64>>],
) -> SearchOutcome {
    let mut infeasible = Vec::new();
    for (segment, costs) in segment_costs.iter().enumerate() {
        let any_track = costs
            .iter()
            .any(|row| row.iter().any(|cost| cost.is_finite()));
        if !any_track {
            // Joint requiring the largest unavoidable step across the segment.
            let from = &candidates[waypoint_dense_indices[segment]];
            let to = &candidates[waypoint_dense_indices[segment + 1]];
            let mut joint = None;
            let mut smallest = f64::INFINITY;
            for from_candidate in from {
                for to_candidate in to {
                    let (delta, joint_index) =
                        max_abs_step(&from_candidate.joints, &to_candidate.joints);
                    if delta < smallest {
                        smallest = delta;
                        joint = Some(joint_index);
                    }
                }
            }
            let dense_index = waypoint_dense_indices[segment + 1];
            infeasible.push(Infeasibility {
                pose_index: dense_index,
                time: dense[dense_index].time,
                joint,
                reason: format!(
                    "the direct line between waypoints {segment} and {} cannot be \
                     tracked (it forces a joint flip or leaves the reachable \
                     workspace) and allow_path_deviation is false",
                    segment + 1
                ),
            });
        }
    }
    if infeasible.is_empty() {
        // Defensive: should not happen, but never claim feasibility silently.
        infeasible.push(Infeasibility {
            pose_index: 0,
            time: dense.first().map(|d| d.time).unwrap_or(0.0),
            joint: None,
            reason: "no globally branch-consistent joint path exists".to_owned(),
        });
    }

    SearchOutcome {
        feasible: false,
        waypoint_joints: Vec::new(),
        reconfigurations: Vec::new(),
        infeasible,
        total_joint_travel: 0.0,
        waypoint_singularity: Vec::new(),
        waypoint_limit: Vec::new(),
    }
}
