//! Integration tests for the offline Cartesian-to-joint planner.
//!
//! Poses are generated via forward kinematics from explicit joint configs so
//! they are exactly reachable, giving deterministic, network-free tests (the
//! retimer runs Ruckig point-to-point only — it never contacts the cloud
//! waypoints service).
#![cfg(feature = "planning")]

use std::sync::Arc;

use airbot_play_rust::model::{
    KinematicsDynamicsBackend, ModelBackendKind, ModelRegistry, MountedEefType, Pose,
};
use airbot_play_rust::planning::{
    self, PlanError, PlanRequest, TrajectorySample, Waypoint, cartesian,
};

const J3_LIMIT: f64 = 3.0107;

fn analytical_backend() -> Arc<dyn KinematicsDynamicsBackend> {
    ModelRegistry::load(ModelBackendKind::PlayAnalytical, MountedEefType::None)
        .expect("load analytical backend")
}

fn forward(backend: &dyn KinematicsDynamicsBackend, joints: [f64; 6]) -> [f64; 7] {
    let pose = backend.forward_kinematics(&joints).expect("fk");
    [
        pose.translation[0],
        pose.translation[1],
        pose.translation[2],
        pose.rotation_xyzw[0],
        pose.rotation_xyzw[1],
        pose.rotation_xyzw[2],
        pose.rotation_xyzw[3],
    ]
}

fn waypoints_from(poses: &[[f64; 7]], step: f64) -> Vec<Waypoint> {
    poses
        .iter()
        .enumerate()
        .map(|(index, pose)| Waypoint {
            time_from_start: index as f64 * step,
            pose: *pose,
            tolerance: None,
        })
        .collect()
}

/// Build a `PlanRequest` with sensible test defaults.
fn request(waypoints: Vec<Waypoint>, seed: Option<[f64; 6]>) -> PlanRequest {
    PlanRequest {
        eef: "none".to_owned(),
        backend: ModelBackendKind::PlayAnalytical,
        waypoints,
        limits: None,
        cartesian_sample_dt: 0.05,
        max_joint_step: None,
        allow_path_deviation: true,
        seed_joints: seed,
        output_dt: 0.02,
        avoid_collisions: false,
    }
}

fn max_consecutive_step(trajectory: &[TrajectorySample]) -> f64 {
    let mut worst = 0.0_f64;
    for window in trajectory.windows(2) {
        for joint in 0..6 {
            worst = worst.max((window[0].positions[joint] - window[1].positions[joint]).abs());
        }
    }
    worst
}

fn velocity_norm(sample: &TrajectorySample) -> f64 {
    sample.velocities.iter().map(|v| v * v).sum::<f64>().sqrt()
}

fn pose_distance(a: &[f64; 7], b: &[f64; 7]) -> f64 {
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y) * (x - y))
        .sum::<f64>()
        .sqrt()
}

/// Myopic greedy over the same candidate set the planner uses: at each dense
/// pose pick the in-limit candidate nearest the current configuration.
fn greedy_max_step(
    backend: &dyn KinematicsDynamicsBackend,
    dense: &[cartesian::DensePose],
    seed: [f64; 6],
) -> f64 {
    let mut current = seed;
    let mut worst = 0.0_f64;
    for sample in dense {
        let candidates = backend
            .inverse_kinematics_candidates(&sample.pose, false)
            .expect("candidates");
        if candidates.is_empty() {
            continue;
        }
        let nearest = candidates
            .iter()
            .min_by(|a, b| {
                let da: f64 = a.iter().zip(current).map(|(x, y)| (x - y).powi(2)).sum();
                let db: f64 = b.iter().zip(current).map(|(x, y)| (x - y).powi(2)).sum();
                da.partial_cmp(&db).unwrap()
            })
            .unwrap();
        let mut next = [0.0; 6];
        next.copy_from_slice(nearest);
        for joint in 0..6 {
            worst = worst.max((current[joint] - next[joint]).abs());
        }
        current = next;
    }
    worst
}

#[test]
fn global_search_beats_greedy_flip_free() {
    let backend = analytical_backend();

    // A path on the "generating" wrist branch (theta4 = j3 sweeping toward 0).
    // Its wrist-flip alternative (j3 - pi) is in-limit at the first waypoints
    // but dies before the last one, so a myopic greedy seeded onto it is forced
    // into a ~pi flip, while the global search stays on the consistent branch.
    let base = [0.3, -0.5, 0.6, 0.0, 0.8, 0.2];
    let j3_waypoints = [0.6_f64, 0.4, 0.2, 0.05];
    let poses: Vec<[f64; 7]> = j3_waypoints
        .iter()
        .map(|&j3| {
            let mut config = base;
            config[3] = j3;
            forward(backend.as_ref(), config)
        })
        .collect();

    // Seed = the wrist-flip alternative at the first pose, luring greedy onto
    // the branch that later dead-ends.
    let first_pose = Pose::from_slice(&poses[0]).unwrap();
    let alternative = backend
        .inverse_kinematics_candidates(&first_pose, false)
        .unwrap()
        .into_iter()
        .find(|candidate| candidate[3] < -1.0)
        .expect("wrist-flip alternative exists at the first pose");
    let mut seed = [0.0; 6];
    seed.copy_from_slice(&alternative);

    let waypoints = waypoints_from(&poses, 1.0);
    let dense = cartesian::densify(&waypoints, 0.05);
    let greedy = greedy_max_step(backend.as_ref(), &dense, seed);

    let response = planning::plan(&request(waypoints, Some(seed))).expect("plan");
    assert!(
        response.feasible,
        "global search should find a feasible path"
    );
    assert!(
        response.reconfigurations.is_empty(),
        "the flip is avoidable, so no reconfiguration is needed"
    );

    let planner = max_consecutive_step(&response.trajectory);
    // Greedy is forced into a ~pi flip; the planner stays flip-free.
    assert!(
        greedy > 2.5,
        "greedy should flip on this path (max step {greedy:.3})"
    );
    assert!(
        planner < 0.2,
        "planner trajectory must be flip-free (max step {planner:.4})"
    );
    assert!(
        planner < greedy,
        "global search ({planner:.4}) must beat greedy ({greedy:.4})"
    );

    // The chosen waypoint configs stay on the generating branch (j3 ~ small,
    // positive), never the dead-ending flip.
    for joints in &response.waypoint_joints {
        assert!(
            joints[3] > -1.0,
            "expected the consistent branch, got j3 = {}",
            joints[3]
        );
    }
}

#[test]
fn executable_smooth_synchronized() {
    let backend = analytical_backend();

    // A smooth, interior, multi-joint joint path (4 waypoints -> 3 segments,
    // exercising pass-through at the two interior waypoints).
    let configs = [
        [0.0_f64, -0.5, 0.6, 0.3, 0.8, 0.2],
        [0.2, -0.6, 0.7, 0.4, 0.7, 0.1],
        [0.4, -0.7, 0.8, 0.5, 0.6, 0.0],
        [0.5, -0.6, 0.7, 0.35, 0.7, 0.2],
    ];
    let poses: Vec<[f64; 7]> = configs
        .iter()
        .map(|config| forward(backend.as_ref(), *config))
        .collect();
    let waypoints = waypoints_from(&poses, 1.5);

    let output_dt = 0.02;
    let mut req = request(waypoints, Some(configs[0]));
    req.output_dt = output_dt;
    let response = planning::plan(&req).expect("plan");

    assert!(response.feasible);
    assert!(!response.trajectory.is_empty());
    assert!(
        !response.diagnostics.retime_rest_to_rest_fallback,
        "smooth pass-through retiming should succeed (not fall back to rest-to-rest)"
    );

    // Every sample stays within the joint position limits.
    for sample in &response.trajectory {
        let margin = backend
            .joint_limit_proximity(&sample.positions)
            .expect("limit proximity");
        assert!(
            margin >= -1e-6,
            "sample at t={:.3} violates joint limits (margin {margin:.4})",
            sample.time
        );
    }

    // Endpoints at rest; all joints arrive together at the final time.
    let first = response.trajectory.first().unwrap();
    let last = response.trajectory.last().unwrap();
    assert!(velocity_norm(first) < 1e-3, "trajectory must start at rest");
    assert!(velocity_norm(last) < 1e-3, "trajectory must end at rest");
    assert!(last.velocities.iter().all(|v| v.abs() < 1e-3));
    assert!(last.accelerations.iter().all(|a| a.abs() < 1e-3));
    assert!(
        (last.time - response.diagnostics.realized_duration).abs() < output_dt,
        "final sample time {} should match realized duration {}",
        last.time,
        response.diagnostics.realized_duration
    );

    // Intermediate waypoints are passed through with non-zero velocity (the arm
    // does not stop in the middle).
    let middle = &response.trajectory[response.trajectory.len() / 2];
    assert!(
        velocity_norm(middle) > 1e-2,
        "interior samples should have non-zero velocity (pass-through)"
    );

    // Output honors output_dt.
    for window in response.trajectory.windows(2) {
        let dt = window[1].time - window[0].time;
        assert!(
            dt > 0.0 && dt <= output_dt + 1e-9,
            "sample spacing {dt} must not exceed output_dt {output_dt}"
        );
    }
}

/// Reachable endpoints whose straight Cartesian line leaves the reachable
/// workspace (found by search): the planner must reconfigure smoothly in joint
/// space, hitting both bracketing waypoints.
const RECONFIG_A: [f64; 6] = [-2.93, -2.123, 0.926, -0.21, -0.464, -1.261];
const RECONFIG_B: [f64; 6] = [-1.132, -2.289, 0.851, -1.078, -1.431, -2.159];

#[test]
fn reconfiguration_fallback_is_smooth() {
    let backend = analytical_backend();
    let pose_a = forward(backend.as_ref(), RECONFIG_A);
    let pose_b = forward(backend.as_ref(), RECONFIG_B);
    let waypoints = waypoints_from(&[pose_a, pose_b], 3.0);

    let response = planning::plan(&request(waypoints, Some(RECONFIG_A))).expect("plan");

    assert!(response.feasible, "reconfiguration should keep it feasible");
    assert_eq!(
        response.reconfigurations.len(),
        1,
        "the workspace-exit segment must be reported as a reconfiguration"
    );
    assert_eq!(response.reconfigurations[0].between_waypoints, [0, 1]);
    assert!(!response.reconfigurations[0].joints_moved.is_empty());

    // Smooth output: no instantaneous jump above the per-sample rate budget.
    let budget = planning::DEFAULT_MAX_VELOCITY * 0.02 * 1.5;
    let worst = max_consecutive_step(&response.trajectory);
    assert!(
        worst < budget,
        "reconfiguration output must be smooth (max step {worst:.4} >= budget {budget:.4})"
    );

    // Both bracketing waypoint poses are reached.
    let first = &response.trajectory.first().unwrap().positions;
    let last = &response.trajectory.last().unwrap().positions;
    assert!(
        pose_distance(&forward(backend.as_ref(), *first), &pose_a) < 1e-3,
        "trajectory must start at waypoint 0's pose"
    );
    assert!(
        pose_distance(&forward(backend.as_ref(), *last), &pose_b) < 1e-3,
        "trajectory must end at waypoint 1's pose"
    );

    // All samples in joint limits.
    for sample in &response.trajectory {
        assert!(backend.joint_limit_proximity(&sample.positions).unwrap() >= -1e-6);
    }
}

#[test]
fn infeasible_unreachable_waypoint() {
    let backend = analytical_backend();
    let reachable = forward(backend.as_ref(), [0.0, -0.5, 0.6, 0.3, 0.8, 0.2]);
    // Far outside the arm's reach.
    let unreachable = [2.0, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0];
    let waypoints = waypoints_from(&[reachable, unreachable], 2.0);

    let response = planning::plan(&request(waypoints, None)).expect("plan");

    assert!(!response.feasible, "an unreachable waypoint is infeasible");
    assert!(response.trajectory.is_empty());
    assert!(
        !response.infeasible.is_empty(),
        "infeasibility must be reported"
    );
    // The reported pose index is the last dense pose (waypoint 1).
    let last_dense = response.diagnostics.dense_pose_count - 1;
    assert!(
        response
            .infeasible
            .iter()
            .any(|item| item.pose_index == last_dense),
        "infeasibility should point at the unreachable waypoint"
    );
}

#[test]
fn infeasible_when_deviation_disabled() {
    let backend = analytical_backend();
    let pose_a = forward(backend.as_ref(), RECONFIG_A);
    let pose_b = forward(backend.as_ref(), RECONFIG_B);
    let waypoints = waypoints_from(&[pose_a, pose_b], 3.0);

    let mut req = request(waypoints, Some(RECONFIG_A));
    req.allow_path_deviation = false;
    let response = planning::plan(&req).expect("plan");

    assert!(
        !response.feasible,
        "with deviation disabled the untrackable line is infeasible"
    );
    assert!(!response.infeasible.is_empty());
}

#[test]
fn avoid_collisions_is_unsupported() {
    let backend = analytical_backend();
    let poses = [
        forward(backend.as_ref(), [0.0, -0.5, 0.6, 0.3, 0.8, 0.2]),
        forward(backend.as_ref(), [0.2, -0.6, 0.7, 0.4, 0.7, 0.1]),
    ];
    let mut req = request(waypoints_from(&poses, 1.0), None);
    req.avoid_collisions = true;

    let error = planning::plan(&req).expect_err("avoid_collisions must error");
    assert!(matches!(error, PlanError::CollisionAvoidanceUnsupported));
    assert!(
        error
            .to_string()
            .contains("collision avoidance is not supported yet"),
        "error message should be clear: {error}"
    );
}

#[test]
fn eef_label_resolves() {
    // Reuse the EEF auto-pick idea from the replay example: labels map to the
    // mounted EEF and round-trip through the diagnostics.
    let backend = analytical_backend();
    let poses = [
        forward(backend.as_ref(), [0.0, -0.5, 0.6, 0.3, 0.8, 0.2]),
        forward(backend.as_ref(), [0.1, -0.55, 0.65, 0.35, 0.75, 0.15]),
    ];
    let response = planning::plan(&request(waypoints_from(&poses, 1.0), None)).expect("plan");
    assert_eq!(response.diagnostics.resolved_eef, "none");
}

#[test]
fn wrist_flip_alternative_dies_within_limits() {
    // Guards the candidate enumeration the search depends on: at j3 = 0.2 the
    // wrist-flip alternative is in-limit, and by j3 = 0.0 it has left the joint
    // limit, collapsing to a single candidate.
    let backend = analytical_backend();
    let mut config = [0.3, -0.5, 0.6, 0.2, 0.8, 0.2];
    let pose = Pose::from_slice(&forward(backend.as_ref(), config)).unwrap();
    let two = backend.inverse_kinematics_candidates(&pose, false).unwrap();
    assert_eq!(
        two.len(),
        2,
        "expected the generating and wrist-flip branches"
    );
    assert!(
        two.iter()
            .all(|candidate| candidate[3].abs() <= J3_LIMIT + 1e-9)
    );

    config[3] = 0.0;
    let pose = Pose::from_slice(&forward(backend.as_ref(), config)).unwrap();
    let one = backend.inverse_kinematics_candidates(&pose, false).unwrap();
    assert_eq!(
        one.len(),
        1,
        "the wrist-flip alternative should be out of limits here"
    );
}
