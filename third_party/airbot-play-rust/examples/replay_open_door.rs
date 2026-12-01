//! Offline diagnostic: replay the open-door Cartesian plan through the
//! analytical IK exactly how the websocket server would (per-tick pose target,
//! seeded from the previous solution), and report per-step joint jumps plus
//! singularity / joint-limit margins.
//!
//! Run: `cargo run --example replay_open_door` from the crate root.
//!
//! Stage endpoints are taken from
//! `policy_client_open_door_plan.py --handle-pos 0.36 0.17 0.27 --dry-run`.

// Pose literals are copied verbatim from the planner's JSON output; some happen
// to approximate FRAC_PI_2 / FRAC_1_SQRT_2 but are intentionally kept as-is.
#![allow(clippy::approx_constant)]

use airbot_play_rust::model::{ModelBackendKind, ModelRegistry, MountedEefType, Pose};
use nalgebra::{Quaternion, UnitQuaternion};

const HZ: f64 = 50.0;
const HOME_JOINTS: [f64; 6] = [0.0, 0.0, 0.0, 1.5708, 0.0, -1.5708];
const THETA3_OFFSET: f64 = 1.957526;

// (name, duration_s, start_pose, end_pose) with pose = [x,y,z, qx,qy,qz,qw].
// Only the pose-driven (IK) stages; joint-driven stages (home/retreat) skipped.
fn stages() -> Vec<(&'static str, f64, [f64; 7], [f64; 7])> {
    vec![
        (
            "pre_grasp",
            1.5,
            [0.28, 0.0, 0.22, 0.0, 0.0, 0.0, 1.0],
            [0.26, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711],
        ),
        (
            "grasp",
            0.5,
            [0.26, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711],
            [0.36, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711],
        ),
        (
            "rotate_handle",
            0.5,
            [0.36, 0.17, 0.27, 0.70711, 0.0, 0.0, 0.70711],
            [0.36, 0.17, 0.27, 1.0, 0.0, 0.0, 0.0],
        ),
        (
            "open_trajectory",
            3.98,
            [0.36, 0.17, 0.27, 1.0, 0.0, 0.0, 0.0],
            [
                0.60092, 0.1414, 0.28287, 0.99098, -0.09886, -0.07283, 0.05361,
            ],
        ),
        (
            "return_trajectory",
            3.38,
            [
                0.60092, 0.1414, 0.28287, 0.99098, -0.09886, -0.07283, 0.05361,
            ],
            [
                0.61323, 0.12981, 0.33103, 0.89639, -0.09207, -0.08681, 0.42483,
            ],
        ),
    ]
}

fn unit_quat(q: [f64; 4]) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(q[3], q[0], q[1], q[2]))
}

fn pose_lerp(a: &[f64; 7], b: &[f64; 7], u: f64) -> Pose {
    let pos = [
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + (b[2] - a[2]) * u,
    ];
    let qa = unit_quat([a[3], a[4], a[5], a[6]]);
    let qb = unit_quat([b[3], b[4], b[5], b[6]]);
    let q = qa.try_slerp(&qb, u, 1e-6).unwrap_or(qa);
    let qi = q.into_inner();
    Pose::from_components(pos, [qi.i, qi.j, qi.k, qi.w]).expect("valid pose")
}

fn max_abs_delta(a: &[f64], b: &[f64]) -> (f64, usize) {
    let mut worst = 0.0;
    let mut idx = 0;
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        let d = (x - y).abs();
        if d > worst {
            worst = d;
            idx = i;
        }
    }
    (worst, idx)
}

fn pick_eef() -> MountedEefType {
    let candidates = [
        MountedEefType::None,
        MountedEefType::E2B,
        MountedEefType::G2,
        MountedEefType::G2t,
        MountedEefType::Gt,
    ];
    let target = [0.28, 0.0, 0.22];
    let mut best = MountedEefType::None;
    let mut best_err = f64::INFINITY;
    println!("FK(home_joints) per EEF (target home pos {target:?}):");
    for eef in candidates {
        let backend = ModelRegistry::load(ModelBackendKind::PlayAnalytical, eef.clone())
            .expect("load backend");
        let pose = backend.forward_kinematics(&HOME_JOINTS).expect("fk");
        let err = ((pose.translation[0] - target[0]).powi(2)
            + (pose.translation[1] - target[1]).powi(2)
            + (pose.translation[2] - target[2]).powi(2))
        .sqrt();
        println!("  {eef:?}: pos {:?} err={err:.4}", pose.translation);
        if err < best_err {
            best_err = err;
            best = eef;
        }
    }
    println!("=> using EEF {best:?} (pos err {best_err:.4})\n");
    best
}

fn main() {
    let eef = pick_eef();
    let backend = ModelRegistry::load(ModelBackendKind::PlayAnalytical, eef).expect("load backend");

    let mut seed = HOME_JOINTS.to_vec();
    let mut worst_jump = 0.0;
    let mut worst_ctx = String::new();
    let flag = 0.3; // rad, per-tick jump worth flagging

    println!(
        "{:<18} {:>6} {:>8} {:>5} {:>9} {:>9} {:>9}",
        "stage", "t_s", "max|dq|", "joint", "|sinT5|", "|cosT3|", "jl_margin"
    );

    for (name, dur, start, end) in stages() {
        let steps = ((dur * HZ).round() as usize).max(1);
        for i in 1..=steps {
            let u = i as f64 / steps as f64;
            let t = u * dur;
            let pose = pose_lerp(&start, &end, u);
            let sol = match backend.inverse_kinematics(&pose, Some(&seed)) {
                Ok(s) => s,
                Err(e) => {
                    println!("{name:<18} {t:>6.2}  IK FAILED: {e}");
                    continue;
                }
            };
            let (dq, joint) = max_abs_delta(&sol, &seed);
            let wrist = sol[4].sin().abs();
            let elbow = (sol[2] + THETA3_OFFSET).cos().abs();
            let jl = backend.joint_limit_proximity(&sol).unwrap_or(f64::NAN);

            if dq >= flag {
                println!(
                    "{name:<18} {t:>6.2} {dq:>8.3} {joint:>5} {wrist:>9.4} {elbow:>9.4} {jl:>9.4}  <== JUMP"
                );
            }
            if dq > worst_jump {
                worst_jump = dq;
                worst_ctx = format!(
                    "stage={name} t={t:.2}s joint={joint} dq={dq:.3}rad |sinT5|={wrist:.4} |cosT3|={elbow:.4} jl_margin={jl:.4}"
                );
            }
            seed = sol;
        }
        // Stage boundary marker.
        let wrist = seed[4].sin().abs();
        let elbow = (seed[2] + THETA3_OFFSET).cos().abs();
        println!(
            "{:<18} {:>6} {:>8} {:>5} {wrist:>9.4} {elbow:>9.4} {:>9}",
            format!("[end {name}]"),
            "",
            "",
            "",
            ""
        );
    }

    println!("\nWORST PER-TICK JUMP: {worst_ctx}");
}
