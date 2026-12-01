//! Conversions and defaults for `RobotStateKind` used by both cmd drivers.

use rollio_types::config::{CartesianMotionLimits, MotionLimits, RobotStateKind};

pub fn parse_state_kind(s: &str) -> Option<RobotStateKind> {
    Some(match s {
        "joint_position" => RobotStateKind::JointPosition,
        "joint_velocity" => RobotStateKind::JointVelocity,
        "joint_effort" => RobotStateKind::JointEffort,
        "end_effector_pose" => RobotStateKind::EndEffectorPose,
        "end_effector_twist" => RobotStateKind::EndEffectorTwist,
        "end_effector_wrench" => RobotStateKind::EndEffectorWrench,
        "parallel_position" => RobotStateKind::ParallelPosition,
        "parallel_velocity" => RobotStateKind::ParallelVelocity,
        "parallel_effort" => RobotStateKind::ParallelEffort,
        _ => return None,
    })
}

/// Default (min, max) value limits for the synthesized `query --json` response.
/// Both cmd binaries use this when the operator has not specified explicit
/// `[[devices.channels.value_limits]]` blocks in the config.
pub fn state_kind_default_limits(state: RobotStateKind, dof: u32) -> (Vec<f64>, Vec<f64>) {
    let n = state.value_len(dof) as usize;
    match state {
        RobotStateKind::JointPosition => (
            vec![-std::f64::consts::PI; n],
            vec![std::f64::consts::PI; n],
        ),
        RobotStateKind::JointVelocity => (vec![-10.0; n], vec![10.0; n]),
        RobotStateKind::JointEffort => (vec![-100.0; n], vec![100.0; n]),
        RobotStateKind::EndEffectorPose => (
            vec![-2.0, -2.0, -2.0, -1.0, -1.0, -1.0, -1.0],
            vec![2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 1.0],
        ),
        RobotStateKind::EndEffectorTwist | RobotStateKind::EndEffectorWrench => {
            (vec![-10.0; n], vec![10.0; n])
        }
        RobotStateKind::ParallelPosition => (vec![0.0; n], vec![0.1; n]),
        RobotStateKind::ParallelVelocity | RobotStateKind::ParallelEffort => {
            (vec![-1.0; n], vec![1.0; n])
        }
        _ => (Vec::new(), Vec::new()),
    }
}

/// Conservative cartesian (end-effector) motion limits used by virtual /
/// synthesized robot channels that advertise an end-effector pose.
pub fn default_cartesian_motion_limits() -> CartesianMotionLimits {
    CartesianMotionLimits {
        max_linear_velocity: 1.0,
        max_linear_acceleration: 10.0,
        max_linear_jerk: 100.0,
        max_angular_velocity: 2.0,
        max_angular_acceleration: 20.0,
        max_angular_jerk: 200.0,
        max_linear_tracking_error: 0.05,
        max_angular_tracking_error: 0.1,
    }
}

/// Synthesize conservative per-DoF `MotionLimits` for a robot channel that
/// does not expose real hardware limits (the virtual cmd drivers, the
/// pseudo driver). Joint channels get rad-based limits, parallel (gripper)
/// channels get metre-based limits, and any channel that publishes an
/// end-effector pose additionally gets cartesian limits.
pub fn channel_default_motion_limits(dof: u32, states: &[RobotStateKind]) -> MotionLimits {
    let has_joint = states.iter().any(|state| {
        matches!(
            state,
            RobotStateKind::JointPosition
                | RobotStateKind::JointVelocity
                | RobotStateKind::JointEffort
        )
    });
    let has_parallel = states.iter().any(|state| {
        matches!(
            state,
            RobotStateKind::ParallelPosition
                | RobotStateKind::ParallelVelocity
                | RobotStateKind::ParallelEffort
        )
    });
    let dof = dof as usize;
    // Treat the channel as parallel only when it has parallel states and no
    // joint states (an arm that also exposes a gripper state is still a
    // joint channel for trajectory purposes).
    let mut limits = if has_parallel && !has_joint {
        // metre / metre-per-second-squared / ... bounds for a linear gripper.
        MotionLimits::uniform(dof, 0.5, 5.0, 50.0, 0.02)
    } else {
        // radian bounds for a joint arm.
        MotionLimits::uniform(dof, std::f64::consts::PI, 20.0, 200.0, 0.25)
    };
    if states.contains(&RobotStateKind::EndEffectorPose) {
        limits = limits.with_cartesian(default_cartesian_motion_limits());
    }
    limits
}
