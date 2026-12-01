mod client;
pub mod e2;
pub mod g2;
pub mod g2t;
pub mod gt;
mod runtime;

use crate::model::MountedEefType;
use serde::{Deserialize, Serialize};

/// Motor-space MIT gains for an actuated end effector (hold loop + Rollio defaults).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DefaultMitGains {
    pub kp: f64,
    pub kd: f64,
}

/// Single source of truth for per-EEF MIT gains. Constants live in each gripper
/// module (`g2::DEFAULT_MIT_KP`, `g2t::DEFAULT_MIT_KP`, …) and are reused by
/// the Rollio device driver for probe metadata and runtime command defaults.
pub fn default_mit_gains_for(mounted: &MountedEefType) -> DefaultMitGains {
    match mounted {
        MountedEefType::G2 => DefaultMitGains {
            kp: g2::DEFAULT_MIT_KP,
            kd: g2::DEFAULT_MIT_KD,
        },
        MountedEefType::G2t => DefaultMitGains {
            kp: g2t::DEFAULT_MIT_KP,
            kd: g2t::DEFAULT_MIT_KD,
        },
        MountedEefType::Gt => DefaultMitGains {
            kp: gt::DEFAULT_MIT_KP,
            kd: gt::DEFAULT_MIT_KD,
        },
        MountedEefType::E2B | MountedEefType::None | MountedEefType::Other(_) => {
            DefaultMitGains { kp: 0.0, kd: 0.0 }
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum EefState {
    Disabled,
    Enabled,
    FreeDrive,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SingleEefFeedback {
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
    pub valid: bool,
    /// UNIX-epoch microseconds at the moment the EEF CAN motor snapshot
    /// landed inside `feedback_from_motor_state`. Mirrors
    /// `ArmJointFeedback.timestamp_micros` so downstream consumers can
    /// align EEF samples with arm samples on the same time axis.
    pub timestamp_micros: u128,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SingleEefCommand {
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
    pub mit_kp: f64,
    pub mit_kd: f64,
    pub current_threshold: f64,
}

impl Default for SingleEefCommand {
    fn default() -> Self {
        Self {
            position: 0.0,
            velocity: 0.0,
            effort: 0.0,
            mit_kp: 0.0,
            mit_kd: 0.0,
            current_threshold: 0.0,
        }
    }
}

pub use client::EefClient;
pub use e2::{E2, E2Error};
pub use g2::{G2, G2CommandMode, G2Error};
pub use g2t::{DEFAULT_PVT_CURRENT_THRESHOLD, DEFAULT_PVT_VELOCITY, G2t, G2tCommandMode, G2tError};
pub use gt::{Gt, GtError};
pub use runtime::{
    EefRuntime, EefRuntimeError, EefRuntimeProfile, default_motor_id_for_eef, eef_motor_id_for,
    spawn_eef_runtime_task,
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::MountedEefType;

    #[test]
    fn default_mit_gains_match_module_constants() {
        assert_eq!(
            default_mit_gains_for(&MountedEefType::G2),
            DefaultMitGains {
                kp: g2::DEFAULT_MIT_KP,
                kd: g2::DEFAULT_MIT_KD,
            }
        );
        assert_eq!(
            default_mit_gains_for(&MountedEefType::G2t),
            DefaultMitGains {
                kp: g2t::DEFAULT_MIT_KP,
                kd: g2t::DEFAULT_MIT_KD,
            }
        );
        assert_eq!(
            default_mit_gains_for(&MountedEefType::E2B),
            DefaultMitGains { kp: 0.0, kd: 0.0 }
        );
    }
}
