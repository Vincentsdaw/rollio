//! Shared core for the two cmd-family device drivers.
//!
//! - `rollio-device-cmd` exposes a WebSocket interface for the algorithm.
//! - `rollio-device-cmd-native` exposes plain iceoryx2 topics.
//!
//! Both share the configuration schema (`ObservationSource`), a unified
//! manifest describing channels + observation topics, and helpers that
//! synthesize `value_limits` for the `query --json` response.

pub mod config;
pub mod ipc;
pub mod manifest;
pub mod state_kind;

use rollio_types::config::{
    DirectJointCompatibility, DirectJointCompatibilityPeer, RobotStateKind,
};

pub const DRIVER_CMD: &str = "cmd";
pub const DRIVER_CMD_NATIVE: &str = "cmd-native";

/// Driver name of the airbot-play arm — the only peer that teleops with cmd
/// today. Kept here so both bin crates and the setup wizard refer to the same
/// string when populating `direct_joint_compatibility`.
pub const AIRBOT_PLAY_DRIVER: &str = "airbot-play";
pub const AIRBOT_PLAY_ARM_CHANNEL_TYPE: &str = "arm";
pub const AGX_NERO_DRIVER: &str = "agx-nero";
pub const AGX_NERO_ARM_CHANNEL_TYPE: &str = "arm";

/// Channel-type vocabulary the cmd devices expose. The string form is what
/// lands in `channel.channel_type` and what the pairing validator matches on,
/// so both the setup wizard's cycle handler and the binary's `query --json`
/// must agree.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportedChannelType {
    /// Joint-position channel with a configurable DoF. Compatible with
    /// airbot-play and AGX Nero `arm` channels for DirectJoint teleop.
    Joint,
    /// End-effector pose channel (no DoF, no DirectJoint compatibility).
    Endpose,
}

impl SupportedChannelType {
    pub const ALL: &'static [SupportedChannelType] = &[Self::Joint, Self::Endpose];

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Joint => "joint",
            Self::Endpose => "endpose",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "joint" => Some(Self::Joint),
            "endpose" => Some(Self::Endpose),
            _ => None,
        }
    }

    /// State kind a channel of this type publishes. The subpanel uses this to
    /// keep `publish_states` consistent when the operator cycles the type.
    pub fn publish_state_kind(self) -> RobotStateKind {
        match self {
            Self::Joint => RobotStateKind::JointPosition,
            Self::Endpose => RobotStateKind::EndEffectorPose,
        }
    }

    /// `DirectJointCompatibility` the cmd channel should advertise for this
    /// type. Endpose channels have no DirectJoint peers (the pairing policy
    /// is irrelevant); joint channels whitelist the arm drivers whose query
    /// metadata explicitly opts into cmd-driven joint targets.
    pub fn direct_joint_compatibility(self) -> DirectJointCompatibility {
        match self {
            Self::Joint => DirectJointCompatibility {
                can_lead: vec![
                    DirectJointCompatibilityPeer {
                        driver: AIRBOT_PLAY_DRIVER.into(),
                        channel_type: AIRBOT_PLAY_ARM_CHANNEL_TYPE.into(),
                    },
                    DirectJointCompatibilityPeer {
                        driver: AGX_NERO_DRIVER.into(),
                        channel_type: AGX_NERO_ARM_CHANNEL_TYPE.into(),
                    },
                ],
                can_follow: vec![DirectJointCompatibilityPeer {
                    driver: AIRBOT_PLAY_DRIVER.into(),
                    channel_type: AIRBOT_PLAY_ARM_CHANNEL_TYPE.into(),
                }],
            },
            Self::Endpose => DirectJointCompatibility::default(),
        }
    }
}

/// Compatibility peers airbot-play's arm channel should add to its
/// `can_lead` / `can_follow` so the cross-driver whitelist is two-sided.
pub fn airbot_arm_peers_for_cmd() -> Vec<DirectJointCompatibilityPeer> {
    vec![
        DirectJointCompatibilityPeer {
            driver: DRIVER_CMD.into(),
            channel_type: SupportedChannelType::Joint.as_str().into(),
        },
        DirectJointCompatibilityPeer {
            driver: DRIVER_CMD_NATIVE.into(),
            channel_type: SupportedChannelType::Joint.as_str().into(),
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_channel_can_lead_agx_nero_arm() {
        let compatibility = SupportedChannelType::Joint.direct_joint_compatibility();
        let nero = DirectJointCompatibilityPeer {
            driver: AGX_NERO_DRIVER.into(),
            channel_type: AGX_NERO_ARM_CHANNEL_TYPE.into(),
        };

        assert!(compatibility.can_lead.contains(&nero));
        assert!(!compatibility.can_follow.contains(&nero));
    }
}
