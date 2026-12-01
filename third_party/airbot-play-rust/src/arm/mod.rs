pub mod command_slot;
pub mod play;

pub use command_slot::{ARM_DOF, CommandSlot, CommandSlotError, JointTarget};
pub use crate::model::{PLAY_ARM_JOINT_POSITION_MAX, PLAY_ARM_JOINT_POSITION_MIN};
pub use play::{
    ArmJointFeedback, ArmState, PlayArm, PlayArmError, DEFAULT_FOLLOWING_KD, DEFAULT_FOLLOWING_KP,
};
