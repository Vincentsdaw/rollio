"""Reference ranges for visualization; not verified hardware motion limits.

Joint ranges mirror piper-sdk==0.7.0a1's C_PiperParamManager defaults:
https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_param/piper_param_manager.py
Joint 6 uses that SDK's conservative legacy +/-120 degree range.
Gripper 0..0.10 m is a display envelope covering the measured 0.078680 m;
the installed SDK's 0..0.07 m default does not cover this user's gripper.
No feedback is clamped, and no motion commands are enabled by these values.
"""

ARM_POSITION_MIN = (-2.6179, 0.0, -2.967, -1.745, -1.22, -2.09439)
ARM_POSITION_MAX = (2.6179, 3.14, 0.0, 1.745, 1.22, 2.09439)
GRIPPER_DISPLAY_MIN_M = 0.0
GRIPPER_DISPLAY_MAX_M = 0.10
