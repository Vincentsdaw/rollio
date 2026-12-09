# 开发中的第一版说明
from typing import Any

from . import (
    ARM_DOF,
    DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
    DEFAULT_ARM_CONTROLLER,
    DEVICE_LABEL,
    DRIVER_NAME,
)
from .kinematics import END_FRAME, GRIPPER_TCP_DEPTH_M
from .limits import ARM_POSITION_MAX, ARM_POSITION_MIN, GRIPPER_DISPLAY_MAX_M, GRIPPER_DISPLAY_MIN_M


def build_device_query_response(device_id: str) -> dict[str, Any]:
    """生成 Rollio 设备说明。此过程不连接 CAN。"""
    return {
        "driver": DRIVER_NAME,
        "devices": [
            {
                "id": device_id,
                "device_class": DRIVER_NAME,
                "device_label": DEVICE_LABEL,
                "default_device_name": "piper",
                "optional_info": {
                    "interface": device_id,
                    "transport": "can",
                },
                "channels": [
                    {
                        "channel_type": "arm",
                        "kind": "robot",
                        "available": True,
                        "channel_label": DEVICE_LABEL,
                        "default_name": "piper_arm",
                        "dof": ARM_DOF,
                        "default_control_frequency_hz": float(DEFAULT_ARM_COMMAND_FREQUENCY_HZ),
                        "modes": ["disabled", "command-following"],
                        "profiles": [],
                        "supported_states": ["joint_position", "end_effector_pose"],
                        "supported_commands": ["joint_position", "end_pose"],
                        "supports_fk": True,
                        "supports_ik": True,
                        "direct_joint_compatibility": {
                            "can_lead": [],
                            "can_follow": [],
                        },
                        "defaults": {},
                        "value_limits": [
                            {
                                "state_kind": "joint_position",
                                "min": list(ARM_POSITION_MIN),
                                "max": list(ARM_POSITION_MAX),
                            }
                        ],
                        # Joint limits for the 200 Hz Ruckig route. Velocity caps at
                        # 1.5 rad/s, above the 30 Hz dataset P99 of 1.24 rad/s.
                        # Firmware uses 0.01 rad/s² per count, so raw=500 means
                        # 5.0 rad/s². The old 0.001 scale gave 0.5 rad/s².
                        # Use 60% of the firmware reference to reduce tracking lag.
                        # Cap jerk at 30 rad/s³ to smooth policy chunk transitions.
                        "motion_limits": {
                            "max_velocity": [1.5] * ARM_DOF,
                            "max_acceleration": [3.0] * ARM_DOF,
                            "max_jerk": [30.0] * ARM_DOF,
                            "max_tracking_error": [0.25] * ARM_DOF,
                            "cartesian": {
                                "max_linear_velocity": 1.0,
                                "max_linear_acceleration": 10.0,
                                "max_linear_jerk": 100.0,
                                "max_angular_velocity": 2.0,
                                "max_angular_acceleration": 20.0,
                                "max_angular_jerk": 200.0,
                                "max_linear_tracking_error": 0.05,
                                "max_angular_tracking_error": 0.1,
                            },
                        },
                        "optional_info": {
                            "value_limits_source": "SDK default reference; not verified hardware limits",
                            "fk_model_profile": "piper_S-V1.6-3_and_later",
                            "pose_base_frame": "base_link",
                            "pose_end_frame": END_FRAME,
                            "tcp_offset_local_z_m": GRIPPER_TCP_DEPTH_M,
                            "pose_definition": "xyz in m, quaternion xyzw; fixed gripper TCP",
                            "fk_validation": "offline tests + historical field comparison at link6; new TCP not field-validated",
                            "standalone_ik": "ik / move-pose CLI; opt-in run consumes end_pose via the same IK/cache/controller",
                            "motion_requirements": "[motion] enabled=true and absolute limits_report; live report must match; allow_enable defaults false",
                            "runtime_validation": "joint and link6 Cartesian IPC motion field-observed; xrobot group awaits field validation",
                            "ik_validation": "+Z 30 mm IPC request: measured-q FK travel +29.481 mm; link6",
                            "standalone_position_controllers": ["move_j", "js"],
                            "standalone_default_controller": DEFAULT_ARM_CONTROLLER,
                            "js_validation": "joint and Cartesian following observed; general status cannot acknowledge JS flag",
                        },
                    },
                    {
                        "channel_type": "gripper",
                        "kind": "robot",
                        "available": True,
                        "channel_label": f"{DEVICE_LABEL} gripper",
                        "default_name": "piper_gripper",
                        "dof": 1,
                        "default_control_frequency_hz": float(DEFAULT_ARM_COMMAND_FREQUENCY_HZ),
                        "modes": ["disabled", "command-following"],
                        "profiles": [],
                        # SDK 行程已由用户实测确认与指间距匹配。单位为米。
                        "supported_states": ["parallel_position"],
                        "supported_commands": ["parallel_position"],
                        "supports_fk": False,
                        "supports_ik": False,
                        "direct_joint_compatibility": {
                            "can_lead": [],
                            "can_follow": [],
                        },
                        "defaults": {},
                        "value_limits": [
                            {
                                "state_kind": "parallel_position",
                                "min": [GRIPPER_DISPLAY_MIN_M],
                                "max": [GRIPPER_DISPLAY_MAX_M],
                            }
                        ],
                        # Same parallel-route startup alignment tuning as Nero.
                        "motion_limits": {
                            "max_velocity": [0.5],
                            "max_acceleration": [5.0],
                            "max_jerk": [50.0],
                            "max_tracking_error": [0.02],
                        },
                        "optional_info": {
                            "value_limits_source": "display only; writes use live-checked reported stroke",
                            "motion_requirements": "opt in with motion.gripper_effort_nm; width command enables gripper",
                            "effort_unit": "N m, not fingertip force",
                        },
                    },
                ],
            }
        ],
    }
