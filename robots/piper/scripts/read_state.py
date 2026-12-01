import time

from piper_sdk import C_PiperInterface_V3
from rollio_device_piper.backend import read_joint_positions_rad


def main():
    # 创建与固件匹配的 SDK 对象
    piper = C_PiperInterface_V3("can0")

    try:
        # 打开通信并启动后台收发
        piper.ConnectPort()

        # 给后台接收线程一点时间, 避免读到刚启动时的默认值。
        time.sleep(0.5)

        # 每隔半秒打印一次, 共打印十次。
        for _ in range(10):
            q_rad = read_joint_positions_rad(piper)

            if q_rad is None:
                print("尚未收到有效反馈, 或反馈已经过期")
            else:
                print("关节位置 (rad):", [round(q, 6) for q in q_rad])

            gripper_feedback = piper.GetArmGripperMsgs()

            print("夹爪原始反馈:")
            print(gripper_feedback)

            age_s = time.time() - float(gripper_feedback.time_stamp)
            if gripper_feedback.time_stamp > 0 and 0 <= age_s <= 0.5:
                gripper = gripper_feedback.gripper_state

                position_m = gripper.grippers_angle * 1e-6
                torque_nm = gripper.grippers_effort * 0.001
                status = gripper.foc_status

                print(f"夹爪位置反馈: {position_m:.6f} m")
                print(f"夹爪扭矩: {torque_nm:.3f} N·m")
                print(
                    f"夹爪状态: 使能={status.driver_enable_status}, 已回零={status.homing_status}"
                )
                if not status.homing_status:
                    print("提示: 夹爪尚未回零, 位置反馈不能作为已标定的实际开度。")
            else:
                print("夹爪反馈尚未到达或已经过期")
            time.sleep(0.5)

    finally:
        disconnect = getattr(piper, "DisconnectPort", None)
        if callable(disconnect):
            disconnect()


if __name__ == "__main__":
    main()

# 关节位置 (rad): [-1.408428, -0.033249, 0.039479, 0.044733, 0.427239, -0.020665]
# 夹爪原始反馈:
# time stamp:1795769239.1474419
# Hz:200.0
# ArmMsgFeedBackGripper(
#   grippers_angle: 79450, 79.450,
#   grippers_effort: 0     0.000,
#   status_code:
#     voltage_too_low : False
#     motor_overheating: False
#     driver_overcurrent: False
#     driver_overheating: False
#     sensor_status: False
#     driver_error_status: False
#     driver_enable_status: False
#     homing_status: False

# )

# 夹爪位置反馈: 0.079450 m
# 夹爪扭矩: 0.000 N·m
# 夹爪状态: 使能=False, 已回零=False
# 提示: 夹爪尚未回零, 位置反馈不能作为已标定的实际开度。

# Joint  position range (rad)          max speed (rad/s)  max acceleration (rad/s^2)
#     1  [-2.61799, 2.61799]          3.0                0.5
#     2  [0.00000, 3.14159]           3.0                0.5
#     3  [-2.96706, 0.00000]          3.0                0.5
#     4  [-1.74533, 1.74533]          3.0                0.5
#     5  [-1.22173, 1.22173]          3.0                0.5
#     6  [-2.96706, 2.96706]          3.0                0.5
