import time

from piper_sdk import C_PiperInterface_V3


def main():
    # 创建使用 can0 的 SDK 对象
    piper = C_PiperInterface_V3("can0")
    try:
        # 建立通信并启动后台接收
        piper.ConnectPort(piper_init=False)
        piper.SearchPiperFirmwareVersion()

        # 接收线程需要时间等待机械臂的反馈。
        time.sleep(1.0)

        # 获取 SDK 接收到的固件版本信息
        firmware = piper.GetPiperFirmwareVersion()
        print("固件查询结果:", repr(firmware))
    finally:
        disconnect = getattr(piper, "DisconnectPort", None)
        if callable(disconnect):
            disconnect()


if __name__ == "__main__":
    main()


# 之前实测的固件查询结果: 'S-V1.9-0'
