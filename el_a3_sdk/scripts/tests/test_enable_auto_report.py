#!/usr/bin/env python3
"""安全测试：开启电机主动上报并打印实时关节反馈。"""

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from el_a3_sdk import ELA3Interface, LogLevel
from el_a3_sdk.protocol import CommType


def set_auto_report(arm: ELA3Interface, motor_id: int, enable: bool) -> bool:
    driver = arm._driver
    can_id = driver._build_extended_can_id(CommType.SET_AUTO_REPORT, driver.host_can_id, motor_id)
    data = bytes([1 if enable else 0]) + bytes(7)
    return driver._send_frame(can_id, data)


def main() -> None:
    arm = ELA3Interface(can_name="can0", logger_level=LogLevel.INFO)
    if not arm.ConnectPort():
        print("ConnectPort failed")
        return

    try:
        print("开启 1~7 号电机主动上报（不保存到 Flash）...")
        for mid in range(1, 8):
            ok = set_auto_report(arm, mid, True)
            print(f"  motor {mid}: {'OK' if ok else 'FAIL'}")
            time.sleep(0.02)

        time.sleep(1.2)
        print("\n实时反馈：")
        for _ in range(10):
            joints = arm.GetArmJointMsgs().to_list(include_gripper=True)
            deg = [round(v * 180.0 / math.pi, 2) for v in joints]
            print(f"deg={deg}  FPS={arm.GetCanFps():.1f}")
            time.sleep(0.5)
    finally:
        print("\n关闭主动上报并断开...")
        for mid in range(1, 8):
            set_auto_report(arm, mid, False)
            time.sleep(0.02)
        arm.DisconnectPort()


if __name__ == "__main__":
    main()
