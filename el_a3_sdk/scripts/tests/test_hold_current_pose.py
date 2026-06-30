#!/usr/bin/env python3
"""安全测试：低刚度保持当前姿态。"""

import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from el_a3_sdk import ELA3Interface, LogLevel


L1_OFFSET = 2.0 * math.pi
JOINT_LIMITS = [
    (-2.79253, 2.79253),
    (0.0, 3.66519),
    (-4.01426, 0.0),
    (-1.5708, 1.5708),
    (-1.5708, 1.5708),
    (-1.5708, 1.5708),
]


def deg(values):
    return [round(v * 180.0 / math.pi, 2) for v in values]


def check_limits(q):
    ok = True
    for i, (value, (lo, hi)) in enumerate(zip(q, JOINT_LIMITS), start=1):
        margin = 0.05
        if value < lo - margin or value > hi + margin:
            print(f"[WARN] L{i} 超出限位: {value:.3f} rad ({value * 180 / math.pi:.1f}°), limit=({lo:.3f}, {hi:.3f})")
            ok = False
    return ok


def main():
    parser = argparse.ArgumentParser(description="低刚度保持当前姿态测试")
    parser.add_argument("--can", default="can0")
    parser.add_argument("--kp", type=float, default=10.0)
    parser.add_argument("--kd", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=50.0)
    args = parser.parse_args()

    arm = ELA3Interface(
        can_name=args.can,
        joint_offsets={1: L1_OFFSET},
        logger_level=LogLevel.INFO,
    )

    shutdown = False

    def on_signal(_sig, _frame):
        nonlocal shutdown
        shutdown = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    if not arm.ConnectPort():
        print("ConnectPort failed")
        return 1

    try:
        arm.EnableArm()
        time.sleep(0.5)

        q = arm.GetArmJointMsgs().to_list(include_gripper=False)
        print("当前关节角(deg):", deg(q))
        if not check_limits(q):
            print("存在超限关节，为安全起见不进入位置保持。")
            return 1

        print(f"进入低刚度位置保持：kp={args.kp}, kd={args.kd}, rate={args.rate}Hz")
        print("用手轻推机械臂应感觉到阻尼/回正趋势。按 Ctrl+C 退出。")

        dt = 1.0 / args.rate
        next_print = time.time()
        while not shutdown:
            arm.JointCtrl(*q, kp=args.kp, kd=args.kd)
            now = time.time()
            if now >= next_print:
                fb = arm.GetArmJointMsgs().to_list(include_gripper=False)
                print("反馈(deg):", deg(fb), "FPS=", round(arm.GetCanFps(), 1))
                next_print = now + 1.0
            time.sleep(dt)

        print("\n退出位置保持")
    finally:
        arm.DisableArm()
        arm.DisconnectPort()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
