#!/usr/bin/env python3
"""用统一 RobotArm 接口控制 EL-A3 MuJoCo 模型。"""

from pathlib import Path
import math
import sys
import time

import mujoco.viewer
import numpy as np

PROJECT_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = PROJECT_DIR.parent
sys.path.insert(0, str(PROJECT_DIR))

from robots import MujocoArm  # noqa: E402

MODEL_PATH = PROJECT_DIR / "assets" / "el_a3_actuated.xml"
HOME_Q = np.array([0.0, 1.2, -1.4, 0.0, 0.0, 0.0, 0.0], dtype=float)


def make_target(t: float) -> np.ndarray:
    return np.array(
        [
            0.35 * math.sin(0.7 * t),
            1.2 + 0.25 * math.sin(0.5 * t),
            -1.4 + 0.25 * math.sin(0.6 * t),
            0.35 * math.sin(0.9 * t),
            0.35 * math.sin(1.1 * t),
            0.35 * math.sin(1.3 * t),
            0.5 * math.sin(0.8 * t),
        ],
        dtype=float,
    )


def main() -> None:
    robot = MujocoArm(MODEL_PATH, home_qpos=HOME_Q, frame_skip=2)
    state = robot.reset()
    print("RobotArm 接口测试启动")
    print(f"初始 qpos={np.round(state.position, 3).tolist()}")

    with mujoco.viewer.launch_passive(robot.model, robot.data) as viewer:
        start = time.time()
        last_print = start

        while viewer.is_running():
            now = time.time()
            t = now - start

            target = make_target(t)
            robot.command_joints(target)
            state = robot.step()
            viewer.sync()

            if now - last_print > 1.0:
                print(
                    "qpos=",
                    np.round(state.position, 3).tolist(),
                    " target=",
                    np.round(target, 3).tolist(),
                )
                last_print = now

            time.sleep(0.002)


if __name__ == "__main__":
    main()
