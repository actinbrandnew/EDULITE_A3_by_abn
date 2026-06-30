#!/usr/bin/env python3
"""MuJoCo position actuator 控制 demo。"""

from pathlib import Path
import math
import time

import mujoco
import mujoco.viewer

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets"
MJCF_PATH = ASSET_DIR / "el_a3_actuated.xml"

# 一个安全的中间姿态，单位 rad。L2/L3 的零点范围比较特殊，因此不用全 0。
HOME_Q = [0.0, 1.2, -1.4, 0.0, 0.0, 0.0, 0.0]


def smooth_target(t: float) -> list[float]:
    """生成随时间变化的目标关节角。"""
    return [
        0.35 * math.sin(0.7 * t),
        1.2 + 0.25 * math.sin(0.5 * t),
        -1.4 + 0.25 * math.sin(0.6 * t),
        0.35 * math.sin(0.9 * t),
        0.35 * math.sin(1.1 * t),
        0.35 * math.sin(1.3 * t),
        1.2 * math.sin(0.8 * t),
    ]


def main() -> None:
    if not MJCF_PATH.exists():
        raise FileNotFoundError(f"找不到 {MJCF_PATH}，请先运行 make_actuated_mjcf.py")

    model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
    data = mujoco.MjData(model)

    print("带 actuator 的模型加载成功")
    print(f"nq={model.nq}, nv={model.nv}, nu={model.nu}, njnt={model.njnt}")

    data.qpos[:7] = HOME_Q
    data.ctrl[:7] = HOME_Q
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start = time.time()
        last_print = start

        while viewer.is_running():
            now = time.time()
            t = now - start

            target = smooth_target(t)
            data.ctrl[:7] = target

            mujoco.mj_step(model, data)
            viewer.sync()

            if now - last_print > 1.0:
                q = [round(float(v), 3) for v in data.qpos[: model.nq]]
                u = [round(float(v), 3) for v in data.ctrl[: model.nu]]
                print(f"qpos={q} ctrl={u}")
                last_print = now

            time.sleep(0.002)


if __name__ == "__main__":
    main()
