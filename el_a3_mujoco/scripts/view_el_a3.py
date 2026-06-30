#!/usr/bin/env python3
"""MuJoCo 最小可视化 demo：加载 EL-A3 URDF 并做简单关节摆动。"""

from pathlib import Path
import math
import time

import mujoco
import mujoco.viewer

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets"
URDF_PATH = ASSET_DIR / "el_a3_mujoco.urdf"


def main() -> None:
    if not URDF_PATH.exists():
        raise FileNotFoundError(f"找不到 {URDF_PATH}，请先运行 scripts/prepare_urdf.py")

    model = mujoco.MjModel.from_xml_path(str(URDF_PATH))
    data = mujoco.MjData(model)

    print("模型加载成功")
    print(f"nq={model.nq}, nv={model.nv}, nu={model.nu}, njnt={model.njnt}")
    print("关节列表：")
    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        print(f"  {i}: {name}")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start = time.time()
        while viewer.is_running():
            t = time.time() - start

            # URDF 没定义 actuator，这里直接写 qpos 做可视化验证，不代表物理控制器。
            if model.nq >= 6:
                data.qpos[0] = 0.35 * math.sin(t)
                data.qpos[1] = 1.0 + 0.25 * math.sin(0.7 * t)
                data.qpos[2] = -1.2 + 0.25 * math.sin(0.9 * t)
                data.qpos[3] = 0.25 * math.sin(1.1 * t)
                data.qpos[4] = 0.25 * math.sin(1.3 * t)
                data.qpos[5] = 0.25 * math.sin(1.5 * t)

            mujoco.mj_forward(model, data)
            viewer.sync()
            time.sleep(0.01)


if __name__ == "__main__":
    main()
