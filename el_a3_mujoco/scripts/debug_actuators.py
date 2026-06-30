#!/usr/bin/env python3
"""调试 MuJoCo actuator 与关节映射。"""

from pathlib import Path

import mujoco
import numpy as np

MODEL_PATH = Path(__file__).resolve().parents[1] / "assets" / "el_a3_actuated.xml"


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    print("=== joints ===")
    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        qadr = model.jnt_qposadr[i]
        dadr = model.jnt_dofadr[i]
        axis = model.jnt_axis[i]
        rng = model.jnt_range[i]
        print(f"joint[{i}] {name}: qposadr={qadr}, dofadr={dadr}, axis={axis}, range={rng}")

    print("\n=== actuators ===")
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        trntype = model.actuator_trntype[i]
        trnid = model.actuator_trnid[i]
        ctrlrange = model.actuator_ctrlrange[i]
        gear = model.actuator_gear[i]
        print(f"act[{i}] {name}: trntype={trntype}, trnid={trnid}, ctrlrange={ctrlrange}, gear={gear}")

    print("\n=== one step L1 test ===")
    data.qpos[:7] = np.array([0.0, 1.2, -1.4, 0.0, 0.0, 0.0, 0.0])
    data.ctrl[:7] = np.array([0.8, 1.2, -1.4, 0.0, 0.0, 0.0, 0.0])
    mujoco.mj_forward(model, data)

    print("before qpos", np.round(data.qpos[:7], 6))
    print("ctrl", np.round(data.ctrl[:7], 6))
    print("qfrc_actuator before step", np.round(data.qfrc_actuator[:7], 6))

    for _ in range(10):
        mujoco.mj_step(model, data)

    print("after qpos", np.round(data.qpos[:7], 6))
    print("qvel", np.round(data.qvel[:7], 6))
    print("qfrc_actuator after step", np.round(data.qfrc_actuator[:7], 6))
    print("qfrc_constraint", np.round(data.qfrc_constraint[:7], 6))


if __name__ == "__main__":
    main()
