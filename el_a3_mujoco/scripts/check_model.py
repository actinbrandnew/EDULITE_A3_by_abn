#!/usr/bin/env python3
from pathlib import Path
import mujoco

p = Path(__file__).resolve().parents[1] / "assets" / "el_a3_mujoco.urdf"
model = mujoco.MjModel.from_xml_path(str(p))
print("loaded", p)
print("nq", model.nq, "nv", model.nv, "nu", model.nu, "njnt", model.njnt)
for i in range(model.njnt):
    print(i, mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i))
