#!/usr/bin/env python3
"""从 EL-A3 URDF 生成带 position actuator 的 MuJoCo MJCF。"""

from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco

ASSET_DIR = Path(__file__).resolve().parents[1] / "assets"
URDF_PATH = ASSET_DIR / "el_a3_mujoco.urdf"
RAW_MJCF = ASSET_DIR / "el_a3_raw.xml"
ACTUATED_MJCF = ASSET_DIR / "el_a3_actuated.xml"
JOINTS = ["L1_joint", "L2_joint", "L3_joint", "L4_joint", "L5_joint", "L6_joint", "L7_joint"]

# 从 URDF limit 抄过来的关节限位，单位 rad。
CTRL_RANGES = {
    "L1_joint": (-2.79253, 2.79253),
    "L2_joint": (0.0, 3.66519),
    "L3_joint": (-4.01426, 0.0),
    "L4_joint": (-1.0472, 1.5708),
    "L5_joint": (-1.5708, 1.5708),
    "L6_joint": (-1.5708, 1.5708),
    "L7_joint": (-1.5708, 1.5708),
}

# kp 是仿真位置伺服刚度，不等于真机电机 Kp。先取保守值。
KP = {
    "L1_joint": 60,
    "L2_joint": 60,
    "L3_joint": 60,
    "L4_joint": 30,
    "L5_joint": 30,
    "L6_joint": 30,
    "L7_joint": 15,
}


def export_raw_mjcf() -> None:
    model = mujoco.MjModel.from_xml_path(str(URDF_PATH))
    mujoco.mj_saveLastXML(str(RAW_MJCF), model)


def add_actuators() -> None:
    tree = ET.parse(RAW_MJCF)
    root = tree.getroot()

    existing = root.find("actuator")
    if existing is not None:
        root.remove(existing)

    actuator = ET.SubElement(root, "actuator")
    for joint in JOINTS:
        lo, hi = CTRL_RANGES[joint]
        ET.SubElement(
            actuator,
            "position",
            {
                "name": f"{joint}_pos",
                "joint": joint,
                "kp": str(KP[joint]),
                "ctrllimited": "true",
                "ctrlrange": f"{lo} {hi}",
            },
        )

    tree.write(ACTUATED_MJCF, encoding="utf-8", xml_declaration=True)
    print(f"generated: {ACTUATED_MJCF}")


def main() -> None:
    if not URDF_PATH.exists():
        raise FileNotFoundError(f"找不到 {URDF_PATH}，请先运行 prepare_urdf.py")
    export_raw_mjcf()
    add_actuators()

    model = mujoco.MjModel.from_xml_path(str(ACTUATED_MJCF))
    print(f"loaded actuated model: nq={model.nq}, nv={model.nv}, nu={model.nu}, njnt={model.njnt}")


if __name__ == "__main__":
    main()
