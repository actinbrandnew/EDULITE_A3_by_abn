#!/usr/bin/env python3
"""生成 MuJoCo 可直接加载的 EL-A3 URDF。"""

from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1].parent
SRC_URDF = REPO_ROOT / "el_a3_sdk" / "resources" / "urdf" / "el_a3.urdf"
SRC_MESH_DIR = REPO_ROOT / "el_a3_sdk" / "resources" / "meshes"
ASSET_DIR = REPO_ROOT / "el_a3_mujoco" / "assets"
DST_MESH_DIR = ASSET_DIR / "meshes"
DST_URDF = ASSET_DIR / "el_a3_mujoco.urdf"


def strip_ros2_control(root: ET.Element) -> None:
    for child in list(root):
        if child.tag == "ros2_control":
            root.remove(child)


def rewrite_mesh_paths(root: ET.Element) -> None:
    prefix = "package://el_a3_description/meshes/"
    for mesh in root.iter("mesh"):
        filename = mesh.attrib.get("filename", "")
        if filename.startswith(prefix):
            mesh.attrib["filename"] = "meshes/" + filename[len(prefix):]


def move_jaw_mesh_to_gripper_link(root: ET.Element) -> None:
    """把 jaw.stl 从 wrist link 移到 L7_joint 的 child link。

    原始 URDF 中 jaw.stl 挂在 l5_l6_urdf_asm 上，导致 L7_joint 转动时
    gripper_link 是空 link，viewer 看不到夹爪运动。这里仅修改 MuJoCo
    专用 URDF，不影响原始 SDK/ROS 模型。
    """
    wrist = root.find("./link[@name='l5_l6_urdf_asm']")
    gripper = root.find("./link[@name='gripper_link']")
    if wrist is None or gripper is None:
        raise RuntimeError("找不到 l5_l6_urdf_asm 或 gripper_link")

    moved = []
    for tag in ("visual", "collision"):
        for elem in list(wrist.findall(tag)):
            mesh = elem.find("./geometry/mesh")
            if mesh is not None and mesh.attrib.get("filename", "").endswith("jaw.stl"):
                wrist.remove(elem)
                moved.append(elem)

    if not moved:
        raise RuntimeError("没有在 l5_l6_urdf_asm 中找到 jaw.stl")

    # jaw 原先相对 l5_l6_urdf_asm 的 z 偏移是 -0.0755；
    # gripper_link 已经通过 L7_joint 相对 l5_l6_urdf_asm 偏移 -0.074，
    # 所以移动到 gripper_link 后 local z 应约为 -0.0015，才能保持原始贴合位置。
    for elem in moved:
        origin = elem.find("origin")
        if origin is not None:
            origin.attrib["xyz"] = "0 0 -0.0015"
        gripper.append(elem)


def copy_meshes() -> None:
    DST_MESH_DIR.mkdir(parents=True, exist_ok=True)
    for mesh in SRC_MESH_DIR.glob("*.stl"):
        shutil.copy2(mesh, DST_MESH_DIR / mesh.name)


def main() -> None:
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    copy_meshes()

    tree = ET.parse(SRC_URDF)
    root = tree.getroot()
    strip_ros2_control(root)
    rewrite_mesh_paths(root)
    move_jaw_mesh_to_gripper_link(root)
    tree.write(DST_URDF, encoding="utf-8", xml_declaration=True)
    print(f"generated: {DST_URDF}")


if __name__ == "__main__":
    main()
