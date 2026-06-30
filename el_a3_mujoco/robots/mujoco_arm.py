from pathlib import Path

import mujoco
import numpy as np

from .base import JointState, RobotArmBase


class MujocoArm(RobotArmBase):
    """EL-A3 MuJoCo 仿真实现。"""

    def __init__(
        self,
        model_path: str | Path,
        home_qpos: np.ndarray | None = None,
        frame_skip: int = 1,
    ):
        self.model_path = Path(model_path)
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        self.data = mujoco.MjData(self.model)
        self.num_joints = 7
        self.frame_skip = frame_skip

        if self.model.nq < self.num_joints or self.model.nu < self.num_joints:
            raise ValueError(
                f"模型自由度不足：nq={self.model.nq}, nu={self.model.nu}, "
                f"需要至少 {self.num_joints} 个关节和 actuator"
            )

        self.home_qpos = np.array(
            home_qpos if home_qpos is not None else [0.0, 1.2, -1.4, 0.0, 0.0, 0.0, 0.0],
            dtype=float,
        )
        self.reset(self.home_qpos)

    def reset(self, qpos: np.ndarray | None = None) -> JointState:
        target = np.array(qpos if qpos is not None else self.home_qpos, dtype=float)
        if target.shape != (self.num_joints,):
            raise ValueError(f"qpos 形状应为 ({self.num_joints},)，实际为 {target.shape}")

        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[: self.num_joints] = target
        self.data.ctrl[: self.num_joints] = target
        mujoco.mj_forward(self.model, self.data)
        return self.get_joint_state()

    def get_joint_state(self) -> JointState:
        return JointState(
            position=self.data.qpos[: self.num_joints].copy(),
            velocity=self.data.qvel[: self.num_joints].copy(),
        )

    def command_joints(self, q_target: np.ndarray) -> None:
        target = np.array(q_target, dtype=float)
        if target.shape != (self.num_joints,):
            raise ValueError(f"q_target 形状应为 ({self.num_joints},)，实际为 {target.shape}")
        self.data.ctrl[: self.num_joints] = target

    def step(self) -> JointState:
        for _ in range(self.frame_skip):
            mujoco.mj_step(self.model, self.data)
        return self.get_joint_state()

    def forward(self) -> JointState:
        """只更新运动学，不推进动力学；调试可视化时使用。"""
        mujoco.mj_forward(self.model, self.data)
        return self.get_joint_state()
