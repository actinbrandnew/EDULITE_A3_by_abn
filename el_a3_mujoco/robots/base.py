from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass
class JointState:
    """统一关节状态，单位：rad、rad/s。"""

    position: np.ndarray
    velocity: np.ndarray


class RobotArmBase(ABC):
    """真机和仿真共用的机械臂抽象接口。"""

    num_joints: int = 7

    @abstractmethod
    def reset(self, qpos: np.ndarray | None = None) -> JointState:
        """复位机械臂并返回当前关节状态。"""
        raise NotImplementedError

    @abstractmethod
    def get_joint_state(self) -> JointState:
        """读取当前关节位置和速度。"""
        raise NotImplementedError

    @abstractmethod
    def command_joints(self, q_target: np.ndarray) -> None:
        """发送目标关节角，单位 rad。"""
        raise NotImplementedError

    @abstractmethod
    def step(self) -> JointState:
        """推进一次控制/仿真周期，并返回当前状态。"""
        raise NotImplementedError

    def close(self) -> None:
        """释放资源。真机实现里可用于断开 CAN。"""
        return None
