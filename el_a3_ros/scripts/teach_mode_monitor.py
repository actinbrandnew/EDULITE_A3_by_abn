#!/usr/bin/env python3
"""
Monitor EL-A3 teach mode state.

Prints joint angles, zero-torque gravity compensation, hardware gravity torque,
torque feedback, and motor temperature in one terminal.
"""

import math
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINTS = [f"L{i}_joint" for i in range(1, 8)]


class TeachModeMonitor(Node):
    def __init__(self) -> None:
        super().__init__("teach_mode_monitor")
        self.joint_state: Optional[JointState] = None
        self.zero_gravity: Optional[JointState] = None
        self.hw_gravity: Optional[JointState] = None
        self.torque_feedback: Optional[JointState] = None
        self.temperature: Optional[JointState] = None

        self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)
        self.create_subscription(JointState, "/zero_torque_controller/gravity_torque", self._zero_gravity_cb, 10)
        self.create_subscription(JointState, "/debug/gravity_torque", self._hw_gravity_cb, 10)
        self.create_subscription(JointState, "/debug/torque_feedback", self._torque_feedback_cb, 10)
        self.create_subscription(JointState, "/debug/motor_temperature", self._temperature_cb, 10)

        self.timer = self.create_timer(0.5, self._print_status)

    def _joint_state_cb(self, msg: JointState) -> None:
        self.joint_state = msg

    def _zero_gravity_cb(self, msg: JointState) -> None:
        self.zero_gravity = msg

    def _hw_gravity_cb(self, msg: JointState) -> None:
        self.hw_gravity = msg

    def _torque_feedback_cb(self, msg: JointState) -> None:
        self.torque_feedback = msg

    def _temperature_cb(self, msg: JointState) -> None:
        self.temperature = msg

    def _values_by_name(self, msg: Optional[JointState], field: str) -> Dict[str, float]:
        if msg is None:
            return {}
        values: List[float] = list(getattr(msg, field))
        return {name: values[i] for i, name in enumerate(msg.name) if i < len(values)}

    def _format_degrees(self, values: Dict[str, float]) -> str:
        if not values:
            return "waiting for /joint_states"
        parts = []
        for joint in JOINTS:
            if joint in values:
                parts.append(f"{joint[:2]}={math.degrees(values[joint]):7.2f}°")
            else:
                parts.append(f"{joint[:2]}=   n/a ")
        return " ".join(parts)

    def _format_effort(self, label: str, values: Dict[str, float]) -> str:
        if not values:
            return f"{label}: waiting"
        parts = []
        for joint in JOINTS:
            if joint in values:
                parts.append(f"{joint[:2]}={values[joint]:7.3f}")
            else:
                parts.append(f"{joint[:2]}=   n/a")
        return f"{label}: " + " ".join(parts)

    def _print_status(self) -> None:
        joint_pos = self._values_by_name(self.joint_state, "position")
        zero_tau = self._values_by_name(self.zero_gravity, "effort")
        hw_tau = self._values_by_name(self.hw_gravity, "effort")
        fb_tau = self._values_by_name(self.torque_feedback, "effort")
        temp = self._values_by_name(self.temperature, "effort")

        print("\033[2J\033[H", end="")
        print("=== EL-A3 Teach Mode Monitor ===")
        print(time.strftime("%Y-%m-%d %H:%M:%S"))
        print()
        print("joint:", self._format_degrees(joint_pos))
        print(self._format_effort("zero_gravity", zero_tau))
        print(self._format_effort("hw_gravity  ", hw_tau))
        print(self._format_effort("torque_fb   ", fb_tau))
        print(self._format_effort("temperature ", temp))
        print()
        print("Ctrl+C to exit monitor only; it does not stop the robot controllers.")


def main() -> None:
    rclpy.init()
    node = TeachModeMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
