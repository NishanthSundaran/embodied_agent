"""Gripper tool. Publishes to the Robotiq 2F-140 position controller.

The controller expects a Float64MultiArray of 6 mirrored joint values
(one per finger linkage), in the pattern [v, -v, v, -v, -v, v], with
v in [0.0, 0.7]. 0.0 = fully open, 0.7 = fully closed (~0 mm gap).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def _fan(v: float) -> list[float]:
    """Expand a single finger value into the 6-element mirrored command."""
    return [v, -v, v, -v, -v, v]


@dataclass
class GripperConfig:
    topic: str = "/robotiq_group_position_controller/commands"
    open_value: float = 0.0
    close_value: float = 0.55


class GripperToolbox:
    def __init__(self, node: Node, config: GripperConfig):
        self.node = node
        self.cfg = config
        self._pub = node.create_publisher(Float64MultiArray, config.topic, 10)

    def open(self) -> Dict:
        return self._publish(self.cfg.open_value, "open")

    def close(self) -> Dict:
        return self._publish(self.cfg.close_value, "close")

    def _publish(self, value: float, label: str) -> Dict:
        msg = Float64MultiArray()
        msg.data = _fan(value)
        self._pub.publish(msg)
        self.node.get_logger().info(f"[gripper] {label} -> {value:.2f}")
        return {"success": True, "state": label, "finger_value": value}
