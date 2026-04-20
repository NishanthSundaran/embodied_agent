"""Lightweight safety check tool.

This is a stub that surfaces the state of two signals the LLM can use to
decide whether a fast motion is OK:

  - F/T wrench magnitude on /wrench (if the driver publishes it)
  - Nearest-point distance to any object on /proximity/min_distance
    (published by the user's separate proximity_monitor)

Both signals are optional; if a topic is silent, the field becomes null
and the tool tells the LLM "no data, proceed with caution".

The real force-adaptive controller lives in `my_thesis_controller`. The
embodied agent treats this as a read-only sanity gate, not a control
loop.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional

from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from std_msgs.msg import Float32


@dataclass
class SafetyConfig:
    wrench_topic: str = "/force_torque_sensor_broadcaster/wrench"
    min_distance_topic: str = "/proximity/min_distance"
    wrench_force_limit_n: float = 30.0
    min_clearance_m: float = 0.10


class SafetyToolbox:
    def __init__(self, node: Node, config: SafetyConfig):
        self.node = node
        self.cfg = config
        self._latest_force: Optional[float] = None
        self._latest_distance: Optional[float] = None

        node.create_subscription(
            WrenchStamped, config.wrench_topic, self._on_wrench, 10,
        )
        node.create_subscription(
            Float32, config.min_distance_topic, self._on_distance, 10,
        )

    def _on_wrench(self, msg: WrenchStamped):
        f = msg.wrench.force
        self._latest_force = math.sqrt(f.x * f.x + f.y * f.y + f.z * f.z)

    def _on_distance(self, msg: Float32):
        self._latest_distance = float(msg.data)

    def check_safety(self) -> Dict:
        notes = []
        ok = True

        if self._latest_force is None:
            notes.append("no wrench data yet")
        elif self._latest_force > self.cfg.wrench_force_limit_n:
            notes.append(
                f"force {self._latest_force:.1f} N exceeds limit "
                f"{self.cfg.wrench_force_limit_n} N"
            )
            ok = False

        if self._latest_distance is None:
            notes.append("no proximity data yet")
        elif self._latest_distance < self.cfg.min_clearance_m:
            notes.append(
                f"nearest obstacle {self._latest_distance:.2f} m below "
                f"minimum {self.cfg.min_clearance_m:.2f} m"
            )
            ok = False

        return {
            "success": True,
            "safe": ok,
            "force_magnitude_n": self._latest_force,
            "min_clearance_m": self._latest_distance,
            "notes": "; ".join(notes) if notes else "all signals within limits",
        }
