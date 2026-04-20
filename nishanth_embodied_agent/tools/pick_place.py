"""Compound pick / place primitives built on motion + gripper.

pick(x, y, z):
    1. open gripper
    2. move to pre-grasp  (xyz + approach_height, top_down)
    3. move to grasp      (xyz,                    top_down)
    4. close gripper
    5. retreat            (xyz + approach_height, top_down)

place(x, y, z):
    1. move to pre-release (xyz + approach_height, top_down)
    2. move to release     (xyz,                    top_down)
    3. open gripper
    4. retreat             (xyz + approach_height, top_down)

All legs are blocking MoveIt goals. Returns a dict summarising every
step so the LLM can see where a failure occurred.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Dict, List

from rclpy.node import Node

from .gripper import GripperToolbox
from .motion import MotionToolbox


@dataclass
class PickPlaceConfig:
    approach_height_m: float = 0.08
    gripper_settle_s: float = 0.8


class PickPlaceToolbox:
    def __init__(self, node: Node, motion: MotionToolbox, gripper: GripperToolbox,
                 config: PickPlaceConfig):
        self.node = node
        self.motion = motion
        self.gripper = gripper
        self.cfg = config

    def pick(self, x: float, y: float, z: float, label: str = "object") -> Dict:
        steps: List[Dict] = []

        steps.append({"step": "open_gripper", **self.gripper.open()})
        time.sleep(self.cfg.gripper_settle_s)

        pre = self._leg("pre_grasp", x, y, z + self.cfg.approach_height_m)
        steps.append(pre)
        if not pre["success"]:
            return self._bail("pick", label, steps)

        grasp = self._leg("grasp", x, y, z)
        steps.append(grasp)
        if not grasp["success"]:
            return self._bail("pick", label, steps)

        steps.append({"step": "close_gripper", **self.gripper.close()})
        time.sleep(self.cfg.gripper_settle_s)

        retreat = self._leg("retreat", x, y, z + self.cfg.approach_height_m)
        steps.append(retreat)

        return {
            "success": retreat["success"],
            "action": "pick",
            "label": label,
            "target": [x, y, z],
            "steps": steps,
        }

    def place(self, x: float, y: float, z: float, label: str = "object") -> Dict:
        steps: List[Dict] = []

        pre = self._leg("pre_release", x, y, z + self.cfg.approach_height_m)
        steps.append(pre)
        if not pre["success"]:
            return self._bail("place", label, steps)

        release = self._leg("release", x, y, z)
        steps.append(release)
        if not release["success"]:
            return self._bail("place", label, steps)

        steps.append({"step": "open_gripper", **self.gripper.open()})
        time.sleep(self.cfg.gripper_settle_s)

        retreat = self._leg("retreat", x, y, z + self.cfg.approach_height_m)
        steps.append(retreat)

        return {
            "success": retreat["success"],
            "action": "place",
            "label": label,
            "target": [x, y, z],
            "steps": steps,
        }

    # ---------------------------------------------------------- helpers

    def _leg(self, name: str, x: float, y: float, z: float) -> Dict:
        result = self.motion.move_to(x, y, z, orientation="top_down")
        return {"step": name, **result}

    @staticmethod
    def _bail(action: str, label: str, steps: List[Dict]) -> Dict:
        return {
            "success": False,
            "action": action,
            "label": label,
            "error": f"aborted at step {steps[-1]['step']}",
            "steps": steps,
        }
