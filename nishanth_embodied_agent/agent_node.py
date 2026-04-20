"""Embodied agent ROS 2 node.

Subscribes to `/agent/command` (std_msgs/String) for natural-language
commands, drives the Claude tool-use loop, dispatches tool calls into
MoveIt / gripper / perception toolboxes, and republishes a human-readable
transcript on `/agent/transcript`.

Run via:
    ros2 run nishanth_embodied_agent agent_node --ros-args \\
        --params-file <pkg-share>/config/agent.yaml
"""

from __future__ import annotations

import json
import threading
from typing import Dict

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from .planner.llm_client import LLMPlanner
from .tools.describe_scene import DescribeSceneToolbox, PerceptionConfig
from .tools.gripper import GripperConfig, GripperToolbox
from .tools.motion import MotionConfig, MotionToolbox
from .tools.pick_place import PickPlaceConfig, PickPlaceToolbox
from .tools.safety import SafetyConfig, SafetyToolbox


class AgentNode(Node):
    def __init__(self):
        super().__init__("embodied_agent")

        # ---- Declare ROS params with defaults matching config/agent.yaml ----
        self.declare_parameter("llm_model", "claude-sonnet-4-6")
        self.declare_parameter("max_iterations", 12)

        self.declare_parameter("planning_group", "ur3e_manipulator")
        self.declare_parameter("end_effector_link", "tool0")
        self.declare_parameter("planning_frame", "base_link")
        self.declare_parameter("velocity_scaling", 0.3)
        self.declare_parameter("acceleration_scaling", 0.3)
        self.declare_parameter("pick_approach_height_m", 0.08)
        self.declare_parameter("place_approach_height_m", 0.08)

        self.declare_parameter("gripper_topic",
                               "/robotiq_group_position_controller/commands")
        self.declare_parameter("gripper_open_value", 0.0)
        self.declare_parameter("gripper_close_value", 0.55)

        self.declare_parameter("rgb_topic", "/realsense/image")
        self.declare_parameter("depth_topic", "/realsense/depth_image")
        self.declare_parameter("camera_info_topic", "/realsense/camera_info")
        self.declare_parameter("camera_frame", "camera_depth_optical_frame")

        self.declare_parameter("command_topic", "/agent/command")
        self.declare_parameter("transcript_topic", "/agent/transcript")

        # ---- Build toolboxes ----
        motion_cfg = MotionConfig(
            planning_group=self._s("planning_group"),
            end_effector_link=self._s("end_effector_link"),
            planning_frame=self._s("planning_frame"),
            velocity_scaling=self._f("velocity_scaling"),
            acceleration_scaling=self._f("acceleration_scaling"),
        )
        self.motion = MotionToolbox(self, motion_cfg)

        gripper_cfg = GripperConfig(
            topic=self._s("gripper_topic"),
            open_value=self._f("gripper_open_value"),
            close_value=self._f("gripper_close_value"),
        )
        self.gripper = GripperToolbox(self, gripper_cfg)

        pp_cfg = PickPlaceConfig(
            approach_height_m=self._f("pick_approach_height_m"),
        )
        self.pick_place = PickPlaceToolbox(self, self.motion, self.gripper, pp_cfg)

        perc_cfg = PerceptionConfig(
            rgb_topic=self._s("rgb_topic"),
            depth_topic=self._s("depth_topic"),
            camera_info_topic=self._s("camera_info_topic"),
            camera_frame=self._s("camera_frame"),
            planning_frame=self._s("planning_frame"),
        )
        self.perception = DescribeSceneToolbox(self, perc_cfg)

        self.safety = SafetyToolbox(self, SafetyConfig())

        # ---- Planner ----
        registry: Dict[str, callable] = {
            "describe_scene":
                lambda query="": self.perception.describe_scene(query),
            "move_to":
                lambda x, y, z, orientation="top_down":
                    self.motion.move_to(x, y, z, orientation),
            "pick":
                lambda x, y, z, label="object":
                    self.pick_place.pick(x, y, z, label),
            "place":
                lambda x, y, z, label="object":
                    self.pick_place.place(x, y, z, label),
            "open_gripper":  lambda: self.gripper.open(),
            "close_gripper": lambda: self.gripper.close(),
            "check_safety":  lambda: self.safety.check_safety(),
            "home":          lambda: self.motion.home(),
        }
        self.planner = LLMPlanner(
            tool_registry=registry,
            model=self._s("llm_model"),
            max_iterations=int(self._f("max_iterations")),
        )

        # ---- I/O ----
        self._transcript = self.create_publisher(
            String, self._s("transcript_topic"), 10,
        )
        self.create_subscription(
            String, self._s("command_topic"), self._on_command, 10,
        )

        self._busy = threading.Lock()
        self.get_logger().info(
            "embodied_agent ready. Publish std_msgs/String on "
            f"{self._s('command_topic')}."
        )

    # ------------------------------------------------------------- params
    def _s(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def _f(self, name: str) -> float:
        p = self.get_parameter(name).get_parameter_value()
        if p.type == 2:    # integer
            return float(p.integer_value)
        if p.type == 3:    # double
            return float(p.double_value)
        return float(p.integer_value or p.double_value or 0.0)

    # ------------------------------------------------------------- I/O
    def _publish(self, kind: str, payload) -> None:
        line = json.dumps({"kind": kind, "payload": payload}, default=str)
        self._transcript.publish(String(data=line))
        if kind == "text":
            self.get_logger().info(f"[assistant] {payload}")
        elif kind == "tool_use":
            self.get_logger().info(
                f"[tool] {payload['name']}({payload['input']})"
            )
        elif kind == "tool_result":
            ok = payload["result"].get("success", None) \
                if isinstance(payload["result"], dict) else None
            self.get_logger().info(f"[result] {payload['name']} -> success={ok}")
        elif kind == "final":
            self.get_logger().info(f"[final] {payload}")
        elif kind == "error":
            self.get_logger().error(f"[error] {payload}")

    def _on_command(self, msg: String) -> None:
        cmd = msg.data.strip()
        if not cmd:
            return

        if not self._busy.acquire(blocking=False):
            self.get_logger().warning("ignoring new command, agent is busy")
            return

        try:
            self.get_logger().info(f"[user] {cmd}")
            for kind, payload in self.planner.run(cmd):
                self._publish(kind, payload)
        except Exception as e:
            self._publish("error", f"{type(e).__name__}: {e}")
        finally:
            self._busy.release()


def main():
    rclpy.init()
    node = AgentNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
