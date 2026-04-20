"""Motion tools: move_to and home.

Wraps the MoveIt 2 MoveGroup action client. Pose goals are built as
Constraints with a PositionConstraint (sphere tolerance around target
XYZ) and an OrientationConstraint (axis tolerances around the preset
quaternion). Joint-space goals (home) are built from JointConstraints.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
    WorkspaceParameters,
)
from shape_msgs.msg import SolidPrimitive


# UR3e "home" joint config (matches puzzle_assembly_sim.launch.py).
HOME_JOINTS = [0.0, -1.2, 1.0, -1.37, -1.57, 0.0]
JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]

# Orientation presets (quaternion x, y, z, w in base_link).
ORIENTATION_PRESETS: Dict[str, Quaternion] = {
    # Gripper pointing straight down (180° rotation around base_link X axis).
    "top_down": Quaternion(x=1.0, y=0.0, z=0.0, w=0.0),
    # Gripper pointing along +X (top_down then 90° around Y).
    "front":    Quaternion(x=0.707, y=0.0, z=0.707, w=0.0),
}


@dataclass
class MotionConfig:
    planning_group: str = "ur3e_manipulator"
    end_effector_link: str = "tool0"
    planning_frame: str = "base_link"
    velocity_scaling: float = 0.3
    acceleration_scaling: float = 0.3
    position_tol_m: float = 0.01
    orientation_tol_rad: float = 0.1
    plan_only: bool = False
    max_planning_time_s: float = 5.0


class MotionToolbox:
    """Builds and dispatches MoveGroup goals."""

    def __init__(self, node: Node, config: MotionConfig):
        self.node = node
        self.cfg = config
        self._client = ActionClient(node, MoveGroup, "move_action")

    # --------------------------------------------------------- public API

    def move_to(self, x: float, y: float, z: float,
                orientation: str = "top_down") -> Dict:
        """Plan and execute to a pose goal. Blocking."""
        if orientation not in ORIENTATION_PRESETS:
            return {"success": False, "error": f"unknown orientation {orientation!r}"}

        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation = ORIENTATION_PRESETS[orientation]

        req = self._base_request()
        req.goal_constraints.append(self._pose_constraints(pose))

        return self._dispatch(req, description=f"move_to({x:.3f},{y:.3f},{z:.3f})")

    def home(self) -> Dict:
        """Plan and execute to the named home joint configuration. Blocking."""
        req = self._base_request()
        req.goal_constraints.append(self._joint_constraints(HOME_JOINTS))
        return self._dispatch(req, description="home")

    # -------------------------------------------------------- goal builders

    def _base_request(self) -> MotionPlanRequest:
        req = MotionPlanRequest()
        req.group_name = self.cfg.planning_group
        req.num_planning_attempts = 3
        req.allowed_planning_time = self.cfg.max_planning_time_s
        req.max_velocity_scaling_factor = self.cfg.velocity_scaling
        req.max_acceleration_scaling_factor = self.cfg.acceleration_scaling
        req.workspace_parameters = WorkspaceParameters()
        req.workspace_parameters.header.frame_id = self.cfg.planning_frame
        req.workspace_parameters.min_corner.x = -1.0
        req.workspace_parameters.min_corner.y = -1.0
        req.workspace_parameters.min_corner.z = -0.5
        req.workspace_parameters.max_corner.x = 1.0
        req.workspace_parameters.max_corner.y = 1.0
        req.workspace_parameters.max_corner.z = 1.5
        return req

    def _pose_constraints(self, pose: Pose) -> Constraints:
        c = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = self.cfg.planning_frame
        pc.link_name = self.cfg.end_effector_link
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [self.cfg.position_tol_m]
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(pose)
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = self.cfg.planning_frame
        oc.link_name = self.cfg.end_effector_link
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = self.cfg.orientation_tol_rad
        oc.absolute_y_axis_tolerance = self.cfg.orientation_tol_rad
        oc.absolute_z_axis_tolerance = self.cfg.orientation_tol_rad
        oc.weight = 1.0
        c.orientation_constraints.append(oc)

        return c

    def _joint_constraints(self, joint_values) -> Constraints:
        c = Constraints()
        for name, val in zip(JOINT_NAMES, joint_values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return c

    # -------------------------------------------------------- dispatch

    def _dispatch(self, req: MotionPlanRequest, description: str) -> Dict:
        if not self._client.wait_for_server(timeout_sec=5.0):
            return {"success": False, "error": "move_action server unavailable"}

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = self.cfg.plan_only

        self.node.get_logger().info(f"[motion] dispatching {description}")
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return {"success": False, "error": "goal not accepted by move_group"}

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=30.0)
        result = result_future.result()
        if result is None:
            return {"success": False, "error": "no result from move_group (timeout)"}

        err = result.result.error_code.val
        success = err == 1  # MoveItErrorCodes.SUCCESS
        return {
            "success": success,
            "error_code": err,
            "description": description,
        }
