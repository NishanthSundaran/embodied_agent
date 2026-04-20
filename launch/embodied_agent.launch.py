"""Launch file for the embodied agent.

Two modes:
  * `with_sim:=true`  (default) -> also launches `puzzle_assembly_sim.launch.py`
    from ur3e_moveit_config (Gazebo + MoveIt + RealSense + workspace).
  * `with_sim:=false`           -> only starts the agent node. Useful if
    the sim is already running or you want to target real hardware later.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = get_package_share_directory("nishanth_embodied_agent")
    agent_params = os.path.join(pkg_share, "config", "agent.yaml")

    with_sim_arg = DeclareLaunchArgument(
        "with_sim",
        default_value="true",
        description="If true, also launch puzzle_assembly_sim (Gazebo + MoveIt).",
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur3e_moveit_config"),
                "launch",
                "puzzle_assembly_sim.launch.py",
            ])
        ),
        condition=IfCondition(LaunchConfiguration("with_sim")),
    )

    agent_node = Node(
        package="nishanth_embodied_agent",
        executable="agent_node",
        name="embodied_agent",
        output="screen",
        parameters=[agent_params],
    )

    return LaunchDescription([with_sim_arg, sim_launch, agent_node])
