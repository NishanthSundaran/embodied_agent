"""Launch file for the embodied agent.

Args:
  with_sim:=true  (default) — also launches a Gazebo sim.
  scene:=red_box  (default) — simple scene with a single red box
                              (reuses ur3e_moveit_config/assistive_lift_v4_sim.launch.py
                              but kills the assistive_lift_v4 node so it
                              doesn't fight the agent for control).
  scene:=puzzle             — fuller puzzle scene via puzzle_assembly_sim.launch.py.

Examples:
  # Default: red box + agent
  ros2 launch nishanth_embodied_agent embodied_agent.launch.py

  # Puzzle scene + agent
  ros2 launch nishanth_embodied_agent embodied_agent.launch.py scene:=puzzle

  # Agent only (sim already running elsewhere)
  ros2 launch nishanth_embodied_agent embodied_agent.launch.py with_sim:=false
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = get_package_share_directory("nishanth_embodied_agent")
    agent_params = os.path.join(pkg_share, "config", "agent.yaml")

    with_sim_arg = DeclareLaunchArgument(
        "with_sim",
        default_value="true",
        description="If true, also launch a sim (see `scene`).",
    )

    scene_arg = DeclareLaunchArgument(
        "scene",
        default_value="red_box",
        description="Which sim scene to launch: red_box or puzzle.",
        choices=["red_box", "puzzle"],
    )

    # --- Scene: red box (reuses assistive_lift_v4_sim; kills its FSM node) ---
    sim_red_box = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur3e_moveit_config"),
                "launch",
                "assistive_lift_v4_sim.launch.py",
            ])
        ),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("with_sim"), "' == 'true' and '",
            LaunchConfiguration("scene"), "' == 'red_box'"
        ])),
    )

    # The v4 launch also spawns an `assistive_lift_v4` FSM node after 20 s
    # that would fight the agent for arm control. We terminate it at 22 s so
    # only the scene, MoveIt, controllers, and camera bridges remain.
    kill_v4_node = TimerAction(
        period=22.0,
        actions=[ExecuteProcess(
            cmd=["pkill", "-f", "assistive_lift_v4"],
            output="screen",
            shell=False,
        )],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("with_sim"), "' == 'true' and '",
            LaunchConfiguration("scene"), "' == 'red_box'"
        ])),
    )

    # --- Scene: puzzle (original) ---
    sim_puzzle = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur3e_moveit_config"),
                "launch",
                "puzzle_assembly_sim.launch.py",
            ])
        ),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("with_sim"), "' == 'true' and '",
            LaunchConfiguration("scene"), "' == 'puzzle'"
        ])),
    )

    agent_node = Node(
        package="nishanth_embodied_agent",
        executable="agent_node",
        name="embodied_agent",
        output="screen",
        parameters=[agent_params],
    )

    return LaunchDescription([
        with_sim_arg,
        scene_arg,
        sim_red_box,
        kill_v4_node,
        sim_puzzle,
        agent_node,
    ])
