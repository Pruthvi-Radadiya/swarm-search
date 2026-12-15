#!/usr/bin/env python3
"""
swarm_navigation.launch.py

Master launch file that brings up all 3 rovers' autonomy in ONE command:
- 3x SLAM Toolbox (TB3_1, TB3_2, TB3_3)
- 3x Nav2 Stacks (TB3_1, TB3_2, TB3_3)
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # launch/phase3/ -> repo root
    ws_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    slam_launch = os.path.join(ws_dir, "launch", "common", "slam_tb3.launch.py")
    nav2_launch = os.path.join(ws_dir, "launch", "common", "nav2_tb3.launch.py")

    slam_params = {
        "TB3_1": os.path.join(ws_dir, "slam_params", "mapper_params_tb3_1.yaml"),
        "TB3_2": os.path.join(ws_dir, "slam_params", "mapper_params_tb3_2.yaml"),
        "TB3_3": os.path.join(ws_dir, "slam_params", "mapper_params_tb3_3.yaml"),
    }

    nav2_params = {
        "TB3_1": os.path.join(ws_dir, "nav2_params", "burger_tb3_1.yaml"),
        "TB3_2": os.path.join(ws_dir, "nav2_params", "burger_tb3_2.yaml"),
        "TB3_3": os.path.join(ws_dir, "nav2_params", "burger_tb3_3.yaml"),
    }

    actions = []

    for robot in ["TB3_1", "TB3_2", "TB3_3"]:
        # 1. SLAM for this robot
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_launch),
                launch_arguments={
                    "robot_ns": robot,
                    "use_sim_time": "true",
                    "slam_params_file": slam_params[robot],
                }.items(),
            )
        )

        # 2. Nav2 for this robot
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "robot_ns": robot,
                    "use_sim_time": "true",
                    "params_file": nav2_params[robot],
                }.items(),
            )
        )

    return LaunchDescription(actions)
