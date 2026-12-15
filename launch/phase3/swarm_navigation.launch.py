#!/usr/bin/env python3
"""
swarm_navigation.launch.py

Master launch file that brings up all 3 rovers' autonomy in ONE command:
- 3x SLAM Toolbox (TB3_1, TB3_2, TB3_3), started immediately
- 3x Nav2 Stacks (TB3_1, TB3_2, TB3_3), started one at a time afterwards

Starting all 6 stacks at once overloads WSL2 and one rover's Nav2 lifecycle
randomly times out, so Nav2 is staggered (see NAV2_FIRST_DELAY_S / NAV2_STAGGER_S).
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

ROBOTS = ["TB3_1", "TB3_2", "TB3_3"]
NAV2_FIRST_DELAY_S = 5.0  # let all SLAM nodes come up before any Nav2
NAV2_STAGGER_S = 5.0  # gap between each rover's Nav2 start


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

    # 1. SLAM for every robot, immediately
    for robot in ROBOTS:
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

    # 2. Nav2 for each robot, one at a time (5 s, 10 s, 15 s)
    for i, robot in enumerate(ROBOTS):
        actions.append(
            TimerAction(
                period=NAV2_FIRST_DELAY_S + i * NAV2_STAGGER_S,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(nav2_launch),
                        launch_arguments={
                            "robot_ns": robot,
                            "use_sim_time": "true",
                            "params_file": nav2_params[robot],
                        }.items(),
                    )
                ],
            )
        )

    return LaunchDescription(actions)
