#!/usr/bin/env python3
"""
spawn_swarm.launch.py

Spawn the drone and the rovers into a running Gazebo Sim world, at the poses
in the scenario config (src/explore_swarm/config/<scenario>.yaml).
Run it after the world has finished loading.

Test modes:
  ros2 launch launch/phase3/spawn_swarm.launch.py drone:=false    # ground only
  ros2 launch launch/phase3/spawn_swarm.launch.py rovers:=false   # drone only
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from explore_swarm.launch_utils import gz_spawn_process
from explore_swarm.scenario import load_scenario


def generate_launch_description():
    # launch/phase3/ -> repo root
    ws_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    models = os.path.join(ws_dir, "models")
    sc = load_scenario()

    spawn_drone = IfCondition(LaunchConfiguration("drone"))
    spawn_rovers = IfCondition(LaunchConfiguration("rovers"))

    actions = [
        DeclareLaunchArgument("drone", default_value="true"),
        DeclareLaunchArgument("rovers", default_value="true"),
        gz_spawn_process(
            sc.world,
            os.path.join(models, sc.drone.model_name, "model.sdf"),
            sc.drone.model_name,
            sc.drone.spawn,
            condition=spawn_drone,
        ),
    ]
    for rover in sc.rovers:
        actions.append(
            gz_spawn_process(
                sc.world,
                os.path.join(models, "mini_rover", f"model_{rover.name}.sdf"),
                rover.name,
                rover.spawn,
                condition=spawn_rovers,
            )
        )
    return LaunchDescription(actions)
