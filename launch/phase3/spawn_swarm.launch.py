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
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from explore_swarm.scenario import load_scenario


def _spawn_cmd(world, sdf_path, name, pose, condition):
    req = (
        f'sdf_filename: "{sdf_path}", name: "{name}", '
        f"pose: {{position: {{x: {pose.x}, y: {pose.y}, z: {pose.z}}}}}"
    )
    return ExecuteProcess(
        cmd=[
            "gz", "service", "-s", f"/world/{world}/create",
            "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req", req,
        ],
        name=f"spawn_{name}",
        output="screen",
        condition=condition,
    )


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
        _spawn_cmd(
            sc.world,
            os.path.join(models, sc.drone.model_name, "model.sdf"),
            sc.drone.model_name,
            sc.drone.spawn,
            spawn_drone,
        ),
    ]
    for rover in sc.rovers:
        actions.append(
            _spawn_cmd(
                sc.world,
                os.path.join(models, "mini_rover", f"model_{rover.name}.sdf"),
                rover.name,
                rover.spawn,
                spawn_rovers,
            )
        )
    return LaunchDescription(actions)
