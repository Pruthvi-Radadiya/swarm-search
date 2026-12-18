#!/usr/bin/env python3
"""
static_map_tfs.launch.py

Publish shared_map -> <rover>/map for every rover. Each rover's SLAM map starts
at its spawn pose, so the transform is the spawn x/y from the scenario config
(src/explore_swarm/config/<scenario>.yaml). merge_node and shared_map_relay
rely on these to place each rover's map in the shared frame.
"""

from launch import LaunchDescription
from launch_ros.actions import Node

from explore_swarm.scenario import load_scenario


def generate_launch_description():
    nodes = []
    for rover in load_scenario().rovers:
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name=f"static_tf_shared_map_{rover.name.lower()}",
                arguments=[
                    "--x", str(rover.spawn.x),
                    "--y", str(rover.spawn.y),
                    "--z", "0",
                    "--frame-id", "shared_map",
                    "--child-frame-id", f"{rover.name}/map",
                ],
            )
        )
    return LaunchDescription(nodes)
