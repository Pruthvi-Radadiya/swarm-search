#!/usr/bin/env python3
"""
swarm_cameras_bridge.launch.py

Bridges all 4 RGB cameras from Modern Gazebo into ROS 2 with independent topics:
- /camera (Drone Downward) -> /drone/camera/image_raw
- /TB3_1/camera/image_raw (Rover 1 Forward) -> /TB3_1/camera/image_raw
- /TB3_2/camera/image_raw (Rover 2 Forward) -> /TB3_2/camera/image_raw
- /TB3_3/camera/image_raw (Rover 3 Forward) -> /TB3_3/camera/image_raw
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bridge_args = [
        # Aerial Drone Downward Cam
        "/camera@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        # Rover 1 Forward Cam
        "/TB3_1/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        # Rover 2 Forward Cam
        "/TB3_2/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        # Rover 3 Forward Cam
        "/TB3_3/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
    ]

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="swarm_cameras_bridge",
        output="screen",
        arguments=bridge_args,
        remappings=[
            ("/camera", "/drone/camera/image_raw"),
            ("/camera_info", "/drone/camera/camera_info"),
        ],
    )

    return LaunchDescription([bridge_node])
