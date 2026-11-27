#!/usr/bin/env python3
"""
unified_swarm_bridge.launch.py

Master ROS 2 <-> Gazebo Garden parameter bridge for the full 4-robot swarm:
- Drone Downward Camera (/camera -> /drone/camera/image_raw)
- TB3_1, TB3_2, TB3_3 (cmd_vel, odom, scan, camera/image_raw)
- Simulation Clock (/clock)
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bridge_args = [
        # Sim Clock
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        # Aerial Drone Downward Camera
        "/camera@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        # Rover 1 (TB3_1)
        "/TB3_1/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/TB3_1/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/TB3_1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/TB3_1/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/model/TB3_1/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        # Rover 2 (TB3_2)
        "/TB3_2/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/TB3_2/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/TB3_2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/TB3_2/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/model/TB3_2/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        # Rover 3 (TB3_3)
        "/TB3_3/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/TB3_3/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/TB3_3/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/TB3_3/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/model/TB3_3/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
    ]

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="unified_swarm_bridge",
        output="screen",
        arguments=bridge_args,
        remappings=[
            ("/camera", "/drone/camera/image_raw"),
            ("/camera_info", "/drone/camera/camera_info"),
            ("/model/TB3_1/tf", "/tf"),
            ("/model/TB3_2/tf", "/tf"),
            ("/model/TB3_3/tf", "/tf"),
        ],
    )

    # Static transforms from base_footprint to lidar sensor for each robot
    static_tfs = [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tb1_lidar_tf",
            arguments=["0.04", "0", "0.08", "0", "0", "0", "TB3_1/base_footprint", "TB3_1/base_link/lidar"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tb2_lidar_tf",
            arguments=["0.04", "0", "0.08", "0", "0", "0", "TB3_2/base_footprint", "TB3_2/base_link/lidar"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tb3_lidar_tf",
            arguments=["0.04", "0", "0.08", "0", "0", "0", "TB3_3/base_footprint", "TB3_3/base_link/lidar"],
        ),
    ]

    return LaunchDescription([bridge_node] + static_tfs)
