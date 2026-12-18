import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, SetRemap

from launch import LaunchDescription

from explore_swarm.launch_utils import render_robot_params

# launch/common/ -> repo root
WS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_SLAM_PARAMS = os.path.join(WS_DIR, "slam_params", "slam_rover.yaml")


def _launch_setup(context):
    robot_ns = LaunchConfiguration("robot_ns").perform(context)
    slam_params_file = render_robot_params(
        LaunchConfiguration("slam_params_file").perform(context), robot_ns
    )

    slam_toolbox_launch = os.path.join(
        get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py"
    )

    # Optional: map from another scan topic (Phase 3 uses /<ns>/scan_filtered)
    scan_topic = LaunchConfiguration("scan_topic").perform(context)
    scan_remap = [SetRemap(src=f"/{robot_ns}/scan", dst=scan_topic)] if scan_topic else []

    return [
        GroupAction(
            [
                PushRosNamespace(robot_ns),
                SetRemap(src="/map", dst="map"),
                SetRemap(src="/map_metadata", dst="map_metadata"),
                *scan_remap,
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(slam_toolbox_launch),
                    launch_arguments={
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "slam_params_file": slam_params_file,
                    }.items(),
                ),
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ns", default_value="TB3_1"),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=DEFAULT_SLAM_PARAMS,
                description="Shared template (<robot_ns> placeholder) or a per-robot file",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "scan_topic",
                default_value="",
                description="Scan topic for SLAM instead of /<robot_ns>/scan (empty = default)",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
