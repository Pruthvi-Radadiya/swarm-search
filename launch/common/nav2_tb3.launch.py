import os

from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace

from launch import LaunchDescription

from explore_swarm.launch_utils import render_robot_params

# launch/common/ -> repo root
WS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEFAULT_NAV2_PARAMS = os.path.join(WS_DIR, "nav2_params", "nav2_rover.yaml")


def _launch_setup(context):
    robot_ns = LaunchConfiguration("robot_ns").perform(context)
    params_file = render_robot_params(
        LaunchConfiguration("params_file").perform(context), robot_ns
    )

    nav2_launch = os.path.join(os.path.dirname(__file__), "navigation_launch.py")

    return [
        GroupAction(
            [
                PushRosNamespace(robot_ns),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(nav2_launch),
                    launch_arguments={
                        "namespace": robot_ns,
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "params_file": params_file,
                        "autostart": "true",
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
                "params_file",
                default_value=DEFAULT_NAV2_PARAMS,
                description="Shared template (<robot_ns> placeholder) or a per-robot file",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
