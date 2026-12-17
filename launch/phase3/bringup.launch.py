#!/usr/bin/env python3
"""
bringup.launch.py

The whole Phase 3 simulation in one command, replacing the 9 manual terminals:

  ros2 launch launch/phase3/bringup.launch.py

Each stage starts when the previous one is ready, not after a fixed delay:

  1. MicroXRCEAgent, gz sim (house world) and RViz
  2. world ready (create service up)  -> ros_gz bridge, spawn drone,
                                         spawn rovers one at a time
  3. drone spawned                    -> PX4 SITL (attaches to the spawned model)
  4. last rover spawned               -> SLAM + staggered Nav2 (swarm_navigation),
                                         shared_map TFs, merge_node, shared_map_relay,
                                         robot_markers (rovers + drone in RViz)
  5. Nav2 active on every rover       -> frontier_detector + goal_assigner +
                                         rover_vision_node, aerial_scout_node
     (stops waiting after nav2_timeout seconds; rovers without Nav2 are skipped)

World, drone model and PX4 airframe come from the scenario config
(src/explore_swarm/config/<scenario>.yaml).

Arguments:
  gui:=false          run gz sim headless (no Gazebo window)
  rviz:=false         no RViz
  rviz_config:=<file> RViz config (default rviz/phase3.rviz; blank RViz if missing)
  drone:=false        rovers only: no agent, drone spawn, PX4 or scout
  scout:=false        start everything but the drone mission; then run
                      `ros2 run explore_swarm aerial_scout_node` yourself
  software_gl:=false  skip the WSL2 software-OpenGL fix for Gazebo
  px4_dir:=<path>     PX4-Autopilot checkout (default ~/PX4-Autopilot)
  nav2_timeout:=<s>   max wait for Nav2 before starting exploration (default 180)
  record:=true        record the 4 cameras to ~/Videos/swarm-search/mission_<time>
                      when the mission starts (stage 5); turn it into a video with
                      `ros2 run explore_swarm camera_wall <bag>`
  record_dir:=<dir>   where record:=true writes (default ~/Videos/swarm-search)
  gz_gui_config:=<f>  Gazebo GUI layout; worlds/gz_gui_video.config = 3D view only (video)

Stop with Ctrl+C, then run the pkill cleanup from the README before the next run.
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from explore_swarm.camera_wall import RECORD_TOPICS
from explore_swarm.launch_utils import gz_spawn_process
from explore_swarm.scenario import load_scenario

# launch/phase3/ -> repo root
WS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
PHASE3_DIR = os.path.join(WS_DIR, "launch", "phase3")
MODELS_DIR = os.path.join(WS_DIR, "models")
RVIZ_CONFIG = os.path.join(WS_DIR, "rviz", "phase3.rviz")
XRCE_AGENT_PORT = "8888"
WORLD_POLL_S = 1.0


def _bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes")


def _include(path):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def _shell(name, script):
    return ExecuteProcess(cmd=["bash", "-c", script], name=name, output="screen")


def _after(proc, actions):
    """Start actions when proc exits cleanly (not when it is killed by Ctrl+C)."""

    def on_exit(event, _context):
        return list(actions) if event.returncode == 0 else []

    return RegisterEventHandler(OnProcessExit(target_action=proc, on_exit=on_exit))


def _gazebo(world_file, gui, software_gl, px4_dir, gui_config=""):
    resource_path = ":".join(
        [
            MODELS_DIR,
            os.path.expanduser("~/.gazebo/models"),
            os.path.join(px4_dir, "Tools", "simulation", "gz", "models"),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]
    ).rstrip(":")
    env = {"GZ_SIM_RESOURCE_PATH": resource_path}
    unset = ""
    if software_gl:
        # WSL2: the D3D12 driver crashes Qt; render in software instead
        env.update({"LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe"})
        unset = "unset MESA_D3D12_DEFAULT_ADAPTER_NAME; "
    flags = "-r" if gui else "-r -s"
    if gui and gui_config:
        flags += f" --gui-config {gui_config}"
    return ExecuteProcess(
        cmd=["bash", "-c", f"{unset}exec gz sim {flags} {world_file}"],
        name="gz_sim",
        output="screen",
        additional_env=env,
    )


def _wait_for_world(world):
    service = f"/world/{world}/create"
    return _shell(
        "wait_for_world",
        f'echo "[bringup] waiting for Gazebo world {world}..."; '
        f"until gz service -l 2>/dev/null | grep -qx {service}; do sleep {WORLD_POLL_S}; done; "
        f'echo "[bringup] world {world} is up"',
    )


def _wait_for_nav2(timeout_s):
    # A ROS node polling each bt_navigator's lifecycle state; it exits (always
    # 0) once all are active or after timeout_s. Shell loops of
    # `ros2 lifecycle get` were too slow to discover nodes with the GUI running.
    return Node(
        package="explore_swarm",
        executable="wait_for_nav2",
        name="wait_for_nav2",
        output="screen",
        arguments=["--timeout", str(timeout_s)],
    )


def _px4(px4_dir, sc):
    return ExecuteProcess(
        # -d: daemon mode, no interactive pxh shell competing for the terminal
        cmd=[os.path.join(px4_dir, "build", "px4_sitl_default", "bin", "px4"), "-d"],
        cwd=px4_dir,
        name="px4_sitl",
        output="screen",
        additional_env={
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_WORLD": sc.world,
            "PX4_GZ_MODEL_NAME": sc.drone.model_name,
            "PX4_SIM_MODEL": sc.drone.px4_sim_model,
        },
    )


def _rviz(config):
    """RViz with the saved config, or a blank RViz if the file is missing."""
    if os.path.isfile(config):
        return [Node(package="rviz2", executable="rviz2", name="rviz2",
                     arguments=["-d", config], parameters=[{"use_sim_time": True}])]
    return [
        LogInfo(msg=f"[bringup] RViz config {config} not found; starting a blank RViz"),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             parameters=[{"use_sim_time": True}]),
    ]


def _record(record_dir):
    """Camera bag for the demo video (wall-clock receive stamps, see camera_wall)."""
    record_dir = os.path.expanduser(record_dir)
    os.makedirs(record_dir, exist_ok=True)
    bag = os.path.join(record_dir, time.strftime("mission_%Y%m%d_%H%M%S"))
    return [
        LogInfo(msg=f"[bringup] recording cameras to {bag} (Ctrl+C ends it cleanly)"),
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", bag] + RECORD_TOPICS,
            name="camera_bag",
            output="log",
        ),
    ]


def _sim_node(package, executable, **kwargs):
    return Node(
        package=package,
        executable=executable,
        output="screen",
        parameters=[{"use_sim_time": True}],
        **kwargs,
    )


def _gui_config(path):
    """Gazebo GUI config path, relative to the workspace if not absolute ('' = default)."""
    if not path:
        return ""
    path = os.path.expanduser(path)
    return path if os.path.isabs(path) else os.path.join(WS_DIR, path)


def _bringup(context):
    sc = load_scenario()
    gui = _bool(context, "gui")
    drone = _bool(context, "drone")
    px4_dir = os.path.expanduser(LaunchConfiguration("px4_dir").perform(context))
    nav2_timeout = int(float(LaunchConfiguration("nav2_timeout").perform(context)))
    world_file = os.path.join(WS_DIR, "worlds", f"{sc.world}.sdf")

    actions = [
        LogInfo(msg=f"[bringup] scenario world={sc.world}, rovers={sc.rover_names}, "
                    f"drone={'on' if drone else 'off'}"),
        _gazebo(world_file, gui, _bool(context, "software_gl"), px4_dir,
                _gui_config(LaunchConfiguration("gz_gui_config").perform(context))),
    ]
    if drone:
        actions.append(
            ExecuteProcess(
                cmd=["MicroXRCEAgent", "udp4", "-p", XRCE_AGENT_PORT],
                name="micro_xrce_agent",
                output="log",
            )
        )
    if _bool(context, "rviz"):
        rviz_config = LaunchConfiguration("rviz_config").perform(context)
        actions.extend(_rviz(os.path.expanduser(rviz_config)))

    # Stage 5: exploration + drone mission
    stage5 = [
        _include(os.path.join(
            get_package_share_directory("explore_swarm"), "launch", "explore.launch.py"
        ))
    ]
    if drone and _bool(context, "scout"):
        # Same as `ros2 run explore_swarm aerial_scout_node` (the node forces sim time)
        stage5.append(
            Node(package="explore_swarm", executable="aerial_scout_node", output="screen")
        )
    if _bool(context, "record"):
        stage5.extend(_record(LaunchConfiguration("record_dir").perform(context)))

    # Stage 4: mapping + navigation, then wait for Nav2
    wait_nav2 = _wait_for_nav2(nav2_timeout)
    stage4 = [
        _include(os.path.join(PHASE3_DIR, "swarm_navigation.launch.py")),
        _include(os.path.join(PHASE3_DIR, "static_map_tfs.launch.py")),
        _sim_node("map_merge_swarm", "merge_node"),
        _sim_node("map_merge_swarm", "shared_map_relay"),
        _sim_node("explore_swarm", "robot_markers"),
        wait_nav2,
    ]
    actions.append(_after(wait_nav2, stage5))

    # Stage 2/3: spawn rovers one at a time, the drone alongside
    rover_spawns = [
        gz_spawn_process(
            sc.world,
            os.path.join(MODELS_DIR, "mini_rover", f"model_{r.name}.sdf"),
            r.name,
            r.spawn,
        )
        for r in sc.rovers
    ]
    for prev, nxt in zip(rover_spawns, rover_spawns[1:]):
        actions.append(_after(prev, [nxt]))
    actions.append(_after(rover_spawns[-1], stage4))

    stage2 = [
        _include(os.path.join(PHASE3_DIR, "unified_swarm_bridge.launch.py")),
        rover_spawns[0],
    ]
    if drone:
        drone_spawn = gz_spawn_process(
            sc.world,
            os.path.join(MODELS_DIR, sc.drone.model_name, "model.sdf"),
            sc.drone.model_name,
            sc.drone.spawn,
        )
        stage2.append(drone_spawn)
        actions.append(_after(drone_spawn, [_px4(px4_dir, sc)]))

    wait_world = _wait_for_world(sc.world)
    actions.append(_after(wait_world, stage2))
    actions.append(wait_world)
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true",
                                  description="Show the Gazebo window"),
            DeclareLaunchArgument("rviz", default_value="true",
                                  description="Start RViz"),
            DeclareLaunchArgument("rviz_config", default_value=RVIZ_CONFIG,
                                  description="RViz config file (blank RViz if missing)"),
            DeclareLaunchArgument("drone", default_value="true",
                                  description="Bring up the drone (agent, PX4, scout)"),
            DeclareLaunchArgument("scout", default_value="true",
                                  description="Start the drone mission automatically"),
            DeclareLaunchArgument("software_gl", default_value="true",
                                  description="WSL2 software OpenGL for Gazebo"),
            DeclareLaunchArgument("gz_gui_config", default_value="",
                                  description="Gazebo GUI config (video: "
                                              "worlds/gz_gui_video.config, 3D view only)"),
            DeclareLaunchArgument("px4_dir", default_value="~/PX4-Autopilot",
                                  description="PX4-Autopilot checkout with a px4_sitl build"),
            DeclareLaunchArgument("nav2_timeout", default_value="180",
                                  description="Max seconds to wait for Nav2 on all rovers"),
            DeclareLaunchArgument("record", default_value="false",
                                  description="Record the 4 cameras to a bag for the video"),
            DeclareLaunchArgument("record_dir", default_value="~/Videos/swarm-search",
                                  description="Folder for record:=true bags"),
            OpaqueFunction(function=_bringup),
        ]
    )
