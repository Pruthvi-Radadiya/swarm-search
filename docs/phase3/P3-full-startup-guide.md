> **📍 Phase 3** · [← Phase 3 Runbook](P3-runbook.md) · [Camera Detection Plan](P3-S6-plan-camera-detection.md) · [Status Map](../project-status-map.md)
> Status: 🚀 **Active (Complete From-Zero Startup Guide)**

# Phase 3 Full Startup Guide (From Zero)

Complete step-by-step commands to launch the **4-robot heterogeneous air-ground swarm** (`x500_downward_cam` + `TB3_1`, `TB3_2`, `TB3_3` mini-rovers) in Modern Gazebo (`house_garden.sdf`) with SLAM, Nav2, Map Merge, 3-Tier Priority Exploration, and RViz2.

---

## 0. Clean Up & Build

Run in any terminal before starting fresh:
```bash
pkill -9 -f "gz sim|ruby.*gz" 2>/dev/null || true
pkill -f "px4|MicroXRCEAgent|parameter_bridge|slam_toolbox|nav2_|merge_node|shared_map_relay|frontier_detector|goal_assigner|aerial_scout_node|static_transform_publisher|rviz2" 2>/dev/null || true

cd ~/swarm-search && colcon build --packages-select explore_swarm
```

---

## 1. Launch Full Swarm (Terminals 1–9)

### Terminal 1 — MicroXRCEAgent (PX4 ↔ ROS 2 DDS)
```bash
MicroXRCEAgent udp4 -p 8888
```

### Terminal 2 — Modern Gazebo (`house_garden.sdf`)
*(Includes the WSL2 OpenGL fix so `swrast`/`D3D12` never crashes Qt.)*
```bash
unset MESA_D3D12_DEFAULT_ADAPTER_NAME
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export GZ_SIM_RESOURCE_PATH=~/swarm-search/models:~/.gazebo/models:~/PX4-Autopilot/Tools/simulation/gz/models
gz sim -r ~/swarm-search/worlds/house_garden.sdf
```

### Terminal 3 — Spawn Drone & 3 Mini-Rovers
*(Wait until the Gazebo house finishes loading before running.)*
```bash
# 1. Aerial Drone (south courtyard)
gz service -s /world/house_garden/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename: "/home/pruth/swarm-search/models/x500_downward_cam/model.sdf", name: "x500_downward_cam", pose: {position: {x: 0.5, y: -3.2, z: 0.2}}'

# 2. 3x Anti-Tip Mini-Rovers (5.0m LiDAR)
gz service -s /world/house_garden/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename: "/home/pruth/swarm-search/models/mini_rover/model_TB3_1.sdf", name: "TB3_1", pose: {position: {x: 0.5, y: -1.5, z: 0.05}}'
gz service -s /world/house_garden/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename: "/home/pruth/swarm-search/models/mini_rover/model_TB3_2.sdf", name: "TB3_2", pose: {position: {x: -0.3, y: 0.4, z: 0.05}}'
gz service -s /world/house_garden/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename: "/home/pruth/swarm-search/models/mini_rover/model_TB3_3.sdf", name: "TB3_3", pose: {position: {x: 1.5, y: 1.6, z: 0.05}}'
```

### Terminal 4 — PX4 Autopilot SITL (Standalone)
```bash
cd ~/PX4-Autopilot
export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD=house_garden
export PX4_GZ_MODEL_NAME=x500_downward_cam
export PX4_SIM_MODEL=gz_x500
./build/px4_sitl_default/bin/px4
```

### Terminal 5 — ROS 2 ↔ Gazebo Bridge
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch launch/unified_swarm_bridge.launch.py
```

### Terminal 6 — SLAM Toolbox + Nav2 (All 3 Rovers)
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch launch/swarm_navigation.launch.py
```

### Terminal 7 — Map Merge + 3-Tier Exploration
*(Publishes static `shared_map -> TB3_X/map` TFs at the spawn poses, merges `/shared_map`, and runs `frontier_detector` + `goal_assigner`.)*
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run tf2_ros static_transform_publisher --x 0.5 --y -1.5 --z 0 --frame-id shared_map --child-frame-id TB3_1/map &
ros2 run tf2_ros static_transform_publisher --x -0.3 --y 0.4 --z 0 --frame-id shared_map --child-frame-id TB3_2/map &
ros2 run tf2_ros static_transform_publisher --x 1.5 --y 1.6 --z 0 --frame-id shared_map --child-frame-id TB3_3/map &
ros2 run map_merge_swarm merge_node --ros-args -p use_sim_time:=true &
ros2 run map_merge_swarm shared_map_relay --ros-args -p use_sim_time:=true &
ros2 launch explore_swarm explore.launch.py
```

### Terminal 8 — Autonomous Scout Drone
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run explore_swarm aerial_scout_node
```

### Terminal 9 — RViz2
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true
```

**RViz2 Display Checklist (Fixed Frame: `shared_map`):**
- **Map:** `/shared_map`
- **PoseArray:** `/frontiers` *(Red)* — house coverage (frontier exploration)
- **PoseArray:** `/detected_pins` *(Green, Arrow Flat)* — camera-detected red targets (priority)
- **Image:** `/drone/camera/detections` — Live downward camera with bounding boxes
- **LaserScan:** `/TB3_1/scan`, `/TB3_2/scan`, `/TB3_3/scan`

---

## 2. Quick Test Modes

- **Ground-only (3 mini-rovers, no drone):** Skip Terminal 1, the drone spawn in Terminal 3, Terminal 4, and Terminal 8.
- **Drone-only (camera & pin test):** Skip the 3 rover spawns in Terminal 3, Terminal 6, and Terminal 7.

---

## 3. Fast Reset / Refly (Without Restarting Gazebo)

- **Refly drone after clean landing:** Press `Ctrl + C` in Terminal 8, wait 2–3 seconds, and re-run `ros2 run explore_swarm aerial_scout_node`.
- **Reset after drone crash:**
  1. Press `Ctrl + C` in Terminal 4 (PX4) and Terminal 8 (`aerial_scout_node`).
  2. Remove and respawn only the drone:
     ```bash
     gz service -s /world/house_garden/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "x500_downward_cam", type: 2'
     gz service -s /world/house_garden/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req 'sdf_filename: "/home/pruth/swarm-search/models/x500_downward_cam/model.sdf", name: "x500_downward_cam", pose: {position: {x: 0.5, y: -3.2, z: 0.2}}'
     ```
  3. Restart Terminal 4 (PX4) **with** `PX4_GZ_MODEL_NAME=x500_downward_cam` (required — otherwise PX4 spawns a duplicate `x500_0`):
     ```bash
     cd ~/PX4-Autopilot
     export PX4_GZ_STANDALONE=1
     export PX4_GZ_WORLD=house_garden
     export PX4_GZ_MODEL_NAME=x500_downward_cam
     export PX4_SIM_MODEL=gz_x500
     ./build/px4_sitl_default/bin/px4
     ```
  4. Restart Terminal 8: `ros2 run explore_swarm aerial_scout_node`.
