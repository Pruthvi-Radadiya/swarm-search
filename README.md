# Swarm Search: Heterogeneous Air-Ground Search & Rescue Swarm (ROS 2 Humble)

[![LinkedIn Demo Video](https://img.shields.io/badge/LinkedIn-Watch_3--Robot_Demo_Video-0A66C2?style=for-the-badge&logo=linkedin)](https://lnkd.in/p/exMaFqmE)
[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros)](https://docs.ros.org/en/humble/)
[![PX4 SITL](https://img.shields.io/badge/PX4-SITL_Offboard-1E90FF?style=for-the-badge)](https://docs.px4.io/main/en/ros2/)
[![Gazebo Sim](https://img.shields.io/badge/Gazebo-Sim_(Garden)-F58220?style=for-the-badge)](https://gazebosim.org/)
[![Nav2](https://img.shields.io/badge/Nav2-SLAM_Toolbox-2E8B57?style=for-the-badge)](https://navigation.ros.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-HSV_Vision-5C3EE8?style=for-the-badge&logo=opencv)](https://opencv.org/)

A simulated search-and-rescue team of **one autonomous PX4 drone and three ground rovers** that work together to map an unknown house, find colored targets and confirm each one with the right rover.

<p align="center">
  <img src="media/phase3/team_lineup.jpg" width="900" alt="The team: a PX4 scout drone hovering above three rovers, Security (red), Medic (yellow) and Mapper (blue)">
</p>

- **The drone** flies a room-by-room tour under PX4 offboard control. Its downward camera spots targets on open floor, and the node projects each detection from pixels to world coordinates.
- **The rovers** each run their own SLAM and Nav2 stack. They share a merged team map and split up the remaining unexplored space (frontiers) between them.
- **A central coordinator** sends each target to the rover with the matching role. That rover drives up, confirms the target with its own camera, and the target turns **green** in Gazebo.

| | Phase 3 (current) — Air-ground swarm | Phase 2 (complete) — Ground exploration swarm |
|---|---|---|
| **Robots** | 1× PX4 x500 quadrotor + 3× custom mini-rovers | 3× TurtleBot3 Burger |
| **Simulator** | Gazebo Sim (Garden), `house_garden.sdf` | Gazebo Classic 11, `turtlebot3_house` |
| **Perception** | Downward drone camera + forward rover cameras (OpenCV HSV) | 2D LiDAR only |
| **Mission** | Explore + detect + role-based dispatch + ground confirmation | Cooperative multi-room mapping |
| **Demo** | *Video coming soon* | [▶ LinkedIn video](https://lnkd.in/p/exMaFqmE) |

<p align="center">
  <img src="media/phase3/mission_overview.jpg" width="900" alt="Demo frame: RViz shared map (left), Gazebo (right) and the four robot cameras (bottom)">
  <br>
  <em>A frame from the demo run. Left: the team's shared map in RViz, with the first enemy already cleared (green) and the second one pinned. Right: Gazebo, where the mapper rover has found the enemy under the table. Bottom: the four robot cameras, with the event each robot just reported.</em>
</p>

---

## Phase 3 — Heterogeneous Air-Ground Swarm

### The mission

1. **Explore:** three rovers map the house together and keep pushing into unexplored space.
2. **Scout from above:** the drone takes off outside the house, flies a 10-waypoint tour of the rooms at 4 m (1.5 m above the walls) and hovers over each room to inspect it.
3. **Detect:** the drone and every rover camera look for two target classes. **Red = enemy** and **orange = medical**.
4. **Dispatch by role:** each detection becomes a classed pin. The coordinator **preempts** the right rover's current exploration goal and sends it to the pin.
   - `TB3_1`, the **security rover** (red chassis), handles **enemy** (red) pins.
   - `TB3_2`, the **medic rover** (yellow chassis), handles **medical** pins.
   - `TB3_3`, the **mapper rover** (blue), never takes pins and **keeps mapping**.
5. **Confirm on the ground:** a target counts as handled only when the role rover is **within 1.0 m and sees the matching color**. The marker is then recolored **green** in Gazebo, and the rover takes its next pin or returns to exploring.

A target under a table can't be seen from the air. Rovers still **discover it on their own** with their forward cameras, and the same dispatch-and-confirm cycle follows.

**The recorded demo run** (times from mission start, wall clock on WSL2 software rendering):

| Time | Event |
|---|---|
| 0:38 | The drone spots the first **enemy** and pins it |
| 1:05 | The security rover confirms it: **cleared** |
| 1:20 | The mapper rover finds a second **enemy under the kitchen table**, where the drone camera only sees the table top |
| 1:57 | The drone spots the **medical** target |
| 2:54 | The security rover clears the second enemy |
| 4:52 | The medic rover clears the medical target: **all three targets done**; the rovers keep exploring until the house is mapped |

### System architecture

```mermaid
flowchart LR
    subgraph SIM["Gazebo Sim — house_garden.sdf"]
        DRONE["🚁 x500 + downward cam"]
        R1["🤖 TB3_1 · enemy role"]
        R2["🤖 TB3_2 · medical role"]
        R3["🤖 TB3_3 · mapper"]
        MK["🎯 target markers<br/>red / orange → green"]
    end

    subgraph MW["Middleware"]
        PX4["PX4 SITL autopilot"]
        XRCE["Micro XRCE-DDS Agent<br/>/fmu/in · /fmu/out"]
        BR["ros_gz_bridge<br/>clock · scans · odom · cmd_vel · 4 cameras"]
    end

    subgraph ROS["ROS 2 Humble autonomy"]
        SLAM["3× slam_toolbox"]
        NAV["3× Nav2"]
        MERGE["merge_node<br/>/shared_map"]
        FD["frontier_detector<br/>/frontiers"]
        SCOUT["aerial_scout_node<br/>offboard FSM + vision"]
        RV["rover_vision_node<br/>discover · face/spin · confirm"]
        GA["goal_assigner<br/>pins ≻ frontiers"]
    end

    DRONE <--> PX4 <--> XRCE <--> SCOUT
    R1 & R2 & R3 <--> BR
    DRONE -->|"camera"| BR
    BR --> SLAM --> MERGE --> FD --> GA
    BR -->|"/drone/camera/image_raw"| SCOUT
    BR -->|"/TB3_*/camera/image_raw"| RV
    SCOUT -->|"/detected_pins"| GA
    RV -->|"/detected_pins, /target_confirmed"| GA
    GA -->|"NavigateToPose"| NAV
    NAV -->|"cmd_vel"| BR
    RV -.->|"gz service: recolor"| MK
```

### Mission sequence (one target)

```mermaid
sequenceDiagram
    participant D as Drone (aerial_scout_node)
    participant A as goal_assigner
    participant R as Role rover (Nav2)
    participant V as rover_vision_node
    participant G as Gazebo

    D->>D: CRUISE / INSPECT hover over room
    D->>D: HSV blob → pixel ray → world (x, y)<br/>2 hits within 2 s, snap to known marker
    D->>A: /detected_pins (z = 1 enemy | 2 medical)
    A->>R: cancel frontier goal → NavigateToPose(pin)
    R->>V: arrives ≤ 1.3 m, color not in view
    V->>R: face pin, then slow spin (≤ 12 s)
    V->>V: matching color seen at ≤ 1.0 m
    V->>A: /target_confirmed
    V->>G: recolor marker → green
    A->>R: next same-role pin, else back to frontiers
```

| The drone flies over a room and finds an enemy target | Drone camera: detection box and the reported event |
|:---:|:---:|
| <img src="media/phase3/drone_spots_enemy.jpg" width="440" alt="Gazebo: the drone above a room with a red target on the floor"> | <img src="media/phase3/drone_detection.jpg" width="440" alt="Drone camera with a detection box around the red target"> |
| **The security rover confirms it and the marker turns green** | **A target under a table, found by the mapper rover** |
| <img src="media/phase3/confirm_green.jpg" width="440" alt="Gazebo: the cleared target is green, the red security rover next to it"> | <img src="media/phase3/rover_discover.jpg" width="440" alt="Gazebo: a red target under a table, the blue mapper rover in front of it"> |
| **End of the run: whole house mapped, all targets cleared** | **Right of way: the medic pulls over for the security rover** |
| <img src="media/phase3/shared_map_final.jpg" width="440" alt="RViz: the complete shared map with three green cleared targets"> | <img src="media/phase3/right_of_way.jpg" width="440" alt="Gazebo: the yellow medic rover waits aside while the red security rover passes"> |

### Robots

| Robot | Platform | Sensors | Role |
|---|---|---|---|
| `x500_downward_cam` | PX4 x500 quadrotor (SITL), custom model with a downward camera | Downward RGB camera (320×240), PX4 odometry | Aerial scout: tours rooms and finds targets on open floor |
| `TB3_1` | Custom low-profile mini-rover, red (security rover) | 5 m 2D GPU LiDAR, forward RGB camera (5 Hz) | Enemy responder + mapping |
| `TB3_2` | Custom low-profile mini-rover, yellow (medic rover) | 5 m 2D GPU LiDAR, forward RGB camera (5 Hz) | Medical responder + mapping |
| `TB3_3` | Custom low-profile mini-rover, blue (mapper rover) | 5 m 2D GPU LiDAR, forward RGB camera (5 Hz) | Mapper only (never takes pins) |

### Engineering highlights

**Aerial scout: PX4 offboard control from ROS 2** ([aerial_scout_node.py](src/explore_swarm/explore_swarm/aerial_scout_node.py))
- A finite-state machine (`INIT → TAKEOFF → CRUISE → INSPECT → RETURN_HOME → LAND`) runs a 10 Hz offboard heartbeat and sends trajectory setpoints over `px4_msgs` and Micro XRCE-DDS.
- Waypoints are written in Gazebo **ENU** and converted to PX4's local **NED** frame relative to the spawn pose. The same conversion is reversed for detections.
- A **software geofence** (house bounds plus margin, 5 m ceiling) stops the tour and returns the drone home if it is breached.
- **Sim time, enforced in the node:** PX4 SITL runs on Gazebo's clock. With wall-clock timestamps the offboard stream drifted until PX4 logged `offboard_control_signal_lost`, dropped to position mode and the drone drifted into a wall. That looked like an altitude problem until the PX4 log showed otherwise. The node now forces `use_sim_time`, so a plain `ros2 run` is safe too.

**Detecting targets from the air: pixel to world coordinates**
- HSV segmentation is shared with the rovers. Red uses two hue bands to handle hue wrap-around. Orange has a stricter minimum blob area to reject wood and furniture.
- Each blob centroid becomes a camera ray. The ray is rotated by the drone's **attitude quaternion** into the NED frame and intersected with the floor plane, which gives the target's world position.
- Robustness gates:
  - **Tilt gate:** frames are ignored unless roll and pitch are both under 0.06 rad, so pose and image stay in sync at low real-time factor.
  - **Edge reject:** blobs within 25 px of the image border are ignored, which removes duplicate pins from targets entering or leaving the frame.
  - **Two-hit confirmation:** a target needs 2 hits within 2 s to become a pin.
  - **Snap:** detections are snapped to a known marker within 2.5 m.

**Ground vision: discover, approach, confirm** ([rover_vision_node.py](src/explore_swarm/explore_swarm/rover_vision_node.py))
- **Discovering a target doesn't confirm it.**
  - Seeing a color within 2.5 m only *publishes a pin*, from any rover, even one with a different role.
  - Confirming takes the **role rover** within **1.0 m** with the color in view.
- **Active perception:** when the role rover is within 1.0 m of its pin and the target isn't in its camera view, it turns to face the pin and then spins slowly, for up to 12 s or until it moves more than 1.3 m away. This catches targets partly hidden under furniture.
- **Feedback in Gazebo:** confirmed markers are swapped for green ones through `gz service` remove and create calls, on a background thread so the vision loop doesn't block.

**Role-aware coordinator: pins before frontiers** ([goal_assigner.py](src/explore_swarm/explore_swarm/goal_assigner.py), [pin_classes.py](src/explore_swarm/explore_swarm/pin_classes.py))
- Rover spawn poses, roles, target markers and the drone tour are defined once in a scenario config ([house_garden.yaml](src/explore_swarm/config/house_garden.yaml)). The nodes and the spawn and TF launch files all read it, and a unit test checks it against the world SDF.
- The class is encoded in `Pose.position.z` (1 = enemy, 2 = medical). This needs no custom message type, and one `PoseArray` topic carries every detection.
- A pin **preempts** the role rover's current Nav2 goal: the goal is cancelled and the pin goal is sent from the result callback. If a pin goal is aborted on the way, the claim is released and the pin is sent again.
- If the vision confirmation never arrives, a fallback clears the pin once the role rover has waited within 0.8 m for 15 s (longer than the 12 s face/spin), so the mission can't stall but the camera always gets its chance to confirm first.
- All six Phase 2 exploration patterns stay active for frontier goals ([see below](#phase-2--ground-exploration-swarm-gazebo-classic)).

**A custom low-profile rover for stable navigation** ([models/mini_rover](models/mini_rover))
- The stock Burger is a tall 19 cm tower on a single caster and tended to tip on hard braking and in doorways. I designed a **16 × 14 × 3 cm** rover with its mass concentrated low and front and rear casters (a 4-point stance).
- It publishes the same topics (`cmd_vel`, `scan`, `odom`, `camera/image_raw`), so **SLAM, Nav2 and the coordinator needed no changes**.

**Integrating everything in one simulation**
- PX4 SITL runs in *standalone* mode against a Gazebo world that is already running (`PX4_GZ_STANDALONE=1`, `PX4_GZ_MODEL_NAME`). This lets the drone and the rovers share one simulation.
- **Model resolution:** the nested `<include><uri>x500</uri>` failed silently until PX4's model folder was added to `GZ_SIM_RESOURCE_PATH`.
- **Shared frame:** `shared_map` is aligned with Gazebo ENU, so RViz clicks, drone waypoints, pins and rover map frames all use the same coordinates.
- **Rovers in each other's scans:** `rover_scan_filter` publishes two versions of every rover's scan, using the other rovers' poses from TF.
  - **For SLAM** (`scan_filtered`): returns within 0.25 m of another rover are removed. SLAM used to map rovers as permanent walls, which reached `/shared_map` and the static costmap layer and could box a rover in around its own body.
  - **For Nav2** (`scan_nav`): each other rover is drawn as a circle of its real 0.12 m footprint. The lidar plane (4.5 cm up) passes over the chassis and wheels and only clips the 6 cm lidar puck, so with the raw scan rovers looked like thin posts to each other and collided.
- **Wedged rover:** a rover that squeezes into a gap narrower than its inflated footprint sees its own position as a collision, so Nav2's spin and backup recoveries refuse to move it. When a pin goal aborts twice in the same spot, the coordinator backs the rover out about 0.15 m directly on `cmd_vel`, after checking the lidar shows room behind it, then sends the pin again. The mailbox that created such a gap in front of a doorway was removed from the world.
- **Head-on in a corridor:** two rovers meeting in a narrow passage each see the other as an obstacle, then wait, spin and back up in step; in one run this took 3.5 minutes to resolve by chance. The coordinator now gives right of way: when two rovers within 1 m stop making progress, the lower-priority one (security > medic > mapper; a parked rover always moves aside) drives to the nearest spot off the other rover's Nav2 plan, waits until it has passed, then resumes its own goal. The spot is searched by driving distance and the way there never passes close to the other rover, so in a corridor the yielder backs out to the room at its end instead of squeezing past (a first version did, and the two met again).
- **Rendering on WSL2:** the setup is tuned for software rendering (llvmpipe), with lightweight cameras at 320×240 and 5 Hz.

**Code structure: testable without a simulator**
- **One scenario file** holds the world, spawn poses, roles, targets and drone tour. One shared Nav2 and one SLAM template serve all rovers (`<robot_ns>` is filled in at launch), so a tuning change is made once.
- The decision logic (goal selection, claims, pins, frame conversions, camera projection, confirm/scan decisions, scan masking) lives in [`core/`](src/explore_swarm/explore_swarm/core) with no ROS imports and is covered by unit tests. The nodes keep only ROS I/O, TF, actions and timers.
- The refactor was checked by replaying recorded inputs through the old and new nodes, which gave identical outputs.

### Key ROS 2 interfaces

| Topic / action | Type | Producer → consumer |
|---|---|---|
| `/shared_map` | `nav_msgs/OccupancyGrid` | `merge_node` → frontier detector, coordinator, RViz |
| `/frontiers` | `geometry_msgs/PoseArray` | `frontier_detector` → `goal_assigner` |
| `/detected_pins` | `geometry_msgs/PoseArray` (z = class) | drone + rover vision → `goal_assigner`, `rover_vision_node` |
| `/target_confirmed` | `geometry_msgs/PoseStamped` | `rover_vision_node` → `goal_assigner` |
| `/TB3_*/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `goal_assigner` → per-rover Nav2 |
| `/TB3_*/scan_filtered` | `sensor_msgs/LaserScan` | `rover_scan_filter` → per-rover SLAM (other rovers removed) |
| `/TB3_*/scan_nav` | `sensor_msgs/LaserScan` | `rover_scan_filter` → per-rover Nav2 costmaps (other rovers at full footprint) |
| `/fmu/in/*`, `/fmu/out/*` | `px4_msgs` | `aerial_scout_node` ↔ PX4 |
| `/drone/camera/detections` | `sensor_msgs/Image` | annotated drone camera feed (detection boxes; drone tile of the camera wall) |
| `/drone_tour_markers` | `visualization_msgs/MarkerArray` | `robot_markers` → RViz: the drone's waypoint tour, dashed ahead, solid behind, next waypoint ringed |
| `/mission_events` | `std_msgs/String` | `aerial_scout_node`, `rover_vision_node` → recorded for the video: `found <class> <robot> <x> <y>` / `cleared …`; `camera_wall` turns them into banners |
| `/robot_markers` | `visualization_msgs/MarkerArray` | `robot_markers` → RViz: each rover as a box in its role color with a label ("Medic"), the drone at its height with a spot under it |
| `/detected_pins_markers`, `/confirmed_pins_markers` | `visualization_msgs/MarkerArray` | detected pins (red sphere = enemy, yellow cube = medical, each labeled) and confirmed targets (green, ringed, "Cleared") |

### Running Phase 3

Phase 3 needs **PX4-Autopilot** (built for `px4_sitl_default`) in `~/PX4-Autopilot`, **Micro XRCE-DDS Agent**, **Gazebo Sim (Garden)** with `ros_gz_bridge`, and the vendored `px4_msgs` package in `src/`.

```bash
cd ~/swarm-search
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_msgs map_merge_swarm explore_swarm
source install/setup.bash
colcon test --packages-select explore_swarm && colcon test-result --verbose   # optional: unit tests + linters
```

**One command** brings up the whole simulation, with each stage started once the previous one is ready:

```bash
ros2 launch launch/phase3/bringup.launch.py
```

[`bringup.launch.py`](launch/phase3/bringup.launch.py) starts Gazebo, the DDS agent and RViz. It waits for the world, then spawns the drone and the rovers and starts the bridge. PX4 starts once the drone model exists, then SLAM and Nav2 (staggered per rover) and map merging. Exploration and the drone mission start once Nav2 is active on every rover, which a small `wait_for_nav2` node checks through each rover's lifecycle service (polling with `ros2 lifecycle get` missed discovery while the GUI was running). It gives up after `nav2_timeout` (180 s) and starts anyway, logging which rover is not ready. Options: `gui:=false` (headless Gazebo), `rviz:=false`, `drone:=false` (rovers only), `scout:=false` (start the drone mission yourself), `px4_dir:=<path>`, `gz_gui_config:=worlds/gz_gui_video.config` (Gazebo with only the 3D view, for the video), `record:=true` (bag the four cameras from mission start into `~/Videos/swarm-search/mission_<time>`; `ros2 run explore_swarm camera_wall <bag>` turns it into a 1920×360 strip of the four cameras (the bottom of a 16:9 video under RViz and Gazebo; `--layout grid` for 2×2), each tile framed in its robot's role color and labeled DRONE / SECURITY ROVER / MEDIC ROVER / MAPPER ROVER, with a FOUND … / … CLEARED banner on the robot that found or cleared a target). Stop it with `Ctrl+C` and run the clean-up below before the next run.

The same stages can be run by hand in 9 terminals, in this order:

| # | Component | Command (summary) |
|---|---|---|
| 1 | PX4 ↔ ROS 2 DDS | `MicroXRCEAgent udp4 -p 8888` |
| 2 | Simulator | `gz sim -r worlds/house_garden.sdf` |
| 3 | Spawn | `ros2 launch launch/phase3/spawn_swarm.launch.py` |
| 4 | Autopilot | PX4 SITL standalone, attached to `x500_downward_cam` |
| 5 | Bridge | `ros2 launch launch/phase3/unified_swarm_bridge.launch.py` |
| 6 | SLAM + Nav2 ×3 | `ros2 launch launch/phase3/swarm_navigation.launch.py` |
| 7 | Map merge + coordination | `static_map_tfs.launch.py`, `merge_node`, `shared_map_relay`, `ros2 launch explore_swarm explore.launch.py` |
| 8 | Drone mission | `ros2 run explore_swarm aerial_scout_node` |
| 9 | Visualization | `rviz2` (fixed frame `shared_map`) |

<details>
<summary><b>Manual 9-terminal bringup</b> (click to expand)</summary>

**Clean up** leftover processes before a fresh run:
```bash
pkill -9 -f "gz sim|ruby.*gz" 2>/dev/null || true
pkill -9 -f "px4|MicroXRCEAgent|parameter_bridge|slam_toolbox|nav2_|merge_node|shared_map_relay|frontier_detector|goal_assigner|aerial_scout_node|rover_vision_node|rover_scan_filter|wait_for_nav2|robot_markers|static_transform_publisher|rviz2" 2>/dev/null || true
rm -f /dev/shm/fastrtps_* 2>/dev/null || true   # stale DDS shared memory from killed processes
```

In terminals 3 and 5–9, first run:
```bash
cd ~/swarm-search && source /opt/ros/humble/setup.bash && source install/setup.bash
```

**T1 — PX4 ↔ ROS 2 DDS**
```bash
MicroXRCEAgent udp4 -p 8888
```

**T2 — Gazebo Sim** (the first three exports are the WSL2 software-rendering fix)
```bash
unset MESA_D3D12_DEFAULT_ADAPTER_NAME
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export GZ_SIM_RESOURCE_PATH=~/swarm-search/models:~/.gazebo/models:~/PX4-Autopilot/Tools/simulation/gz/models
gz sim -r ~/swarm-search/worlds/house_garden.sdf
```

**T3 — Spawn the drone and 3 rovers** (wait until the house has loaded; poses come from the scenario config)
```bash
ros2 launch launch/phase3/spawn_swarm.launch.py
```

**T4 — PX4 SITL** (standalone, attached to the spawned drone)
```bash
cd ~/PX4-Autopilot
export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=house_garden
export PX4_GZ_MODEL_NAME=x500_downward_cam PX4_SIM_MODEL=gz_x500
./build/px4_sitl_default/bin/px4
```

**T5 — ROS 2 ↔ Gazebo bridge**
```bash
ros2 launch launch/phase3/unified_swarm_bridge.launch.py
```

**T6 — SLAM + Nav2 for all 3 rovers**
```bash
ros2 launch launch/phase3/swarm_navigation.launch.py
```

**T7 — Map merge + coordination** (`shared_map → TB3_*/map` TFs are taken from the rover spawn poses in the scenario config)
```bash
ros2 launch launch/phase3/static_map_tfs.launch.py &
ros2 run map_merge_swarm merge_node --ros-args -p use_sim_time:=true &
ros2 run map_merge_swarm shared_map_relay --ros-args -p use_sim_time:=true &
ros2 run explore_swarm robot_markers &   # rovers + drone in RViz
ros2 launch explore_swarm explore.launch.py   # frontier_detector + goal_assigner + rover_vision_node
```

**T8 — Drone mission**
```bash
ros2 run explore_swarm aerial_scout_node
```

**T9 — RViz2**
```bash
ros2 run rviz2 rviz2 -d rviz/phase3.rviz --ros-args -p use_sim_time:=true
```
`rviz/phase3.rviz` (fixed frame `shared_map`): map, robots with labels, targets (red sphere Enemy, yellow cube Medical, green ring Cleared), the drone tour, frontiers, rover paths and lidar, and a Debug group (TF, frontier poses, grid) that is off by default.

**Test modes**
- *Ground only:* skip T1, T4 and T8, and spawn with `spawn_swarm.launch.py drone:=false`.
- *Drone only:* skip T6 and T7, and spawn with `spawn_swarm.launch.py rovers:=false`.

**Fly the drone again** after it lands (with `bringup.launch.py`, start it with `scout:=false` so you can do this): stop T8 with `Ctrl+C`, wait a few seconds, then run `aerial_scout_node` again. After a crash, stop T4 and T8, remove the drone with `gz service -s /world/house_garden/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "x500_downward_cam", type: 2'`, spawn it again with `spawn_swarm.launch.py rovers:=false`, then restart T4 and T8. Keep `PX4_GZ_MODEL_NAME` set when you restart T4, or PX4 spawns a second drone.

</details>

### Phase 3 development log

Phase 3 was built in stages, each planned before it was implemented:

| Stage | Outcome |
|---|---|
| S1 | Forward RGB cameras on all rovers |
| S2 / S2B | Drone bringup → PX4 SITL with a game-style pygame teleop (`px4_teleop`) |
| S3 | Autonomous aerial scout with a downward camera |
| S4 | Hierarchical coordinator: detected pins take priority over frontiers |
| S5 | Air and ground in one Gazebo Sim world + anti-tip mini-rovers |
| S6 | Drone camera detections → `/detected_pins` |
| S7 | Ground confirmation, green recolor, rovers discovering targets on their own, enemy/medical roles |
| S8 | Restructure (scenario config, shared Nav2/SLAM templates, ROS-free `core/` with unit tests, one-command bringup) and hardening from full runs (scan filtering between rovers, sim-time drone control) |
| S9 | Demo polish and coordination: role colors and RViz markers, camera strip with mission events, backing out a wedged rover, right of way between rovers |

### Roadmap

- [x] Record the Phase 3 role-based mission demo
- [ ] **Phase 4, perception:** a learned detector, trained on images auto-labeled from the simulation, replaces the color markers and HSV; a thermal camera for finding people; moving people in the world that the drone can track
- [ ] **Phase 5, realistic environments:** the same team in Unity, in a realistic house, off-road and forest scenes
- [ ] **Evaluation:** 10–20 randomized target placements, comparing time to find for the full team vs no drone vs no map sharing

---

## Tech Stack

| Subsystem | Technology |
|---|---|
| **OS** | Ubuntu 22.04 LTS (native and WSL2 tested) |
| **Middleware** | ROS 2 Humble Hawksbill |
| **Simulators** | Gazebo Sim (Garden) for Phase 3 · Gazebo Classic 11 for Phase 2 |
| **Flight stack** | PX4 Autopilot SITL, offboard control through `px4_msgs` + Micro XRCE-DDS Agent |
| **Sim ↔ ROS** | `ros_gz_bridge` (Phase 3), `gazebo_ros` (Phase 2) |
| **Robots** | PX4 x500 + 3× custom mini-rovers (Phase 3) · 3× TurtleBot3 Burger (Phase 2) |
| **SLAM** | `slam_toolbox` (online asynchronous, one namespaced instance per robot) |
| **Navigation** | Nav2 (`NavfnPlanner` with A* + Regulated Pure Pursuit) |
| **Perception** | OpenCV HSV segmentation, pixel-ray projection to the ground plane |
| **Map fusion** | `map_merge_swarm` (ground-truth TF alignment + live fusion) |
| **Coordination** | `explore_swarm` (frontier detection, 6-pattern coordinator, role-based pin dispatch) |

---

## Repository Structure

```text
swarm-search/
├── src/
│   ├── explore_swarm/          # Autonomy nodes (Python, ament_python)
│   │   ├── frontier_detector.py    # /shared_map → clustered /frontiers
│   │   ├── goal_assigner.py        # Central coordinator: pins ≻ frontiers, 6 patterns
│   │   ├── core/                   # Pure-Python logic, unit-tested: grid, goal selection, pins, ENU/NED + geofence, camera projection, rover vision decisions, scan masking
│   │   ├── aerial_scout_node.py    # PX4 offboard FSM + downward-camera detection
│   │   ├── rover_vision_node.py    # Rover cameras: discover / face-spin / confirm / recolor
│   │   ├── rover_scan_filter.py    # Per-rover scans: other rovers removed (SLAM) / drawn at full size (Nav2)
│   │   ├── wait_for_nav2.py        # Bringup gate: waits until every rover's Nav2 is active
│   │   ├── robot_markers.py        # RViz markers: rovers (role color + label), drone (height + floor spot), drone tour
│   │   ├── camera_wall.py          # Mission bag -> camera strip video for the demo (role-colored frames + labels)
│   │   ├── pin_classes.py          # Pin classes (z encoding), HSV detection helpers
│   │   ├── msg_builders.py         # Shared RViz marker and pin PoseArray builders
│   │   ├── scenario.py             # Loads config/<scenario>.yaml for nodes and launch files
│   │   ├── px4_teleop.py           # Pygame keyboard flight teleop (manual testing)
│   │   └── config/house_garden.yaml  # Scenario: world, spawn poses, roles, targets, drone tour
│   ├── map_merge_swarm/        # Map merger, shared-map relay, ground-truth TF broadcaster
│   └── px4_msgs/               # PX4 uORB ↔ ROS 2 message definitions
├── launch/
│   ├── common/             # Per-robot SLAM + Nav2 launches shared by both phases
│   ├── phase2/             # Gazebo Classic spawn, saved-map localization
│   └── phase3/             # One-command bringup, ros_gz bridge, SLAM + Nav2 for all 3 rovers
├── models/                 # mini_rover (×3 namespaced SDFs), x500_downward_cam, house, burger
├── worlds/                 # house_garden.sdf (Phase 3), turtlebot3_house.world (Phase 2)
├── nav2_params/            # Shared Nav2 config (<robot_ns> filled in per rover at launch)
├── slam_params/            # Shared slam_toolbox config (<robot_ns> filled in per rover)
├── media/                  # README images
├── analysis/               # Coverage logger, CSV logs, plotting scripts
├── maps/                   # Saved team maps
└── archive/                # Early PyBullet prototype
```

---

## Phase 2 — Ground Exploration Swarm (Gazebo Classic)

> 🎬 **Demonstration Video**: [Watch 3 autonomous TurtleBots map the house world concurrently on LinkedIn](https://lnkd.in/p/exMaFqmE).

Autonomous indoor multi-robot exploration in Gazebo Classic: **three TurtleBot3 Burgers** concurrently run online SLAM and Nav2, merge local laser scans into a unified real-time team occupancy grid (`/shared_map`), and **autonomously map complex multi-room environments** (`turtlebot3_house`) using cluster-based frontier detection and intelligent coordinated goal assignment. Coverage of the environment is tracked and logged over time for quantitative benchmarking.

<!--
  Optional Phase 2 still — e.g. media/phase2/rviz_3robots.png
<p align="center"><img src="media/phase2/rviz_3robots.png" width="800" alt="Three TurtleBots mapping the house in RViz"></p>
-->

### Key Highlights & Innovations

- **Namespaced Multi-Robot Architecture**: Full multi-robot bringup with independent namespaced TF trees (`TB3_1`, `TB3_2`, `TB3_3`), individual SLAM nodes, and Nav2 stacks.
- **Ground-Truth Map Merging (`map_merge_swarm`)**: Fuses local laser occupancy grids into a single, high-fidelity `/shared_map` with real-time ground-truth spatial alignment.
- **Clustered Frontier Detection (`frontier_detector`)**: Connected-component clustering with a minimum cluster size tuned by experiment (`MIN_CLUSTER_SIZE = 9`, raised from 7) to filter out small map-noise fragments.
- **Intelligent Swarm Coordinator (`goal_assigner`)**: Implements an advanced 6-pattern multi-robot coordination architecture:
  1. **Clearance-Aware Backoff**: Offsets target goals from frontier boundaries along the robot vector (0.4m, 0.3m, 0.6m, 0.9m) and radial rings, strictly requiring confirmed free space (`value == 0`) with safety clearance $\ge 0.22\text{m}$.
  2. **Dynamic Spatial Claims**: Enforces a $1.2\text{m}$ mutual exclusion radius to prevent redundant multi-robot assignments to the same local area.
  3. **Progressive Blacklisting & Retry Budget**: Distinguishes transient aborts (60s hold) from permanent unreachable obstacle shadows (2-visit threshold blacklists unreachable points for 600s).
  4. **Active Watchdog & Escape Recoveries**: Detects kinematic stalls ($< 0.3\text{m}$ movement over 20s) and idle robots (10s without valid frontiers), issuing clearance-ranked escape nudges into open space.
  5. **Soft-Cost Ranking & Room Dispersion**:
     $$\text{Cost}(f) = d_{\text{self}} + \text{gap\_cost} + \text{wall\_cost} + \text{disperse\_penalty}$$
     Biases robots to systematically explore their current room before transitioning through doorways, while repelling robots away from teammates with a $1.2\text{m}$ personal bubble.
  6. **In-Flight Redirection**: Dynamically re-assigns robots that are en route to distant rooms ($> 3.0\text{m}$) if closer local frontiers ($\le 1.5\text{m}$) appear nearby, with 10s hysteresis to eliminate thrashing.
- **Smooth Hallway & Corner Traversal**: Costmaps tuned with `cost_scaling_factor: 3.0` and Regulated Pure Pursuit (RPP) to center robots down hallways and eliminate corner-clipping on 90° interior walls.

### Phase 2 Prerequisites & Installation

#### 1. System Dependencies
Ensure ROS 2 Humble and TurtleBot3 simulation packages are installed:
```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-turtlebot3* \
  ros-humble-gazebo-ros-pkgs \
  python3-scipy \
  python3-numpy \
  python3-matplotlib
```

#### 2. Environment Setup
Add to your `~/.bashrc`:
```bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models
```

#### 3. Build Workspace
```bash
cd ~/swarm-search
source /opt/ros/humble/setup.bash
colcon build --packages-select map_merge_swarm explore_swarm
source install/setup.bash
```

---

### Running Phase 2

You can run the full system using either the **automated one-click bringup script** (recommended) or the manual 10-terminal workflow.

#### Quick Start: Automated Bringup (Recommended)

1. **Launch simulation, 3× SLAM, 3× Nav2, and Map Fusion**:
   ```bash
   cd ~/swarm-search
   ./start_sim.sh
   ```
2. **In a second terminal, open RViz2**:
   ```bash
   ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true
   ```
   *Display topics:* Fixed Frame: `shared_map`, Map: `/shared_map`, MarkerArray: `/frontiers_markers`.
3. **In a third terminal, start autonomous exploration**:
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/swarm-search/install/setup.bash
   ros2 launch explore_swarm explore.launch.py
   ```

---

#### Alternative: Manual Multi-Terminal Workflow (T0–T9)

Launch the system across terminals **T0–T9**. In each terminal, first source the environment:
```bash
source /opt/ros/humble/setup.bash
source ~/swarm-search/install/setup.bash
export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models
cd ~/swarm-search
```

#### Terminal Workflow Overview

| Terminal | Module | Description |
|---|---|---|
| **T0** | **Gazebo Simulation** | Spawns 3 TurtleBot3s in `turtlebot3_house` |
| **T1** | **SLAM (TB3_1)** | Mapping for Robot 1 (`TB3_1/map`) |
| **T2** | **SLAM (TB3_2)** | Mapping for Robot 2 (`TB3_2/map`) |
| **T3** | **SLAM (TB3_3)** | Mapping for Robot 3 (`TB3_3/map`) |
| **T4** | **Nav2 (TB3_1)** | Navigation stack for Robot 1 |
| **T5** | **Nav2 (TB3_2)** | Navigation stack for Robot 2 |
| **T6** | **Nav2 (TB3_3)** | Navigation stack for Robot 3 |
| **T7** | **Map Merger** | Fuses scans into `/shared_map` |
| **T8** | **RViz2 Visualization** | Displays `/shared_map`, plans, and frontiers |
| **T9** | **Autonomous Exploration** | Frontier detection and coordinated assignment |

---

#### Step-by-Step Commands

##### T0 — Gazebo Simulation
```bash
mkdir -p ~/swarm-search/launch/tmp_sdf
ros2 launch ~/swarm-search/launch/phase2/multi_robot_spawn.launch.py use_sim_time:=true
```

##### T1–T3 — SLAM (One per Robot)
```bash
# T1
ros2 launch ~/swarm-search/launch/common/slam_tb3.launch.py robot_ns:=TB3_1 use_sim_time:=true

# T2
ros2 launch ~/swarm-search/launch/common/slam_tb3.launch.py robot_ns:=TB3_2 use_sim_time:=true

# T3
ros2 launch ~/swarm-search/launch/common/slam_tb3.launch.py robot_ns:=TB3_3 use_sim_time:=true
```

##### T4–T6 — Nav2 (Start after SLAM map TFs appear)
```bash
# T4
ros2 launch ~/swarm-search/launch/common/nav2_tb3.launch.py robot_ns:=TB3_1 use_sim_time:=true

# T5
ros2 launch ~/swarm-search/launch/common/nav2_tb3.launch.py robot_ns:=TB3_2 use_sim_time:=true

# T6
ros2 launch ~/swarm-search/launch/common/nav2_tb3.launch.py robot_ns:=TB3_3 use_sim_time:=true
```

##### T7 — Real-Time Map Fusion
```bash
ros2 launch map_merge_swarm map_merge.launch.py
```

##### T8 — RViz2
```bash
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true
```
*Setup in RViz:*
- **Fixed Frame**: `shared_map`
- **Map Topic**: `/shared_map`
- **Frontier Markers**: MarkerArray `/frontiers_markers`
- **Robot Plans**: Path `/TB3_1/plan`, `/TB3_2/plan`, `/TB3_3/plan`

##### T9 — Autonomous Swarm Exploration
```bash
ros2 launch explore_swarm explore.launch.py
```

---

### Quantitative Evaluation & Coverage Benchmarking

To record exploration coverage progression over time:

1. **Start the logger** (run in a separate terminal before launching exploration):
   ```bash
   cd ~/swarm-search/analysis
   python3 coverage_logger.py
   ```
2. **Start autonomous exploration** (T9).
3. Once the environment is mapped, press **Ctrl+C** on the logger.
4. **Generate the coverage curve**:
   ```bash
   python3 plot_coverage.py
   ```

![Coverage vs Time](analysis/coverage_pct.png)

---

### Operational Notes & Troubleshooting

- **Costmap Gradient (`cost_scaling_factor: 3.0`)**: Softens obstacle cost gradients, forcing global paths to center in narrow corridors (~0.9m) and preventing RPP from clipping 90° interior doorway corners.
- **Goal Tolerance (`xy_goal_tolerance: 0.25`)**: Relaxed from 0.20m to 0.25m to prevent false controller timeouts when terminating near obstacle boundaries.
- **Unreachable Obstacle Shadows**: Handled automatically by the 2-visit counter in `goal_assigner.py`; if a frontier centroid cannot be cleared after 2 completed visits, it is blacklisted for 600s.
- **Clean Shutdown**: To reset Gazebo and ROS processes between runs:
  ```bash
  pkill -9 gzserver; pkill -9 gzclient
  ros2 daemon stop; ros2 daemon start
  ```

---

## License

This project is licensed under the MIT License.
