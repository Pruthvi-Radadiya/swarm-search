> **📍 Phase 3** · [← Phase 3 Runbook](P3-runbook.md) · [Stage 5 Plan (Unified Sim)](P3-S5-plan-unified-simulation.md) · [Status Map](../project-status-map.md)
> Status: ✅ **Implemented — INSPECT-only `/detected_pins` + 2-tier assigner**

# Phase 3 Stage 6: Aerial Camera Target Detection

### Objective
Detect red search targets from the drone downward camera during **INSPECT hover**, project them into `shared_map`, and publish `/detected_pins` so the closest idle mini-rover is dispatched. Frontiers still explore the whole house — tour waypoint `/candidate_pins` are **not used** (redundant with frontier coverage).

---

## 1. Design (2-tier only)

| Priority | Topic | Role |
|---|---|---|
| **1** | `/detected_pins` | Real camera hits — closest idle rover, no range cap |
| **2** | `/frontiers` | Full-house mapping / coverage |

Pin dispatch runs on a **1 Hz timer** (and immediately on new pin messages) so it does **not** depend on a non-empty frontier list.

---

## 2. Current Infrastructure

| Component | Status | Details |
|---|---|---|
| **Drone Downward Camera** | ✅ | `models/x500_downward_cam/model.sdf` — `320×240`, `5 Hz`, FOV `1.085 rad`, pitched down |
| **Red floor markers** | ✅ | `target_marker_{1,2,3}` in `worlds/house_garden.sdf` |
| **ROS 2 ↔ Gazebo Bridge** | ✅ | `launch/unified_swarm_bridge.launch.py` → `/drone/camera/image_raw` |
| **Scout vision** | ✅ | `aerial_scout_node.py` `_camera_cb` — **INSPECT only** + tilt gate + edge/area filters → `/detected_pins` |
| **Assigner** | ✅ | `goal_assigner.py` — closest-rover matching to `/detected_pins`, then frontiers |

---

## 3. Detection rules (`_camera_cb`)

1. Run **only** in `ScoutState.INSPECT` (hover). Cruising detections caused the same red box to project to two different map positions as it entered/left the frame.
2. Require altitude ≥ `2.5 m` and nearly level flight (`|roll|,|pitch| < 0.06 rad`).
3. HSV red mask → contours with area ≥ `350`, reject centroids within `25 px` of image border.
4. Tilt-compensated pinhole projection into `shared_map`; dedupe within `2.0 m`.
5. Debug image on `/drone/camera/detections`.

---

## 4. Verification

```bash
ros2 topic hz /drone/camera/image_raw
ros2 topic echo /detected_pins
```

RViz2: Fixed Frame `shared_map` — `/shared_map`, `/frontiers`, `/detected_pins`, `/drone/camera/detections`.

Confirm an idle rover (closest to the pin) is dispatched even when frontiers are empty or the pin is farther than 7 m.

---

## 5. Performance Notes (Gazebo RTF)
Keep `<cast_shadows>false</cast_shadows>` when possible and prefer GPU GL over `LIBGL_ALWAYS_SOFTWARE=1` so RTF stays usable during vision + 4 cameras.
