> **📍 Phase 3** · [← Phase 3 Runbook](P3-runbook.md) · [Stage 3 Plan (Aerial Scout)](P3-S3-plan-aerial-scout.md) · [Status Map](../project-status-map.md)
> Status: ✅ **Complete & Verified**

# Phase 3 Stage 4: Hierarchical Goal Assigner & Air-Ground Swarm

### Objective
Unify the ground exploration swarm (3 mini-rovers) with the aerial scout (PX4 quadrotor) into a **single coordinated heterogeneous search-and-rescue team**:
1. Run both the drone and ground rovers in the same Modern Gazebo house.
2. `goal_assigner.py` prioritizes **`/detected_pins`** (real camera hits from INSPECT hover): the **closest idle rover** is dispatched (no range cap; 1 Hz timer, not gated on frontiers).
3. Once a rover arrives within $0.8\text{m}$, the pin is `CLEARED` and the rover falls back to frontier exploration. Tour `/candidate_pins` are unused — frontiers already cover the house.

---

## 1. System Coordination Flow & Hierarchy

```mermaid
flowchart TD
    Scout["🚁 Aerial Scout\nWaypoint tour + INSPECT hover cam"]
    Pins["📍 /detected_pins (PoseArray)\nRed targets from downward camera"]
    Frontiers["🗺️ Frontier Detector\nContinuous 8-neighbor frontier clusters"]

    Scout -->|Publishes| Pins
    Frontiers -->|Publishes| Assigner["🎯 goal_assigner.py (Hierarchical Coordinator)"]
    Pins -->|Subscribes| Assigner

    subgraph Hierarchy["Assigner Decision Hierarchy"]
        Check{"Unclaimed /detected_pins?"}
        ClaimPin["🚨 PIN DISPATCH (Priority 1):\nClosest idle rover → pin (global match)"]
        NormalFrontier["🧭 FRONTIER FALLBACK (Priority 2):\nPatterns 1-6"]
    end

    Assigner --> Check
    Check -- YES --> ClaimPin
    Check -- NO --> NormalFrontier

    ClaimPin -->|NavigateToPose| Rover1["🤖 Closest rover to pin"]
    NormalFrontier -->|NavigateToPose| Rover2["🤖 Rover exploring frontiers"]
    NormalFrontier -->|NavigateToPose| Rover3["🤖 Rover exploring frontiers"]
```

---

## 2. Core Coordination Rules

### Rule 1: Dynamic Nearest-Rover Dispatch
When a new pin arrives on `/detected_pins` (or on the 1 Hz pin timer):
1. The assigner matches idle rovers to unclaimed pins by Euclidean distance (greedy closest pairs).
2. No maximum range cap — the closest idle rover always goes.
3. Dispatch does not require a non-empty `/frontiers` list.
4. **Key Constraint:** The other 2 rovers continue their frontier exploration uninterrupted.

### Rule 2: Pin Clearance Condition
- As the dispatched rover approaches the pin, the coordinator tracks its distance.
- When $d \le 0.8\text{m}$, the rover has arrived and pointed its forward camera at the target.
- The pin status changes to **`CLEARED`** and is removed from the active queue.
- The rover immediately resumes frontier exploration on the next assigner tick.

### Rule 3: Anti-Thrashing Hysteresis
- If the closest rover is already within $0.5\text{m}$ of completing its current frontier goal, it is allowed to finish its goal first, or the second-closest rover takes the pin, avoiding goal churn.

---

## 3. Implementation notes (`goal_assigner.py`)

- Subscribe to **`/detected_pins`** only (no `/candidate_pins`).
- `_dispatch_detected_pins()`: 1 Hz timer + on new pin message; greedy closest idle-rover ↔ pin matching; **no 7 m cap**.
- Frontiers remain separate in `_on_frontier`; pin-claimed rovers are skipped for frontier goals.

---

## 4. Verification & Testing Deliverables

- [x] `goal_assigner.py` listens on `/detected_pins` and dispatches closest idle rover.
- [x] Pin dispatch works without a non-empty `/frontiers` list.
- [x] Pin clearance at $0.8\text{m}$.
- [x] Environment fixes documented (NumPy $<2$ requirement for SciPy C-API compatibility).
