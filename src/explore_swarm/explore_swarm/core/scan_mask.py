"""
Adjust lidar scans for other rovers (no ROS imports).

mask_rover_hits (for SLAM): remove returns that hit other rovers. Otherwise
every rover's SLAM map records the others as walls; those marks reach
/shared_map and the static costmap layer, boxing a rover in around its body.

draw_rovers (for Nav2): the lidar plane (4.5 cm up) passes above the chassis
and wheels and only clips the 6 cm lidar puck, so to Nav2 another rover looks
like a thin post and rovers collide. Each other rover is drawn into the scan
as a circle of its real footprint radius instead.
"""

from __future__ import annotations

import math

import numpy as np

ROVER_MASK_RADIUS_M = 0.25  # rover body reaches ~0.12 m from its centre, plus pose error
ROVER_BODY_RADIUS_M = 0.12  # footprint corner: chassis 0.16 x 0.14, wheels out to +-0.089


def mask_rover_hits(ranges, angle_min, angle_increment, sensor_pose, rovers,
                    radius_m=ROVER_MASK_RADIUS_M):
    """
    Replace returns that land within radius_m of a rover with +inf (no return).

    sensor_pose is (x, y, yaw) of the lidar; rovers is a list of (x, y) rover
    centres, both in the same frame. Returns (new_ranges, number_masked).
    """
    r = np.asarray(ranges, dtype=np.float64)
    if r.size == 0 or not rovers:
        return r.copy(), 0
    sx, sy, yaw = sensor_pose
    angles = angle_min + yaw + np.arange(r.size) * angle_increment
    valid = np.isfinite(r)
    hx = sx + np.where(valid, r, 0.0) * np.cos(angles)
    hy = sy + np.where(valid, r, 0.0) * np.sin(angles)
    hit = np.zeros(r.size, dtype=bool)
    for ox, oy in rovers:
        hit |= valid & ((hx - ox) ** 2 + (hy - oy) ** 2 < radius_m ** 2)
    out = r.copy()
    out[hit] = math.inf
    return out, int(hit.sum())


def draw_rovers(ranges, angle_min, angle_increment, sensor_pose, rovers,
                radius_m=ROVER_BODY_RADIUS_M):
    """
    Shorten each beam that crosses a rover's footprint circle to where it enters it.

    Beams with no valid return (inf / NaN) that cross a rover get the rover
    distance too. Same arguments as mask_rover_hits. Returns
    (new_ranges, number_changed).
    """
    r = np.asarray(ranges, dtype=np.float64)
    if r.size == 0 or not rovers:
        return r.copy(), 0
    sx, sy, yaw = sensor_pose
    angles = angle_min + yaw + np.arange(r.size) * angle_increment
    cos_a, sin_a = np.cos(angles), np.sin(angles)
    out = np.where(np.isfinite(r), r, np.inf)
    for ox, oy in rovers:
        vx, vy = ox - sx, oy - sy
        along = vx * cos_a + vy * sin_a  # distance to the closest approach point
        perp2 = vx * vx + vy * vy - along * along
        crosses = (along > 0) & (perp2 < radius_m ** 2)
        entry = along - np.sqrt(np.clip(radius_m ** 2 - perp2, 0.0, None))
        entry = np.where(crosses & (entry > 0), entry, np.inf)
        out = np.minimum(out, entry)
    changed = (out != np.where(np.isfinite(r), r, np.inf))
    result = np.where(changed, out, r)
    return result, int(changed.sum())


def rear_clearance(ranges, angle_min, angle_increment, half_width_rad=0.6):
    """
    Closest return behind the robot: beams within half_width_rad of straight back.

    Angles are in the lidar frame, which faces forward like the rover. Returns
    +inf when nothing is behind (no finite return in that arc).
    """
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = angle_min + i * angle_increment
        off = math.atan2(math.sin(a - math.pi), math.cos(a - math.pi))
        if abs(off) <= half_width_rad and r < best:
            best = r
    return best
