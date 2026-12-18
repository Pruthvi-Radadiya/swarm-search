"""
Frame conversions and the drone geofence (no ROS imports).

Gazebo ENU (= shared_map): x = east,  y = north, z = up.
PX4 local NED:             x = north, y = east,  z = down.
The PX4 local origin is the drone spawn pose, so:
    ned_x = enu_y - spawn_y    (north displacement)
    ned_y = enu_x - spawn_x    (east displacement)
    ned_z = -altitude
Quaternions from PX4 are (w, x, y, z); those from ROS TF are (x, y, z, w).
"""

from __future__ import annotations

import math


def wrap_pi(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    """Yaw (rad) of a ROS-ordered quaternion (x, y, z, w)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def roll_pitch(q: tuple[float, float, float, float]) -> tuple[float, float]:
    """Roll and pitch (rad) of a PX4-ordered quaternion (w, x, y, z)."""
    w, qx, qy, qz = q
    roll = math.atan2(2.0 * (w * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sin_p = max(-1.0, min(1.0, 2.0 * (w * qy - qz * qx)))
    return roll, math.asin(sin_p)


def is_level(q: tuple[float, float, float, float], max_tilt_rad: float) -> bool:
    """Check that both roll and pitch are within max_tilt_rad."""
    roll, pitch = roll_pitch(q)
    return abs(roll) <= max_tilt_rad and abs(pitch) <= max_tilt_rad


def rotation_matrix(q: tuple[float, float, float, float]):
    """3x3 rotation matrix (body -> NED) of a PX4-ordered quaternion (w, x, y, z)."""
    w, qx, qy, qz = q
    return (
        (
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * w),
            2.0 * (qx * qz + qy * w),
        ),
        (
            2.0 * (qx * qy + qz * w),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * w),
        ),
        (
            2.0 * (qx * qz - qy * w),
            2.0 * (qy * qz + qx * w),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ),
    )


def enu_to_ned(gx: float, gy: float, spawn_x: float, spawn_y: float):
    """Gazebo ENU (x, y) -> PX4 local NED (north, east)."""
    return gy - spawn_y, gx - spawn_x


def ned_to_enu(north: float, east: float, spawn_x: float, spawn_y: float):
    """PX4 local NED (north, east) -> Gazebo ENU (x, y)."""
    return spawn_x + east, spawn_y + north


def clamp_to_geofence(gx: float, gy: float, alt: float, fence):
    """
    Clamp an ENU point and altitude into the geofence.

    fence has x_min, x_max, y_min, y_max, max_alt_m (scenario.Geofence).
    Returns (x, y, alt); compare with the input to see if it was clamped.
    """
    return (
        max(fence.x_min, min(fence.x_max, gx)),
        max(fence.y_min, min(fence.y_max, gy)),
        min(fence.max_alt_m, alt),
    )


def outside_geofence(gx: float, gy: float, alt: float, fence, margin: float) -> bool:
    """Check whether the ENU point or altitude is more than margin outside the fence."""
    return (
        gx < fence.x_min - margin
        or gx > fence.x_max + margin
        or gy < fence.y_min - margin
        or gy > fence.y_max + margin
        or alt > fence.max_alt_m + margin
    )
