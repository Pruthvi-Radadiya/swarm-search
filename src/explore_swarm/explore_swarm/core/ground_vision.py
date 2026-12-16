"""
Rover-side pin decisions (no ROS imports).

Any rover may discover a pin near a known world marker; only the role rover
confirms one, and only from within ACTION_RANGE_M with the color in view.
Pins are (x, y, cls); confirmed pins are (x, y); markers are (name, x, y, cls).
"""

from __future__ import annotations

import math

from explore_swarm.core.frames import wrap_pi

DISCOVER_RANGE_M = 2.5
ACTION_RANGE_M = 1.0
SPIN_RANGE_M = 1.3  # face/spin when this close to role pin without seeing color
OPP_DEDUP_M = 2.0  # a new pin/marker this close to a known one is the same target
CONFIRMED_MATCH_M = 1.0  # a pin this close to a confirmed one is already solved
RECOLOR_MATCH_M = 2.0  # confirm -> world marker to recolor in Gazebo

# Face/spin turn rates (rad/s)
FACE_TOLERANCE_RAD = 0.3
FACE_TURN_RATE = 0.75
SWEEP_TURN_RATE = 0.45

# Role-rover actions returned by role_action()
CONFIRM = "confirm"
SCAN = "scan"
STOP_SCAN = "stop_scan"


def near_any(x: float, y: float, points, radius_m: float) -> bool:
    """Check whether any point (px, py, ...) lies within radius_m of (x, y)."""
    return any(math.hypot(x - p[0], y - p[1]) < radius_m for p in points)


def new_pins(incoming, known, confirmed):
    """Pins from incoming that are neither confirmed nor already known."""
    known = list(known)
    out = []
    for px, py, cls in incoming:
        if near_any(px, py, confirmed, CONFIRMED_MATCH_M):
            continue
        if near_any(px, py, known, OPP_DEDUP_M):
            continue
        out.append((px, py, cls))
        known.append((px, py, cls))
    return out


def unconfirmed(pins, confirmed):
    """Pins not yet confirmed."""
    return [p for p in pins if not near_any(p[0], p[1], confirmed, CONFIRMED_MATCH_M)]


def nearest_pin(rx: float, ry: float, pins, confirmed, prefer_cls=None):
    """Nearest unconfirmed pin within DISCOVER_RANGE_M: (pin or None, distance)."""
    best = None
    best_d = DISCOVER_RANGE_M
    for px, py, cls in pins:
        if prefer_cls is not None and cls != prefer_cls:
            continue
        if near_any(px, py, confirmed, CONFIRMED_MATCH_M):
            continue
        d = math.hypot(px - rx, py - ry)
        if d < best_d:
            best_d = d
            best = (px, py, cls)
    return best, best_d


def nearest_new_marker(rx: float, ry: float, markers, seen, pins, confirmed):
    """
    Nearest world marker of a seen class that is not yet pinned or confirmed.

    Returns (marker or None, distance), searching within DISCOVER_RANGE_M.
    """
    best = None
    best_d = DISCOVER_RANGE_M
    for name, mx, my, cls in markers:
        if cls not in seen:
            continue
        if near_any(mx, my, confirmed, OPP_DEDUP_M):
            continue
        if near_any(mx, my, pins, OPP_DEDUP_M):
            continue
        d = math.hypot(mx - rx, my - ry)
        if d < best_d:
            best_d = d
            best = (name, mx, my, cls)
    return best, best_d


def role_action(pin, dist: float, seen):
    """
    Decide what a role rover does about its nearest role pin this frame.

    CONFIRM: in action range with the color in view. SCAN: in action range but
    the color is not in view. STOP_SCAN: no pin, or beyond SPIN_RANGE_M.
    None: between the two ranges, so keep doing what it was doing.
    """
    if pin is not None and dist <= ACTION_RANGE_M:
        return CONFIRM if pin[2] in seen else SCAN
    if pin is None or dist > SPIN_RANGE_M:
        return STOP_SCAN
    return None


def scan_turn_rate(rx: float, ry: float, yaw: float, px: float, py: float) -> float:
    """Angular z to face the pin, or a slow sweep once roughly facing it."""
    err = wrap_pi(math.atan2(py - ry, px - rx) - yaw)
    if abs(err) > FACE_TOLERANCE_RAD:
        return FACE_TURN_RATE * (1.0 if err > 0 else -1.0)
    return SWEEP_TURN_RATE


def nearest_marker(x: float, y: float, markers, max_d: float = RECOLOR_MATCH_M):
    """Nearest world marker (any class) within max_d, or None."""
    best = None
    best_d = max_d
    for marker in markers:
        d = math.hypot(x - marker[1], y - marker[2])
        if d < best_d:
            best_d = d
            best = marker
    return best
