"""Stage 7.5 — pin class encoding and HSV helpers (enemy=red, medical=orange)."""

from __future__ import annotations

import math

import cv2
from explore_swarm.scenario import load_scenario
import numpy as np

# Pose.position.z on /detected_pins and /target_confirmed
Z_ENEMY = 1.0
Z_MEDICAL = 2.0

ENEMY = "enemy"
MEDICAL = "medical"

CLASS_FROM_Z = {
    1: ENEMY,
    2: MEDICAL,
}
Z_FROM_CLASS = {
    ENEMY: Z_ENEMY,
    MEDICAL: Z_MEDICAL,
}

_SCENARIO = load_scenario()

# Which rover may claim / confirm each class (role: null = frontiers only).
# Defined per rover in config/<scenario>.yaml.
ROVER_ROLE = {r.name: r.role for r in _SCENARIO.rovers}
ROLE_ROVER = {r.role: r.name for r in _SCENARIO.rovers if r.role is not None}

# RViz marker / debug-box RGB. Display only: the world pins stay red and orange
# for the HSV masks below, but red vs orange is hard to tell apart on the map.
CLASS_COLOR = {
    ENEMY: (1.0, 0.1, 0.1),
    MEDICAL: (1.0, 0.85, 0.0),
}

# (name, x, y, class) from config/<scenario>.yaml; must match the world SDF
WORLD_MARKERS = [(t.name, t.x, t.y, t.cls) for t in _SCENARIO.targets]
SNAP_RANGE_M = 2.5  # aerial/ground detections must land near a known marker

MIN_BLOB_AREA = 350
MIN_MEDICAL_BLOB_AREA = 500  # stricter — wood/furniture false oranges


def class_from_z(z: float) -> str:
    key = int(round(float(z)))
    return CLASS_FROM_Z.get(key, ENEMY)


def z_from_class(cls: str) -> float:
    return Z_FROM_CLASS.get(cls, Z_ENEMY)


def masks_from_hsv(hsv: np.ndarray) -> dict[str, np.ndarray]:
    """Red (enemy) and orange (medical). Orange is narrow + high-S to avoid wood FPs."""
    red1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
    red2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
    # Was H11–25 S120 — cafe tables matched; tighten to vivid orange only
    orange = cv2.inRange(hsv, np.array([12, 160, 100]), np.array([22, 255, 255]))
    return {
        ENEMY: cv2.bitwise_or(red1, red2),
        MEDICAL: orange,
    }


def largest_blob(mask: np.ndarray, min_area: float = MIN_BLOB_AREA):
    """Return (area, u, v, bbox) for largest contour or None."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_a = min_area
    for c in contours:
        a = cv2.contourArea(c)
        if a < best_a:
            continue
        M = cv2.moments(c)
        if M["m00"] == 0:
            continue
        u = M["m10"] / M["m00"]
        v = M["m01"] / M["m00"]
        best_a = a
        best = (a, u, v, cv2.boundingRect(c))
    return best


def classes_visible(img_rgb: np.ndarray, min_area: float = 400) -> set[str]:
    """Which target classes appear in an RGB image."""
    hsv = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2HSV)
    out = set()
    for cls, mask in masks_from_hsv(hsv).items():
        need = MIN_MEDICAL_BLOB_AREA if cls == MEDICAL else min_area
        if largest_blob(mask, need) is not None:
            out.add(cls)
    return out


def snap_to_world_marker(x: float, y: float, cls: str, max_dist: float = SNAP_RANGE_M):
    """
    Map a detection to the nearest same-class WORLD_MARKER.

    Returns (name, mx, my, cls) or None if nothing within max_dist.
    Rejects furniture false positives (e.g. cafe table ≠ medical marker).
    """
    best = None
    best_d = max_dist
    for name, mx, my, mcls in WORLD_MARKERS:
        if mcls != cls:
            continue
        d = math.hypot(x - mx, y - my)
        if d < best_d:
            best_d = d
            best = (name, mx, my, mcls)
    return best
