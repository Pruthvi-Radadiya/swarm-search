"""
Aerial target detection geometry and confirmation (no ROS imports).

pixel_to_ground projects a blob centroid from the downward camera onto the
ground plane; DetectionConfirmer needs repeated hits of a class near one spot
before a detection becomes a pin.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from explore_swarm.core.frames import rotation_matrix

# Rays flatter than this (NED down component) hit the ground too far away.
MIN_RAY_DOWN = 0.2


@dataclass(frozen=True)
class Camera:
    """Pinhole intrinsics of the drone's downward camera."""

    width: float = 320.0
    height: float = 240.0
    cx: float = 160.0
    cy: float = 120.0
    f: float = 265.7  # px
    edge_margin: float = 25.0  # px; blobs this close to the border are clipped


DOWN_CAM = Camera()


def in_frame_interior(u: float, v: float, cam: Camera = DOWN_CAM) -> bool:
    """Check that pixel (u, v) is at least cam.edge_margin from every image edge."""
    m = cam.edge_margin
    return m <= u <= cam.width - m and m <= v <= cam.height - m


def pixel_to_ground(
    u: float,
    v: float,
    q: tuple[float, float, float, float],
    height: float,
    pos_n: float,
    pos_e: float,
    cam: Camera = DOWN_CAM,
):
    """
    Project pixel (u, v) onto flat ground.

    q is the PX4 attitude (w, x, y, z); height is above ground (m); pos_n,
    pos_e is the drone's NED position. Returns the ground point (north, east)
    in PX4 NED, or None if the ray is too flat.
    """
    rx_b = -(v - cam.cy) / cam.f
    ry_b = (u - cam.cx) / cam.f
    rz_b = 1.0
    (r00, r01, r02), (r10, r11, r12), (r20, r21, r22) = rotation_matrix(q)
    rx_n = r00 * rx_b + r01 * ry_b + r02 * rz_b
    ry_n = r10 * rx_b + r11 * ry_b + r12 * rz_b
    rz_n = r20 * rx_b + r21 * ry_b + r22 * rz_b
    if rz_n <= MIN_RAY_DOWN:
        return None
    t = height / rz_n
    return pos_n + t * rx_n, pos_e + t * ry_n


class DetectionConfirmer:
    """
    Per-class hit counter: `hits` detections within `match_m` of the first one.

    All hits must fall within `window_s` of the first. A miss (too far, or
    window expired) restarts the count at the new detection.
    """

    def __init__(self, window_s: float = 2.0, match_m: float = 1.0, hits: int = 2):
        self.window_s = window_s
        self.match_m = match_m
        self.hits = hits
        self._pending = {}  # cls -> (x, y, count, first_t)

    def observe(self, x: float, y: float, cls: str, now: float):
        """Record a hit; return the confirmed (x, y) midpoint, or None."""
        pending = self._pending.get(cls)
        if pending is None:
            self._pending[cls] = (x, y, 1, now)
            return None
        px, py, count, first_t = pending
        if now - first_t > self.window_s:
            self._pending[cls] = (x, y, 1, now)
            return None
        if math.hypot(x - px, y - py) >= self.match_m:
            self._pending[cls] = (x, y, 1, now)
            return None
        count += 1
        if count >= self.hits:
            del self._pending[cls]
            return 0.5 * (px + x), 0.5 * (py + y)
        self._pending[cls] = (px, py, count, first_t)
        return None


def is_duplicate_pin(x: float, y: float, cls: str, pins, radius_m: float) -> bool:
    """Check whether pins (x, y, cls) already has a same-class pin within radius_m."""
    return any(c == cls and math.hypot(x - px, y - py) < radius_m for px, py, c in pins)
