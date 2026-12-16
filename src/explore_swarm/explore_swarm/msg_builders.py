"""Builders for the RViz markers and pin messages shared by several nodes."""

from __future__ import annotations

from geometry_msgs.msg import Pose, PoseArray
from visualization_msgs.msg import Marker


def delete_all_marker() -> Marker:
    """Build a DELETEALL marker; put it first in a MarkerArray to clear stale markers."""
    m = Marker()
    m.action = Marker.DELETEALL
    return m


def sphere_marker(frame_id, stamp, ns, marker_id, x, y, z, scale, rgba) -> Marker:
    """Build a sphere marker at (x, y, z) with diameter scale and color (r, g, b, a)."""
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.ns = ns
    m.id = marker_id
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x = float(x)
    m.pose.position.y = float(y)
    m.pose.position.z = float(z)
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = float(scale)
    m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
    return m


def pin_pose(x: float, y: float, cls: str) -> Pose:
    """Build a pin pose; class encoded in position.z (see pin_classes)."""
    # Imported here: pin_classes loads the scenario, which frontier_detector
    # (Phase 2 too) must not need just to draw markers.
    from explore_swarm.pin_classes import z_from_class

    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    p.position.z = z_from_class(cls)
    p.orientation.w = 1.0
    return p


def pin_pose_array(frame_id, stamp, pins) -> PoseArray:
    """Build a PoseArray of (x, y, cls) pins for /detected_pins."""
    pa = PoseArray()
    pa.header.frame_id = frame_id
    pa.header.stamp = stamp
    pa.poses = [pin_pose(x, y, cls) for x, y, cls in pins]
    return pa
