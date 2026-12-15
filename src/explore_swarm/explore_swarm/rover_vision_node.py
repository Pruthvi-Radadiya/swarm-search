#!/usr/bin/env python3
"""
rover_vision_node.py — Stage 7.3/7.4/7.5 ground handling.

Any rover may discover red or orange and publish a classed pin (RViz + assigner).
Only the role rover confirms (TB3_1=enemy, TB3_2=medical) when ≤ ACTION_RANGE.
On arrive without FOV: face the pin, then spin until the color is seen.
TB3_3 discovers only (no confirm). See ≠ solved.
"""

from __future__ import annotations

import math
import subprocess
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from explore_swarm.pin_classes import (
    CLASS_COLOR,
    ROVER_ROLE,
    WORLD_MARKERS,
    class_from_z,
    classes_visible,
    z_from_class,
)
from explore_swarm.scenario import load_scenario

DISCOVER_RANGE_M = 2.5
ACTION_RANGE_M = 1.0
SPIN_RANGE_M = 1.3  # face/spin when this close to role pin without seeing color
OPP_DEDUP_M = 2.0
OPP_MIN_INTERVAL_S = 0.25
MIN_BLOB_AREA = 400
SCAN_MAX_S = 12.0  # max face+spin time per approach
GZ_WORLD = load_scenario().world  # gz service /world/<name>/...


def _yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class RoverVisionNode(Node):
    def __init__(self):
        super().__init__("rover_vision_node")
        self.robot_namespaces = load_scenario().rover_names

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # pins: (x, y, cls)
        self.active_pins = []
        self.discovered_pins = []
        self.confirmed = []  # (x, y)
        self._lock = threading.Lock()
        self._last_opp_t = {ns: 0.0 for ns in self.robot_namespaces}
        self._scan_until = {ns: 0.0 for ns in self.robot_namespaces}
        self._scanning = {ns: False for ns in self.robot_namespaces}

        self.create_subscription(PoseArray, "/detected_pins", self._on_pins, 10)
        self.detect_pub = self.create_publisher(PoseArray, "/detected_pins", 10)
        self.confirm_pub = self.create_publisher(PoseStamped, "/target_confirmed", 10)
        # Single RViz layer for aerial + rover discovers (DELETEALL + full list)
        self.pins_markers_pub = self.create_publisher(
            MarkerArray, "/detected_pins_markers", 10
        )
        self.confirmed_markers_pub = self.create_publisher(
            MarkerArray, "/confirmed_pins_markers", 10
        )
        self.cmd_pubs = {
            ns: self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
            for ns in self.robot_namespaces
        }

        for ns in self.robot_namespaces:
            topic = f"/{ns}/camera/image_raw"
            self.create_subscription(
                Image, topic, lambda msg, n=ns: self._camera_cb(n, msg), 10
            )
            self.get_logger().info(f"rover_vision listening on {topic}")

        self.create_timer(1.0, self._publish_all_pin_markers)
        self.get_logger().info(
            "rover_vision ready: all pins → /detected_pins_markers; "
            "face/spin on arrive; TB3_1 enemy / TB3_2 medical confirm"
        )

    def _on_pins(self, msg: PoseArray):
        incoming = [
            (float(p.position.x), float(p.position.y), class_from_z(p.position.z))
            for p in msg.poses
        ]
        changed = False
        with self._lock:
            confirmed = list(self.confirmed)
            known = list(self.active_pins) + list(self.discovered_pins)
            for px, py, cls in incoming:
                if any(math.hypot(px - cx, py - cy) < 1.0 for cx, cy in confirmed):
                    continue
                if any(math.hypot(px - kx, py - ky) < OPP_DEDUP_M for kx, ky, _ in known):
                    continue
                self.active_pins.append((px, py, cls))
                known.append((px, py, cls))
                changed = True
        if changed:
            self._publish_all_pin_markers()

    def _all_pins(self):
        with self._lock:
            return list(self.active_pins) + list(self.discovered_pins)

    def _robot_pose_yaw(self, ns: str):
        t = self.tf_buffer.lookup_transform("shared_map", f"{ns}/base_footprint", Time())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        return tr.x, tr.y, yaw

    def _nearest_pin(self, rx: float, ry: float, prefer_cls: str | None = None):
        with self._lock:
            confirmed = list(self.confirmed)
        pins = self._all_pins()
        best = None
        best_d = DISCOVER_RANGE_M
        for px, py, cls in pins:
            if prefer_cls is not None and cls != prefer_cls:
                continue
            if any(math.hypot(px - cx, py - cy) < 1.0 for cx, cy in confirmed):
                continue
            d = math.hypot(px - rx, py - ry)
            if d < best_d:
                best_d = d
                best = (px, py, cls)
        return best, best_d

    def _nearest_world_marker(self, rx: float, ry: float, seen: set[str]):
        with self._lock:
            confirmed = list(self.confirmed)
        pins = self._all_pins()
        best = None
        best_d = DISCOVER_RANGE_M
        for name, mx, my, cls in WORLD_MARKERS:
            if cls not in seen:
                continue
            if any(math.hypot(mx - cx, my - cy) < OPP_DEDUP_M for cx, cy in confirmed):
                continue
            if any(math.hypot(mx - px, my - py) < OPP_DEDUP_M for px, py, _ in pins):
                continue
            d = math.hypot(mx - rx, my - ry)
            if d < best_d:
                best_d = d
                best = (name, mx, my, cls)
        return best, best_d

    def _stop_scan(self, ns: str):
        if self._scanning.get(ns):
            self.cmd_pubs[ns].publish(Twist())
            self._scanning[ns] = False
            self._scan_until[ns] = 0.0

    def _face_or_spin(self, ns: str, rx: float, ry: float, yaw: float, px: float, py: float):
        """Turn toward pin; if already facing, keep slow spin to catch under-table FOV."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self._scanning[ns]:
            self._scanning[ns] = True
            self._scan_until[ns] = now + SCAN_MAX_S
            self.get_logger().info(
                f"🔄 [SCAN] {ns} near pin ({px:.2f},{py:.2f}) — face/spin for camera"
            )
        if now > self._scan_until[ns]:
            self._stop_scan(ns)
            return

        desired = math.atan2(py - ry, px - rx)
        err = _wrap_pi(desired - yaw)
        tw = Twist()
        if abs(err) > 0.3:
            tw.angular.z = 0.75 * (1.0 if err > 0 else -1.0)
        else:
            tw.angular.z = 0.45  # sweep while roughly facing
        self.cmd_pubs[ns].publish(tw)

    def _camera_cb(self, ns: str, msg: Image):
        try:
            rx, ry, yaw = self._robot_pose_yaw(ns)
        except Exception:
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        seen = classes_visible(img, MIN_BLOB_AREA)
        role = ROVER_ROLE.get(ns)

        # Path A — confirm when role pin close + color in FOV
        if role is not None:
            pin, dist = self._nearest_pin(rx, ry, prefer_cls=role)
            if pin is not None and dist <= ACTION_RANGE_M and pin[2] in seen:
                self._stop_scan(ns)
                self._confirm(ns, pin[0], pin[1], pin[2], dist)
                return
            # Within action range but color not in FOV — face then spin (Nav2 already there)
            if pin is not None and dist <= ACTION_RANGE_M and pin[2] not in seen:
                self._face_or_spin(ns, rx, ry, yaw, pin[0], pin[1])
            elif pin is None or dist > SPIN_RANGE_M:
                self._stop_scan(ns)

        if not seen:
            return

        # Path B — opportunistic discover (any rover, any seen class)
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_opp_t.get(ns, 0.0) < OPP_MIN_INTERVAL_S:
            return
        self._last_opp_t[ns] = now

        marker, mdist = self._nearest_world_marker(rx, ry, seen)
        if marker is None:
            return
        name, mx, my, cls = marker
        self._discover_pin(ns, name, mx, my, cls, mdist)
        if mdist <= ACTION_RANGE_M and role == cls:
            self._stop_scan(ns)
            self._confirm(ns, mx, my, cls, mdist)

    def _discover_pin(
        self, ns: str, name: str, x: float, y: float, cls: str, dist: float
    ):
        with self._lock:
            if any(math.hypot(x - cx, y - cy) < OPP_DEDUP_M for cx, cy in self.confirmed):
                return
            if any(
                math.hypot(x - px, y - py) < OPP_DEDUP_M
                for px, py, _ in (self.active_pins + self.discovered_pins)
            ):
                return
            self.discovered_pins.append((x, y, cls))

        pa = PoseArray()
        pa.header.stamp = self.get_clock().now().to_msg()
        pa.header.frame_id = "shared_map"
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = z_from_class(cls)
        pose.orientation.w = 1.0
        pa.poses.append(pose)
        self.detect_pub.publish(pa)
        self._publish_all_pin_markers()
        self.get_logger().info(
            f"🔎 [DISCOVER] {ns} saw {cls} near {name} at {dist:.2f}m → "
            f"pin ({x:.2f}, {y:.2f}) on /detected_pins + markers"
        )

    def _confirm(self, ns: str, x: float, y: float, cls: str, dist: float):
        with self._lock:
            if any(math.hypot(x - cx, y - cy) < 1.0 for cx, cy in self.confirmed):
                return
            self.confirmed.append((x, y))

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "shared_map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = z_from_class(cls)
        msg.pose.orientation.w = 1.0
        self.confirm_pub.publish(msg)
        self.get_logger().info(
            f"✅ [CONFIRM] {ns} ({cls}) action at ({x:.2f}, {y:.2f}) "
            f"dist={dist:.2f}m → green"
        )
        self._publish_confirmed_markers()
        self._publish_all_pin_markers()
        self._recolor_nearest_marker_green(x, y)

    def _publish_all_pin_markers(self):
        """Aerial + rover discovers on one topic so RViz always shows every cue."""
        arr = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        arr.markers.append(delete)
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            confirmed = list(self.confirmed)
            pins = list(self.active_pins) + list(self.discovered_pins)
        i = 0
        for px, py, cls in pins:
            if any(math.hypot(px - cx, py - cy) < 1.0 for cx, cy in confirmed):
                continue
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "shared_map"
            m.ns = "detected_pins"
            m.id = i
            i += 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(px)
            m.pose.position.y = float(py)
            m.pose.position.z = 0.2
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.35
            cr, cg, cb = CLASS_COLOR[cls]
            m.color.r, m.color.g, m.color.b, m.color.a = cr, cg, cb, 0.95
            arr.markers.append(m)
        self.pins_markers_pub.publish(arr)

    def _publish_confirmed_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            confirmed = list(self.confirmed)
        for i, (px, py) in enumerate(confirmed):
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "shared_map"
            m.ns = "confirmed_pins"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(px)
            m.pose.position.y = float(py)
            m.pose.position.z = 0.2
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.4
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.95
            arr.markers.append(m)
        self.confirmed_markers_pub.publish(arr)

    def _recolor_nearest_marker_green(self, x: float, y: float):
        best_name = None
        best_d = 2.0
        best_pose = None
        for name, mx, my, _cls in WORLD_MARKERS:
            d = math.hypot(x - mx, y - my)
            if d < best_d:
                best_d = d
                best_name = name
                best_pose = (mx, my)
        if best_name is None:
            self.get_logger().warn(
                f"No world marker within 2m of confirm ({x:.2f}, {y:.2f}); skip gz recolor"
            )
            return
        threading.Thread(
            target=self._gz_recolor,
            args=(best_name, best_pose[0], best_pose[1]),
            daemon=True,
        ).start()

    def _gz_recolor(self, name: str, mx: float, my: float):
        remove_req = f'name: "{name}", type: 2'
        sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><box><size>0.4 0.4 0.1</size></box></geometry>
        <material>
          <ambient>0.1 0.85 0.15 1</ambient>
          <diffuse>0.1 0.85 0.15 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""
        import tempfile
        from pathlib import Path

        tmp = Path(tempfile.gettempdir()) / f"{name}_green.sdf"
        tmp.write_text(sdf)
        create_req = (
            f'sdf_filename: "{tmp}", name: "{name}", '
            f"pose: {{position: {{x: {mx}, y: {my}, z: 0.05}}}}"
        )
        try:
            subprocess.run(
                [
                    "gz",
                    "service",
                    "-s",
                    f"/world/{GZ_WORLD}/remove",
                    "--reqtype",
                    "gz.msgs.Entity",
                    "--reptype",
                    "gz.msgs.Boolean",
                    "--timeout",
                    "3000",
                    "--req",
                    remove_req,
                ],
                check=False,
                capture_output=True,
                text=True,
            )
            r = subprocess.run(
                [
                    "gz",
                    "service",
                    "-s",
                    f"/world/{GZ_WORLD}/create",
                    "--reqtype",
                    "gz.msgs.EntityFactory",
                    "--reptype",
                    "gz.msgs.Boolean",
                    "--timeout",
                    "5000",
                    "--req",
                    create_req,
                ],
                check=False,
                capture_output=True,
                text=True,
            )
            if r.returncode == 0:
                self.get_logger().info(
                    f"🟢 Gazebo recolored {name} → green at ({mx:.2f}, {my:.2f})"
                )
            else:
                self.get_logger().warn(
                    f"gz create failed for {name}: {r.stderr or r.stdout}"
                )
        except FileNotFoundError:
            self.get_logger().warn("`gz` CLI not found; skip Gazebo recolor")
        except Exception as e:
            self.get_logger().warn(f"gz recolor error: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = RoverVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
