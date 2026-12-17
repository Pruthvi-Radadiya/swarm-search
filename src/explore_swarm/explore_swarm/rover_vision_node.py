#!/usr/bin/env python3
"""
rover_vision_node.py — Stage 7.3/7.4/7.5 ground handling.

Any rover may discover red or orange and publish a classed pin (RViz + assigner).
Only the role rover confirms (TB3_1=enemy, TB3_2=medical) when ≤ ACTION_RANGE.
On arrive without FOV: face the pin, then spin until the color is seen.
TB3_3 discovers only (no confirm). See ≠ solved.
"""

from __future__ import annotations

from pathlib import Path
import subprocess
import tempfile
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from explore_swarm.core import ground_vision as gv
from explore_swarm.core.frames import yaw_from_quat
from explore_swarm.core.mission_events import format_event, MISSION_EVENTS_TOPIC
from explore_swarm.msg_builders import (
    delete_all_marker,
    LABEL_OFFSET_M,
    pin_markers,
    pin_pose_array,
    sphere_marker,
    text_marker,
)
from explore_swarm.pin_classes import (
    ROVER_ROLE,
    WORLD_MARKERS,
    class_from_z,
    classes_visible,
    z_from_class,
)
from explore_swarm.scenario import load_scenario

OPP_MIN_INTERVAL_S = 0.25  # per-rover rate limit on opportunistic discovers
MIN_BLOB_AREA = 400
SCAN_MAX_S = 12.0  # max face+spin time per approach
GZ_WORLD = load_scenario().world  # gz service /world/<name>/...

PIN_MARKER_Z = 0.2
PIN_MARKER_SCALE = 0.35
PIN_MARKER_ALPHA = 0.95
CONFIRMED_MARKER_SCALE = 0.4
CONFIRMED_RGBA = (0.1, 0.9, 0.2, 0.95)
CONFIRMED_RING_M = 0.8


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
        self.events_pub = self.create_publisher(String, MISSION_EVENTS_TOPIC, 10)  # video only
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

    def _snapshot(self):
        """Return (confirmed, active + discovered pins), copied under the lock."""
        with self._lock:
            return list(self.confirmed), list(self.active_pins) + list(self.discovered_pins)

    def _on_pins(self, msg: PoseArray):
        incoming = [
            (float(p.position.x), float(p.position.y), class_from_z(p.position.z))
            for p in msg.poses
        ]
        with self._lock:
            fresh = gv.new_pins(
                incoming, self.active_pins + self.discovered_pins, self.confirmed
            )
            self.active_pins.extend(fresh)
        if fresh:
            self._publish_all_pin_markers()

    def _robot_pose_yaw(self, ns: str):
        t = self.tf_buffer.lookup_transform("shared_map", f"{ns}/base_footprint", Time())
        tr = t.transform.translation
        q = t.transform.rotation
        return tr.x, tr.y, yaw_from_quat(q.x, q.y, q.z, q.w)

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _stop_scan(self, ns: str):
        if self._scanning.get(ns):
            self.cmd_pubs[ns].publish(Twist())
            self._scanning[ns] = False
            self._scan_until[ns] = 0.0

    def _face_or_spin(self, ns: str, rx: float, ry: float, yaw: float, px: float, py: float):
        """Turn toward pin; if already facing, keep slow spin to catch under-table FOV."""
        now = self._now_s()
        if not self._scanning[ns]:
            self._scanning[ns] = True
            self._scan_until[ns] = now + SCAN_MAX_S
            self.get_logger().info(
                f"🔄 [SCAN] {ns} near pin ({px:.2f},{py:.2f}) — face/spin for camera"
            )
        if now > self._scan_until[ns]:
            self._stop_scan(ns)
            return
        tw = Twist()
        tw.angular.z = gv.scan_turn_rate(rx, ry, yaw, px, py)
        self.cmd_pubs[ns].publish(tw)

    def _camera_cb(self, ns: str, msg: Image):
        try:
            rx, ry, yaw = self._robot_pose_yaw(ns)
        except Exception:
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        seen = classes_visible(img, MIN_BLOB_AREA)
        role = ROVER_ROLE.get(ns)

        # Path A — role rover near its pin: confirm if the color is in view,
        # else face/spin (Nav2 already brought it there)
        if role is not None:
            confirmed, pins = self._snapshot()
            pin, dist = gv.nearest_pin(rx, ry, pins, confirmed, prefer_cls=role)
            action = gv.role_action(pin, dist, seen)
            if action == gv.CONFIRM:
                self._stop_scan(ns)
                self._confirm(ns, pin[0], pin[1], pin[2], dist)
                return
            if action == gv.SCAN:
                self._face_or_spin(ns, rx, ry, yaw, pin[0], pin[1])
            elif action == gv.STOP_SCAN:
                self._stop_scan(ns)

        if not seen:
            return

        # Path B — opportunistic discover (any rover, any seen class)
        now = self._now_s()
        if now - self._last_opp_t.get(ns, 0.0) < OPP_MIN_INTERVAL_S:
            return
        self._last_opp_t[ns] = now

        confirmed, pins = self._snapshot()
        marker, mdist = gv.nearest_new_marker(rx, ry, WORLD_MARKERS, seen, pins, confirmed)
        if marker is None:
            return
        name, mx, my, cls = marker
        self._discover_pin(ns, name, mx, my, cls, mdist)
        if mdist <= gv.ACTION_RANGE_M and role == cls:
            self._stop_scan(ns)
            self._confirm(ns, mx, my, cls, mdist)

    def _discover_pin(
        self, ns: str, name: str, x: float, y: float, cls: str, dist: float
    ):
        with self._lock:
            if gv.near_any(x, y, self.confirmed, gv.OPP_DEDUP_M):
                return
            if gv.near_any(x, y, self.active_pins + self.discovered_pins, gv.OPP_DEDUP_M):
                return
            self.discovered_pins.append((x, y, cls))

        stamp = self.get_clock().now().to_msg()
        self.detect_pub.publish(pin_pose_array("shared_map", stamp, [(x, y, cls)]))
        self.events_pub.publish(String(data=format_event("found", cls, ns, x, y)))
        self._publish_all_pin_markers()
        self.get_logger().info(
            f"🔎 [DISCOVER] {ns} saw {cls} near {name} at {dist:.2f}m → "
            f"pin ({x:.2f}, {y:.2f}) on /detected_pins + markers"
        )

    def _confirm(self, ns: str, x: float, y: float, cls: str, dist: float):
        with self._lock:
            if gv.near_any(x, y, self.confirmed, gv.CONFIRMED_MATCH_M):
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
        self.events_pub.publish(String(data=format_event("cleared", cls, ns, x, y)))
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
        arr.markers.append(delete_all_marker())
        stamp = self.get_clock().now().to_msg()
        confirmed, pins = self._snapshot()
        for i, (px, py, cls) in enumerate(gv.unconfirmed(pins, confirmed)):
            arr.markers.extend(pin_markers(
                "shared_map", stamp, "detected_pins", i, px, py, PIN_MARKER_Z,
                PIN_MARKER_SCALE, cls, PIN_MARKER_ALPHA,
            ))
        self.pins_markers_pub.publish(arr)

    def _publish_confirmed_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        with self._lock:
            confirmed = list(self.confirmed)
        for i, (px, py) in enumerate(confirmed):
            arr.markers.append(sphere_marker(
                "shared_map", stamp, "confirmed_pins", i, px, py, PIN_MARKER_Z,
                CONFIRMED_MARKER_SCALE, CONFIRMED_RGBA,
            ))
            ring = sphere_marker(  # flat ring under it: "done" at a glance
                "shared_map", stamp, "confirmed_pins_ring", i, px, py, 0.02,
                CONFIRMED_RING_M, (*CONFIRMED_RGBA[:3], 0.35), Marker.CYLINDER,
            )
            ring.scale.z = 0.01
            arr.markers.append(ring)
            arr.markers.append(text_marker(
                "shared_map", stamp, "confirmed_pins_label", i, px,
                py + LABEL_OFFSET_M, PIN_MARKER_Z + 0.2, "Cleared", CONFIRMED_RGBA,
            ))
        self.confirmed_markers_pub.publish(arr)

    def _recolor_nearest_marker_green(self, x: float, y: float):
        marker = gv.nearest_marker(x, y, WORLD_MARKERS)
        if marker is None:
            self.get_logger().warn(
                f"No world marker within {gv.RECOLOR_MATCH_M:.0f}m of confirm "
                f"({x:.2f}, {y:.2f}); skip gz recolor"
            )
            return
        name, mx, my, _cls = marker
        threading.Thread(
            target=self._gz_recolor, args=(name, mx, my), daemon=True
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
