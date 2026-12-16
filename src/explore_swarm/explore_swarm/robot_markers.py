#!/usr/bin/env python3
"""
robot_markers.py - show the rovers and the drone in RViz, in their colors.

Publishes /robot_markers (MarkerArray, frame shared_map) at 5 Hz:
  rovers  chassis box (drawn at 1.5x the real 0.16 x 0.14 m so it reads as a
          robot next to the Nav2 path without overlapping its neighbours)
          with its heading, a heading arrow and a role label ("Medic");
          pose from TF shared_map -> <rover>/base_footprint
  drone   body + rotors at its real size and flying height, a spot on the
          floor under it, a line between the two, "Drone" above and its
          height ("4.1m") below; pose from PX4 /fmu/out/vehicle_odometry
          (local NED, origin at the spawn)

Also publishes /drone_tour_markers: the drone's waypoint tour from the
scenario config as a line on the floor, faint dashes ahead and solid behind,
with the next waypoint ringed. Progress is inferred from the drone pose (it
passed within TOUR_REACHED_M of the next waypoint at flying height), the same
order aerial_scout_node flies them in.

Colors follow the role, the same as the Gazebo models and the pin markers:
security rover red (enemy pins), medic rover yellow (medical pins), mapper
rover blue, drone white. Labels are single ASCII words: RViz's text font
draws a space (and characters it has no glyph for, like a middle dot) as a
very wide gap, so "Medic rover" shows up as two words far apart. Markers expire
after 2 s, so a robot that stops reporting disappears instead of freezing.
"""

import math

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from explore_swarm.core.frames import ned_to_enu
from explore_swarm.scenario import load_scenario

FRAME = "shared_map"
RATE_HZ = 5.0
LIFETIME_S = 2

# By role, as the chassis in models/mini_rover/model_TB3_*.sdf, the scan/path
# displays in rviz/phase3.rviz and the pin markers (pin_classes.CLASS_COLOR)
ROLE_RGB = {
    "enemy": (0.9, 0.16, 0.16),  # red
    "medical": (1.0, 0.84, 0.0),  # yellow
    None: (0.16, 0.47, 0.92),  # blue
}
ROLE_NAME = {"enemy": "Security", "medical": "Medic", None: "Mapper"}  # no spaces
DRONE_RGB = (0.95, 0.95, 0.95)  # white, as the top disc in models/x500_downward_cam
DARK_RGB = (0.1, 0.1, 0.1)

CHASSIS_M = (0.24, 0.21, 0.05)  # 1.5x the models/mini_rover chassis box (0.16 x 0.14)
LABEL_HEIGHT_M = 0.24
LABEL_OFFSET_M = 0.26  # label centre this far north of the robot
DRONE_ROTOR_OFFSET_M = 0.174  # x500 motor positions
TOUR_REACHED_M = 0.7  # aerial_scout_node accepts a waypoint at 0.5 m
TOUR_MIN_ALT_M = 1.0  # count waypoints only once airborne
DASH_M, GAP_M = 0.25, 0.2
DRONE_PROP_DIAMETER_M = 0.25


def _dashes(points, z):
    """Dashed polyline through points: start/end pairs for a LINE_LIST."""
    out = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        length = math.hypot(x1 - x0, y1 - y0)
        if length == 0:
            continue
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        d = 0.0
        while d < length:
            e = min(d + DASH_M, length)
            out.append(Point(x=x0 + ux * d, y=y0 + uy * d, z=z))
            out.append(Point(x=x0 + ux * e, y=y0 + uy * e, z=z))
            d = e + GAP_M
    return out


def _marker(ns, marker_id, mtype, rgb, alpha=1.0):
    m = Marker()
    m.header.frame_id = FRAME  # stamp 0: RViz uses the latest transform
    m.ns = ns
    m.id = marker_id
    m.type = mtype
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = alpha
    m.lifetime = Duration(sec=LIFETIME_S)
    return m


def _text(ns, marker_id, x, y, z, text, rgb):
    m = _marker(ns, marker_id, Marker.TEXT_VIEW_FACING, rgb)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.scale.z = LABEL_HEIGHT_M
    m.text = text
    return m


def _disc(ns, marker_id, x, y, z, diameter, height, rgb, alpha=1.0):
    m = _marker(ns, marker_id, Marker.CYLINDER, rgb, alpha)
    m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
    m.scale.x = m.scale.y = diameter
    m.scale.z = height
    return m


class RobotMarkers(Node):
    def __init__(self):
        super().__init__(
            "robot_markers",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, value=True)],
        )
        sc = load_scenario()
        self.rovers = list(sc.rovers)
        self.drone_spawn = sc.drone.spawn
        self.drone_ned = None  # (north, east, down) from PX4
        # Tour: spawn -> waypoints in order (aerial_scout_node flies them the same way)
        self.tour = [(self.drone_spawn.x, self.drone_spawn.y)] + [
            (float(x), float(y)) for x, y in sc.drone.waypoints
        ]
        self.tour_next = 1  # index in self.tour of the next waypoint

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(MarkerArray, "/robot_markers", 10)
        self.tour_pub = self.create_publisher(MarkerArray, "/drone_tour_markers", 10)

        try:
            from px4_msgs.msg import VehicleOdometry
        except ImportError:
            self.get_logger().warn("px4_msgs not found: drone marker disabled")
        else:
            qos_px4 = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.create_subscription(
                VehicleOdometry, "/fmu/out/vehicle_odometry", self._on_odom, qos_px4
            )
        self.create_timer(1.0 / RATE_HZ, self._publish)
        self.get_logger().info(
            f"robot_markers: {[r.name for r in self.rovers]} + drone -> /robot_markers"
        )

    def _on_odom(self, msg):
        self.drone_ned = (float(msg.position[0]), float(msg.position[1]),
                          float(msg.position[2]))

    def _rover_markers(self, rover):
        try:
            t = self.tf_buffer.lookup_transform(FRAME, f"{rover.name}/base_footprint", Time())
        except Exception:
            return []  # no SLAM pose yet
        x, y = t.transform.translation.x, t.transform.translation.y
        rgb = ROLE_RGB.get(rover.role, ROLE_RGB[None])
        ns = rover.name
        body = _marker(ns, 0, Marker.CUBE, rgb)
        body.pose.position.x, body.pose.position.y = x, y
        body.pose.position.z = CHASSIS_M[2] / 2
        body.pose.orientation = t.transform.rotation
        body.scale.x, body.scale.y, body.scale.z = CHASSIS_M
        arrow = _marker(ns, 1, Marker.ARROW, DARK_RGB)  # heading, on top of the box
        arrow.pose.position.x, arrow.pose.position.y = x, y
        arrow.pose.position.z = CHASSIS_M[2] + 0.01
        arrow.pose.orientation = t.transform.rotation
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.12, 0.05, 0.03
        name = ROLE_NAME.get(rover.role, rover.name)
        label = _text(ns, 2, x, y + LABEL_OFFSET_M, 0.3, name, rgb)
        return [body, arrow, label]

    def _drone_markers(self):
        if self.drone_ned is None:
            return []
        north, east, down = self.drone_ned
        x, y = ned_to_enu(north, east, self.drone_spawn.x, self.drone_spawn.y)
        z = max(0.0, self.drone_spawn.z - down)
        ns = "drone"
        out = [
            _disc(ns, 0, x, y, z, 0.2, 0.06, DRONE_RGB),
            _disc(ns, 1, x, y, 0.02, 0.5, 0.02, DRONE_RGB, 0.25),  # spot under it
        ]
        d = DRONE_ROTOR_OFFSET_M
        for i, (dx, dy) in enumerate(((d, d), (d, -d), (-d, d), (-d, -d))):
            out.append(_disc(ns, 2 + i, x + dx, y + dy, z, DRONE_PROP_DIAMETER_M, 0.02,
                             DRONE_RGB, 0.5))
        line = _marker(ns, 6, Marker.LINE_LIST, DRONE_RGB, 0.6)
        line.scale.x = 0.03
        line.points = [Point(x=x, y=y, z=0.02), Point(x=x, y=y, z=z)]
        out.append(line)
        out.append(_text(ns, 7, x, y + 0.42, z + 0.3, "Drone", DRONE_RGB))
        out.append(_text(ns, 8, x, y - 0.42, z + 0.3, f"{z:.1f}m", DRONE_RGB))
        return out

    def _update_tour_progress(self):
        if self.drone_ned is None or self.tour_next >= len(self.tour):
            return
        north, east, down = self.drone_ned
        x, y = ned_to_enu(north, east, self.drone_spawn.x, self.drone_spawn.y)
        if self.drone_spawn.z - down < TOUR_MIN_ALT_M:
            return
        wx, wy = self.tour[self.tour_next]
        if math.hypot(x - wx, y - wy) <= TOUR_REACHED_M:
            self.tour_next += 1

    def _tour_markers(self):
        ns = "drone_tour"
        done = _marker(ns, 0, Marker.LINE_STRIP, DRONE_RGB, 0.7)
        done.scale.x = 0.03
        done.points = [Point(x=x, y=y, z=0.03) for x, y in self.tour[:self.tour_next]]
        ahead = _marker(ns, 1, Marker.LINE_LIST, DRONE_RGB, 0.35)
        ahead.scale.x = 0.025
        ahead.points = _dashes(self.tour[self.tour_next - 1:], 0.03)
        dots = _marker(ns, 2, Marker.SPHERE_LIST, DRONE_RGB, 0.5)
        dots.scale.x = dots.scale.y = dots.scale.z = 0.1
        dots.points = [Point(x=x, y=y, z=0.03) for x, y in self.tour[1:]]
        out = [dots]
        if len(done.points) >= 2:
            out.append(done)
        if ahead.points:
            out.append(ahead)
        if self.tour_next < len(self.tour):
            nx, ny = self.tour[self.tour_next]
            out.append(_disc(ns, 3, nx, ny, 0.03, 0.4, 0.01, DRONE_RGB, 0.6))
        return out

    def _publish(self):
        arr = MarkerArray()
        for rover in self.rovers:
            arr.markers.extend(self._rover_markers(rover))
        arr.markers.extend(self._drone_markers())
        if arr.markers:
            self.pub.publish(arr)
        self._update_tour_progress()
        self.tour_pub.publish(MarkerArray(markers=self._tour_markers()))


def main(args=None):
    rclpy.init(args=args)
    node = RobotMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
