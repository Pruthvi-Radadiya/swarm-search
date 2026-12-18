#!/usr/bin/env python3
"""
rover_scan_filter.py - per-rover scans adjusted for the other rovers.

Subscribes /<rover>/scan for every rover in the scenario and publishes:
  /<rover>/scan_filtered  other rovers removed (+inf): for SLAM, so rovers
                          never become walls in /shared_map
  /<rover>/scan_nav       other rovers drawn at their real footprint: for the
                          Nav2 costmaps. The lidar plane passes over the rovers'
                          chassis and wheels and only clips the 6 cm lidar puck,
                          so with the raw scan rovers look like thin posts to
                          each other and collide.

Rover and lidar poses come from TF in shared_map (latest available). Until
those transforms exist (e.g. before SLAM starts) scans pass through unchanged.
"""

from array import array

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from explore_swarm.core.frames import yaw_from_quat
from explore_swarm.core.scan_mask import draw_rovers, mask_rover_hits
from explore_swarm.scenario import load_scenario

FRAME = "shared_map"


class RoverScanFilter(Node):
    def __init__(self):
        super().__init__(
            "rover_scan_filter",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, value=True)],
        )
        self.rovers = load_scenario().rover_names
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._masked = {ns: 0 for ns in self.rovers}
        self._pubs = {}
        self._nav_pubs = {}
        for ns in self.rovers:
            self._pubs[ns] = self.create_publisher(LaserScan, f"/{ns}/scan_filtered", 10)
            self._nav_pubs[ns] = self.create_publisher(LaserScan, f"/{ns}/scan_nav", 10)
            self.create_subscription(
                LaserScan, f"/{ns}/scan",
                lambda msg, n=ns: self._on_scan(n, msg), qos_profile_sensor_data,
            )
        self.create_timer(30.0, self._report)
        self.get_logger().info(
            "rover_scan_filter: /<rover>/scan -> /<rover>/scan_filtered (SLAM), "
            f"/<rover>/scan_nav (Nav2) for {self.rovers}"
        )

    def _pose(self, frame):
        t = self.tf_buffer.lookup_transform(FRAME, frame, Time())
        q = t.transform.rotation
        return (
            t.transform.translation.x,
            t.transform.translation.y,
            yaw_from_quat(q.x, q.y, q.z, q.w),
        )

    def _on_scan(self, ns, msg: LaserScan):
        try:
            sensor = self._pose(msg.header.frame_id)
            others = [self._pose(f"{o}/base_footprint")[:2] for o in self.rovers if o != ns]
        except Exception:
            self._pubs[ns].publish(msg)  # no TF yet: pass through
            self._nav_pubs[ns].publish(msg)
            return
        raw = msg.ranges
        nav, _ = draw_rovers(raw, msg.angle_min, msg.angle_increment, sensor, others)
        slam, n = mask_rover_hits(raw, msg.angle_min, msg.angle_increment, sensor, others)
        self._masked[ns] += n
        msg.ranges = _floats(slam)
        self._pubs[ns].publish(msg)
        msg.ranges = _floats(nav)
        self._nav_pubs[ns].publish(msg)

    def _report(self):
        if any(self._masked.values()):
            self.get_logger().info(f"masked rover returns (last 30 s): {self._masked}")
        self._masked = {ns: 0 for ns in self.rovers}


def _floats(ranges):
    return array("f", ranges.astype("float32").tobytes())


def main(args=None):
    rclpy.init(args=args)
    node = RoverScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
