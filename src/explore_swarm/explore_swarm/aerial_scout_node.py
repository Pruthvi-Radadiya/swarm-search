#!/usr/bin/env python3
"""
aerial_scout_node.py - Autonomous Aerial Reconnaissance Scout for Phase 3.

Responsibilities:
1. Connects to PX4 Autopilot SITL via ROS 2 DDS (px4_msgs).
2. Autonomous State Machine: Arm -> Takeoff -> Waypoint Tour -> Hover Inspect -> Return & Land.
3. During CRUISE + INSPECT, detects red/orange targets (tilt gate + edge reject +
   2-hit time-window), publishes classed /detected_pins (z=1 enemy, z=2 medical).
4. House coverage remains frontier-driven; tour waypoint pins (/candidate_pins) are not used.

Frame conversions, ground projection and hit confirmation live in
explore_swarm.core.frames / explore_swarm.core.detection.
"""

import math
from enum import Enum

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import MarkerArray

# PX4 uORB message interfaces
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)

from explore_swarm.core import frames
from explore_swarm.core.mission_events import format_event, MISSION_EVENTS_TOPIC
from explore_swarm.core.detection import (
    DetectionConfirmer,
    in_frame_interior,
    is_duplicate_pin,
    pixel_to_ground,
)
from explore_swarm.msg_builders import pin_markers, pin_pose_array
from explore_swarm.pin_classes import (
    CLASS_COLOR,
    MEDICAL,
    MIN_BLOB_AREA,
    MIN_MEDICAL_BLOB_AREA,
    largest_blob,
    masks_from_hsv,
    snap_to_world_marker,
)
from explore_swarm.scenario import load_scenario

CONTROL_PERIOD_S = 0.1  # 10 Hz heartbeat + setpoints
INIT_STREAM_STEPS = 15  # stream setpoints 1.5 s before requesting offboard + arm
LOG_EVERY_STEPS = 10  # throttle state logs / arm retries to 1 Hz
ACCEPTANCE_RADIUS_M = 0.50  # waypoint arrival tolerance
INSPECT_HOVER_S = 6.0  # hover per waypoint so open targets get multiple frames
TOUCHDOWN_ALT_M = 0.2
GEOFENCE_BREACH_MARGIN_M = 0.3

# Detection gates
DETECT_MIN_ALT_M = 2.5
MAX_TILT_RAD = 0.06  # ~3.5 deg: camera/odom lag shifts at low Gazebo RTF
DETECT_WINDOW_S = 2.0  # 2 hits per class within this window (tolerates 1-frame gaps)
PIN_DEDUP_M = 2.0

# PX4 VEHICLE_CMD_DO_SET_MODE params for offboard
PX4_CUSTOM_MODE_ENABLED = 1.0
PX4_MAIN_MODE_OFFBOARD = 6.0

PIN_MARKER_Z = 0.15
PIN_MARKER_SCALE = 0.35
PIN_MARKER_ALPHA = 0.95


class ScoutState(Enum):
    INIT = 0
    TAKEOFF = 1
    CRUISE = 2
    INSPECT = 3
    RETURN_HOME = 4
    LAND = 5
    DONE = 6


class AerialScoutNode(Node):
    def __init__(self):
        # Sim time is required: PX4 SITL runs on Gazebo's clock, and setpoint /
        # heartbeat timestamps on wall time drift from it when the sim runs
        # slower than real time, until PX4 declares the offboard signal lost.
        super().__init__(
            "aerial_scout_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, value=True)],
        )

        # ------------------------------------------------------------------
        # QoS Profiles (Best-effort for high rate PX4 sensor data)
        # ------------------------------------------------------------------
        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ------------------------------------------------------------------
        # PX4 Publishers & Subscribers
        # ------------------------------------------------------------------
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
        )
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10
        )

        self.odom_sub = self.create_subscription(
            VehicleOdometry, "/fmu/out/vehicle_odometry", self._odom_cb, qos_px4
        )
        self.status_sub = self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self._status_cb, qos_px4
        )

        # ------------------------------------------------------------------
        # Downward Camera & Swarm Perception
        # ------------------------------------------------------------------
        self.camera_sub = self.create_subscription(
            Image, "/drone/camera/image_raw", self._camera_cb, 10
        )
        self.detected_pins_pub = self.create_publisher(PoseArray, "/detected_pins", 10)
        self.events_pub = self.create_publisher(String, MISSION_EVENTS_TOPIC, 10)  # video only
        self.detected_pins_markers_pub = self.create_publisher(
            MarkerArray, "/detected_pins_markers", 10
        )
        self.debug_img_pub = self.create_publisher(
            Image, "/drone/camera/detections", 10
        )
        self.confirmer = DetectionConfirmer(window_s=DETECT_WINDOW_S)

        # ------------------------------------------------------------------
        # Drone state (PX4 local NED)
        # ------------------------------------------------------------------
        self.current_state = ScoutState.INIT
        self.pos_x = 0.0  # north
        self.pos_y = 0.0  # east
        self.pos_z = 0.0  # down
        self.nav_state = 0
        self.arming_state = 0
        self.detected_pins = []  # List of (x, y, cls) in shared_map
        self.q = (1.0, 0.0, 0.0, 0.0)  # (w, x, y, z)

        # ------------------------------------------------------------------
        # Scenario: spawn, geofence and tour from config/<scenario>.yaml
        # (Gazebo ENU: X = East, Y = North; same frame as shared_map)
        # ------------------------------------------------------------------
        drone = load_scenario().drone

        # PX4 NED frame: negative is UP
        self.cruise_altitude = -drone.cruise_altitude_m
        self.takeoff_clearance = drone.takeoff_clearance_m
        self.geofence = drone.geofence

        # PX4 local frame origin = drone spawn pose
        self.spawn_gazebo_x = drone.spawn.x
        self.spawn_gazebo_y = drone.spawn.y

        # Tour waypoints converted to PX4 NED (north, east)
        self.waypoints = [
            frames.enu_to_ned(gx, gy, self.spawn_gazebo_x, self.spawn_gazebo_y)
            for (gx, gy) in drone.waypoints
        ]
        self.current_wp_idx = 0
        self.inspect_start_time = None

        self._state_handlers = {
            ScoutState.INIT: self._state_init,
            ScoutState.TAKEOFF: self._state_takeoff,
            ScoutState.CRUISE: self._state_cruise,
            ScoutState.INSPECT: self._state_inspect,
            ScoutState.RETURN_HOME: self._state_return_home,
            ScoutState.LAND: self._state_land,
        }

        self.timer_step = 0
        self.timer = self.create_timer(CONTROL_PERIOD_S, self._control_loop)
        self.get_logger().info(
            "🚁 Aerial Scout Node initialized. Ready to commence reconnaissance."
        )

    # ------------------------------------------------------------------
    # PX4 inputs
    # ------------------------------------------------------------------
    def _status_cb(self, msg: VehicleStatus):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def _odom_cb(self, msg: VehicleOdometry):
        # In PX4: msg.position is [North(x), East(y), Down(z)]
        self.pos_x = msg.position[0]
        self.pos_y = msg.position[1]
        self.pos_z = msg.position[2]
        self.q = (float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3]))

    @property
    def altitude(self) -> float:
        """Height above ground (m, positive up)."""
        return -self.pos_z

    # ------------------------------------------------------------------
    # Pin output
    # ------------------------------------------------------------------
    def _publish_pin_markers(self):
        """RViz: red spheres=enemy, yellow cubes=medical, each with its label."""
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, (px, py, cls) in enumerate(self.detected_pins):
            arr.markers.extend(pin_markers(
                "shared_map", stamp, "detected_pins", i, px, py, PIN_MARKER_Z,
                PIN_MARKER_SCALE, cls, PIN_MARKER_ALPHA,
            ))
        self.detected_pins_markers_pub.publish(arr)

    def _publish_detected_pin(self, x: float, y: float, cls: str):
        """Only publish if snapped to a known WORLD_MARKER (kills furniture FPs)."""
        snapped = snap_to_world_marker(x, y, cls)
        if snapped is None:
            self.get_logger().info(
                f"🚫 [REJECT] {cls} blob at ({x:.2f}, {y:.2f}) — no matching "
                f"world marker within snap range (likely furniture)"
            )
            return
        name, mx, my, cls = snapped
        if is_duplicate_pin(mx, my, cls, self.detected_pins, PIN_DEDUP_M):
            return
        self.detected_pins.append((mx, my, cls))

        stamp = self.get_clock().now().to_msg()
        self.detected_pins_pub.publish(
            pin_pose_array("shared_map", stamp, self.detected_pins)
        )
        self._publish_pin_markers()
        self.events_pub.publish(String(data=format_event("found", cls, "drone", mx, my)))
        self.get_logger().info(
            f"🎯 [CAMERA DETECTED] {cls} → {name} ({mx:.2f}, {my:.2f}) -> /detected_pins"
        )

    # ------------------------------------------------------------------
    # Camera detection
    # ------------------------------------------------------------------
    def _camera_cb(self, msg: Image):
        # Detect in CRUISE + INSPECT. Edge reject + 2-hit time-window confirm +
        # tilt gate (strict center cyan gate removed — blocked real dets).
        if self.current_state not in (ScoutState.CRUISE, ScoutState.INSPECT):
            return
        h = self.altitude
        if h < DETECT_MIN_ALT_M:
            return
        if not frames.is_level(self.q, MAX_TILT_RAD):
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        debug_img = img.copy()

        for cls, mask in masks_from_hsv(hsv).items():
            need = MIN_MEDICAL_BLOB_AREA if cls == MEDICAL else MIN_BLOB_AREA
            blob = largest_blob(mask, need)
            if blob is None:
                continue
            _area, u, v, bbox = blob
            if not in_frame_interior(u, v):
                continue
            self._draw_blob(debug_img, cls, u, v, bbox)

            ground = pixel_to_ground(u, v, self.q, h, self.pos_x, self.pos_y)
            if ground is None:
                continue
            world_x, world_y = frames.ned_to_enu(
                ground[0], ground[1], self.spawn_gazebo_x, self.spawn_gazebo_y
            )
            confirmed = self.confirmer.observe(world_x, world_y, cls, self._now_s())
            if confirmed is not None:
                self._publish_detected_pin(confirmed[0], confirmed[1], cls)

        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = "rgb8"
        out_msg.step = msg.width * 3
        out_msg.data = debug_img.tobytes()
        self.debug_img_pub.publish(out_msg)

    @staticmethod
    def _draw_blob(img, cls, u, v, bbox):
        x_b, y_b, w_b, h_b = bbox
        cr, cg, cb = CLASS_COLOR[cls]
        cv2.rectangle(
            img,
            (x_b, y_b),
            (x_b + w_b, y_b + h_b),
            (int(cr * 255), int(cg * 255), int(cb * 255)),
            2,
        )
        cv2.circle(img, (int(u), int(v)), 4, (0, 255, 255), -1)

    # ------------------------------------------------------------------
    # PX4 outputs
    # ------------------------------------------------------------------
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def send_cmd(self, command, param1=0.0, param2=0.0):
        cmd = VehicleCommand()
        cmd.command = command
        cmd.param1 = float(param1)
        cmd.param2 = float(param2)
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        cmd.timestamp = self._now_us()
        self.vehicle_cmd_pub.publish(cmd)

    def publish_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_mode_pub.publish(msg)

    def _clamp_to_geofence(self, px4_x: float, px4_y: float, px4_z: float):
        """Clamp PX4 NED setpoint to the Gazebo ENU imaginary geofence."""
        gx, gy = frames.ned_to_enu(px4_x, px4_y, self.spawn_gazebo_x, self.spawn_gazebo_y)
        alt = -px4_z
        clamped = frames.clamp_to_geofence(gx, gy, alt, self.geofence)
        if clamped != (gx, gy, alt):
            self.get_logger().warn(
                f"🛡️ Geofence clamped setpoint ({gx:.2f}, {gy:.2f}, z={alt:.2f}) -> "
                f"({clamped[0]:.2f}, {clamped[1]:.2f}, z={clamped[2]:.2f})",
                throttle_duration_sec=2.0,
            )
        north, east = frames.enu_to_ned(
            clamped[0], clamped[1], self.spawn_gazebo_x, self.spawn_gazebo_y
        )
        return north, east, -clamped[2]

    def _is_outside_geofence(self) -> bool:
        """Return True if current drone pose exceeds the ENU geofence."""
        gx, gy = frames.ned_to_enu(
            self.pos_x, self.pos_y, self.spawn_gazebo_x, self.spawn_gazebo_y
        )
        return frames.outside_geofence(
            gx, gy, self.altitude, self.geofence, GEOFENCE_BREACH_MARGIN_M
        )

    def publish_position_setpoint(self, x, y, z, yaw=0.0):
        cx, cy, cz = self._clamp_to_geofence(float(x), float(y), float(z))
        sp = TrajectorySetpoint()
        sp.position = [float(cx), float(cy), float(cz)]
        sp.yaw = float(yaw)
        sp.timestamp = self._now_us()
        self.trajectory_pub.publish(sp)

    # ------------------------------------------------------------------
    # State machine (10 Hz)
    # ------------------------------------------------------------------
    def _control_loop(self):
        self.publish_offboard_heartbeat()
        self.timer_step += 1

        if (
            self.current_state in (ScoutState.CRUISE, ScoutState.INSPECT)
            and self._is_outside_geofence()
        ):
            self.get_logger().warn(
                "🚨 Geofence breached! Aborting tour and returning home.",
                throttle_duration_sec=2.0,
            )
            self.current_state = ScoutState.RETURN_HOME

        handler = self._state_handlers.get(self.current_state)
        if handler is not None:
            handler()

    def _log_tick(self) -> bool:
        return self.timer_step % LOG_EVERY_STEPS == 0

    def _state_init(self):
        """Stream setpoints, then request offboard mode and arming until both hold."""
        self.publish_position_setpoint(0.0, 0.0, self.pos_z)
        if self.timer_step < INIT_STREAM_STEPS:
            return

        is_offboard = self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        is_armed = self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if is_offboard and is_armed:
            self.get_logger().info("🚁 Offboard & Armed confirmed! Taking off...")
            self.current_state = ScoutState.TAKEOFF
        elif self._log_tick():
            self.get_logger().info(
                f"🚁 Switching to Offboard & Arming (nav={self.nav_state}, "
                f"arm={self.arming_state})..."
            )
            if not is_offboard:
                self.send_cmd(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=PX4_CUSTOM_MODE_ENABLED,
                    param2=PX4_MAIN_MODE_OFFBOARD,
                )
            if not is_armed:
                self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    def _state_takeoff(self):
        """Climb straight up over home; start the tour once clear of the walls."""
        self.publish_position_setpoint(0.0, 0.0, self.cruise_altitude)
        altitude = self.altitude
        if altitude >= self.takeoff_clearance:
            self.get_logger().info(
                f"✅ Safe clearance reached! Altitude: {altitude:.2f}m. "
                "Commencing room tour."
            )
            self.current_state = ScoutState.CRUISE
        elif self._log_tick():
            self.get_logger().info(
                f"⏳ Climbing vertically... Current altitude: {altitude:.2f}m / "
                f"{-self.cruise_altitude:.2f}m target. Holding (0,0)."
            )

    def _state_cruise(self):
        """Fly to the current waypoint; start inspecting on arrival."""
        target_x, target_y = self.waypoints[self.current_wp_idx]
        self.publish_position_setpoint(target_x, target_y, self.cruise_altitude)
        if math.hypot(self.pos_x - target_x, self.pos_y - target_y) < ACCEPTANCE_RADIUS_M:
            self.get_logger().info(
                f"🔎 Reached Room Waypoint {self.current_wp_idx + 1}/{len(self.waypoints)} "
                f"at ({target_x:.2f}, {target_y:.2f}). Inspecting room..."
            )
            self.inspect_start_time = self._now_s()
            self.current_state = ScoutState.INSPECT

    def _state_inspect(self):
        """Hover over the waypoint, then go to the next one or home."""
        target_x, target_y = self.waypoints[self.current_wp_idx]
        self.publish_position_setpoint(target_x, target_y, self.cruise_altitude)
        if self._now_s() - self.inspect_start_time < INSPECT_HOVER_S:
            return
        self.current_wp_idx += 1
        if self.current_wp_idx < len(self.waypoints):
            self.current_state = ScoutState.CRUISE
        else:
            self.get_logger().info("🏁 All rooms surveyed! Returning to home base...")
            self.current_state = ScoutState.RETURN_HOME

    def _state_return_home(self):
        """Fly back over the spawn point, then command PX4 to land."""
        self.publish_position_setpoint(0.0, 0.0, self.cruise_altitude)
        if math.hypot(self.pos_x, self.pos_y) < ACCEPTANCE_RADIUS_M:
            self.get_logger().info("🏠 Overhead home base. Landing...")
            self.send_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.current_state = ScoutState.LAND

    def _state_land(self):
        """Disarm once on the ground."""
        if self.altitude < TOUCHDOWN_ALT_M:
            self.get_logger().info("✅ Touchdown confirmed. Disarming. Mission Complete!")
            self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            self.current_state = ScoutState.DONE


def main(args=None):
    rclpy.init(args=args)
    node = AerialScoutNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Scout node stopped by user.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
