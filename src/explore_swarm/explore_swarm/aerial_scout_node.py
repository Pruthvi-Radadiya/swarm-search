#!/usr/bin/env python3
"""
aerial_scout_node.py - Autonomous Aerial Reconnaissance Scout for Phase 3.

Responsibilities:
1. Connects to PX4 Autopilot SITL via ROS 2 DDS (px4_msgs).
2. Autonomous State Machine: Arm -> Takeoff -> Waypoint Tour -> Hover Inspect -> Return & Land.
3. During INSPECT hover, detects red targets from /drone/camera/image_raw and publishes
   /detected_pins (PoseArray in shared_map) for priority ground dispatch.
4. House coverage remains frontier-driven; tour waypoint pins (/candidate_pins) are not used.
"""

import math
import time
from enum import Enum

import cv2
import numpy as np
import rclpy

# Standard ROS 2 messages
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# PX4 uORB message interfaces
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)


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
        super().__init__("aerial_scout_node")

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
        # Downward Camera & Swarm Perception (/detected_pins only)
        # ------------------------------------------------------------------
        self.camera_sub = self.create_subscription(
            Image, "/drone/camera/image_raw", self._camera_cb, 10
        )
        self.detected_pins_pub = self.create_publisher(PoseArray, "/detected_pins", 10)
        self.debug_img_pub = self.create_publisher(
            Image, "/drone/camera/detections", 10
        )

        # ------------------------------------------------------------------
        # Drone State Variables
        # ------------------------------------------------------------------
        self.current_state = ScoutState.INIT
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.nav_state = 0
        self.arming_state = 0
        self.yaw = 0.0
        self.detected_pins = []  # List of (x, y) tuples in shared_map
        self.q = (1.0, 0.0, 0.0, 0.0)  # (w, x, y, z)

        # Flight Parameters
        self.cruise_altitude = (
            -3.2
        )  # PX4 NED frame: negative is UP (3.2m height, safely clears all 2.5m walls)
        self.acceptance_radius = 0.50  # meters (waypoint arrival tolerance)

        # Imaginary Software Geofence in Gazebo ENU (house + ~1m margin, 5m ceiling)
        self.geofence_x_min = -8.5
        self.geofence_x_max = 8.5
        self.geofence_y_min = -6.0
        self.geofence_y_max = 6.5
        self.geofence_max_alt = 5.0

        # ------------------------------------------------------------------
        # Waypoints: Exact Room Centers & Furniture Positions
        # ------------------------------------------------------------------
        # Drone spawns outside south courtyard at (0.5, -3.2) in Gazebo ENU.
        # Waypoints are defined in authentic Gazebo House ENU coordinates:
        #   Gazebo X = East,  Gazebo Y = North
        self.spawn_gazebo_x = 0.5
        self.spawn_gazebo_y = -3.2

        self.house_waypoints = [
            (0.88, -0.58),  # 1. Entrance Courtyard (directly above Mailbox)
            (6.36, -2.73),  # 2. East Dining Area (centered between Cafe Tables)
            (4.88, 2.93),  # 3. Northeast Kitchen (directly above Marble Table)
            (1.88, 1.91),  # 4. Northeast Kitchen / Prep Area (directly above Trash Can)
            (-0.50, 0.80),  # 5. Main Hall / Living Room Center
            (-2.66, 2.42),  # 6. West-Central Room (directly above Large Wooden Table)
            (
                -4.69,
                4.89,
            ),  # 7. Northwest Bedroom (directly above Trash Can 0 & Bookshelf)
            (-6.00, 3.00),  # 8. Northwest Bedroom Main Center
            (-6.30, -1.50),  # 9. Southwest Storage Room Center
        ]

        # ------------------------------------------------------------------
        # Coordinate Frame Conversion: Gazebo (ENU) -> PX4 Local (NED)
        # ------------------------------------------------------------------
        # Gazebo ENU: X_gazebo = East,  Y_gazebo = North, Z_gazebo = Up
        # PX4 NED:    X_px4 = North,    Y_px4 = East,     Z_px4 = Down
        # Therefore:
        #   X_px4 =  (Y_gazebo - Y_spawn)  [North displacement]
        #   Y_px4 =  (X_gazebo - X_spawn)  [East displacement]
        # ------------------------------------------------------------------
        self.waypoints = [
            (gy - self.spawn_gazebo_y, gx - self.spawn_gazebo_x)
            for (gx, gy) in self.house_waypoints
        ]
        self.current_wp_idx = 0
        self.inspect_start_time = None

        # ------------------------------------------------------------------
        # 10 Hz Control Loop Timer (Heartbeat + Trajectory)
        # ------------------------------------------------------------------
        self.timer_step = 0
        self.timer = self.create_timer(0.1, self._control_loop)
        self.get_logger().info(
            "🚁 Aerial Scout Node initialized. Ready to commence reconnaissance."
        )

    def _status_cb(self, msg: VehicleStatus):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def _odom_cb(self, msg: VehicleOdometry):
        # In PX4: msg.position is [North(x), East(y), Down(z)]
        self.pos_x = msg.position[0]
        self.pos_y = msg.position[1]
        self.pos_z = msg.position[2]
        self.q = (float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3]))
        w, x, y, z = float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3])
        self.yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _publish_detected_pin(self, x: float, y: float):
        # Deduplicate within 2.0m
        for px, py in self.detected_pins:
            if math.hypot(x - px, y - py) < 2.0:
                return
        self.detected_pins.append((x, y))

        pin_array = PoseArray()
        pin_array.header.stamp = self.get_clock().now().to_msg()
        pin_array.header.frame_id = "shared_map"
        for px, py in self.detected_pins:
            p = Pose()
            p.position.x = float(px)
            p.position.y = float(py)
            p.position.z = 0.0
            pin_array.poses.append(p)

        self.detected_pins_pub.publish(pin_array)
        self.get_logger().info(
            f"🎯 [CAMERA DETECTED] Red target at ({x:.2f}, {y:.2f}) -> /detected_pins"
        )

    def _camera_cb(self, msg: Image):
        # Only pin while hovering (INSPECT). Cruising tilt caused the same red box
        # to project to two different shared_map positions as it entered/left the frame.
        if self.current_state != ScoutState.INSPECT:
            return
        h = -self.pos_z
        if h < 2.5:
            return

        # Gate on nearly-level flight (< ~3.5 deg tilt) to avoid camera/odom lag shifts at low Gazebo RTF
        w, qx, qy, qz = self.q
        roll = math.atan2(2.0 * (w * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        sin_p = max(-1.0, min(1.0, 2.0 * (w * qy - qz * qx)))
        pitch = math.asin(sin_p)
        if abs(roll) > 0.06 or abs(pitch) > 0.06:
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)

        # Red wraps around 0 and 180 in OpenCV HSV
        mask1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
        mask2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(mask1, mask2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        debug_img = img.copy()

        cx, cy, f = 160.0, 120.0, 265.7
        w, qx, qy, qz = self.q
        # 3x3 Rotation Matrix R(q): body -> PX4 NED
        r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
        r01 = 2.0 * (qx * qy - qz * w)
        r02 = 2.0 * (qx * qz + qy * w)
        r10 = 2.0 * (qx * qy + qz * w)
        r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
        r12 = 2.0 * (qy * qz - qx * w)
        r20 = 2.0 * (qx * qz - qy * w)
        r21 = 2.0 * (qy * qz + qx * w)
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

        for c in contours:
            if cv2.contourArea(c) < 350:
                continue
            M = cv2.moments(c)
            if M["m00"] == 0:
                continue
            u = M["m10"] / M["m00"]
            v = M["m01"] / M["m00"]
            if not (25.0 <= u <= 295.0 and 25.0 <= v <= 215.0):
                continue  # Ignore clipped detections near image edges

            # Draw box + centroid for RViz2 /drone/camera/detections
            x_b, y_b, w_b, h_b = cv2.boundingRect(c)
            cv2.rectangle(debug_img, (x_b, y_b), (x_b + w_b, y_b + h_b), (0, 255, 0), 2)
            cv2.circle(debug_img, (int(u), int(v)), 4, (0, 255, 255), -1)

            # Ray in drone body frame (+X forward, +Y right, +Z down)
            rx_b = -(v - cy) / f
            ry_b = (u - cx) / f
            rz_b = 1.0

            # Rotate ray into PX4 NED world frame
            rx_n = r00 * rx_b + r01 * ry_b + r02 * rz_b
            ry_n = r10 * rx_b + r11 * ry_b + r12 * rz_b
            rz_n = r20 * rx_b + r21 * ry_b + r22 * rz_b

            if rz_n <= 0.2:
                continue  # Ray pointing near/above horizon

            t = h / rz_n
            world_x = self.spawn_gazebo_x + (self.pos_y + t * ry_n)
            world_y = self.spawn_gazebo_y + (self.pos_x + t * rx_n)
            self._publish_detected_pin(world_x, world_y)

        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = "rgb8"
        out_msg.step = msg.width * 3
        out_msg.data = debug_img.tobytes()
        self.debug_img_pub.publish(out_msg)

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
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_cmd_pub.publish(cmd)

    def publish_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(msg)

    def _clamp_to_geofence(self, px4_x: float, px4_y: float, px4_z: float):
        """Clamp PX4 NED setpoint to the Gazebo ENU imaginary geofence."""
        gx = self.spawn_gazebo_x + px4_y
        gy = self.spawn_gazebo_y + px4_x
        alt = -px4_z

        clamped_gx = max(self.geofence_x_min, min(self.geofence_x_max, gx))
        clamped_gy = max(self.geofence_y_min, min(self.geofence_y_max, gy))
        clamped_alt = min(self.geofence_max_alt, alt)

        if (clamped_gx, clamped_gy, clamped_alt) != (gx, gy, alt):
            self.get_logger().warn(
                f"🛡️ Geofence clamped setpoint ({gx:.2f}, {gy:.2f}, z={alt:.2f}) -> "
                f"({clamped_gx:.2f}, {clamped_gy:.2f}, z={clamped_alt:.2f})",
                throttle_duration_sec=2.0,
            )

        return (
            clamped_gy - self.spawn_gazebo_y,
            clamped_gx - self.spawn_gazebo_x,
            -clamped_alt,
        )

    def _is_outside_geofence(self, margin: float = 0.3) -> bool:
        """Return True if current drone pose exceeds the ENU geofence."""
        gx = self.spawn_gazebo_x + self.pos_y
        gy = self.spawn_gazebo_y + self.pos_x
        alt = -self.pos_z
        return (
            gx < self.geofence_x_min - margin
            or gx > self.geofence_x_max + margin
            or gy < self.geofence_y_min - margin
            or gy > self.geofence_y_max + margin
            or alt > self.geofence_max_alt + margin
        )

    def publish_position_setpoint(self, x, y, z, yaw=0.0):
        cx, cy, cz = self._clamp_to_geofence(float(x), float(y), float(z))
        sp = TrajectorySetpoint()
        sp.position = [float(cx), float(cy), float(cz)]
        sp.yaw = float(yaw)
        sp.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(sp)

    def _control_loop(self):
        # 1. Always publish heartbeat
        self.publish_offboard_heartbeat()
        self.timer_step += 1

        # Current altitude (positive height above ground)
        current_altitude = -self.pos_z

        # Imaginary Geofence Breach Guard during active flight
        if (
            self.current_state in (ScoutState.CRUISE, ScoutState.INSPECT)
            and self._is_outside_geofence()
        ):
            self.get_logger().warn(
                "🚨 Geofence breached! Aborting tour and returning home.",
                throttle_duration_sec=2.0,
            )
            self.current_state = ScoutState.RETURN_HOME

        # -------------------------------------------------------------
        # STATE 0: INIT (Wait 1.5s for DDS stream, then switch to Offboard & Arm)
        # -------------------------------------------------------------
        if self.current_state == ScoutState.INIT:
            # Hold current position while starting offboard stream
            self.publish_position_setpoint(0.0, 0.0, self.pos_z)

            if self.timer_step >= 15:  # 1.5s of stream
                is_offboard = self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                is_armed = self.arming_state == VehicleStatus.ARMING_STATE_ARMED

                if is_offboard and is_armed:
                    self.get_logger().info(
                        "🚁 Offboard & Armed confirmed! Taking off..."
                    )
                    self.current_state = ScoutState.TAKEOFF
                elif self.timer_step % 10 == 0:
                    self.get_logger().info(
                        f"🚁 Switching to Offboard & Arming (nav={self.nav_state}, arm={self.arming_state})..."
                    )
                    if not is_offboard:
                        self.send_cmd(
                            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                            param1=1.0,
                            param2=6.0,
                        )
                    if not is_armed:
                        self.send_cmd(
                            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                            param1=1.0,
                        )

        # -------------------------------------------------------------
        # STATE 1: TAKEOFF (Climb vertically to safe cruise altitude)
        # -------------------------------------------------------------
        elif self.current_state == ScoutState.TAKEOFF:
            # Command vertical climb to cruise altitude while locking horizontal (0, 0)
            self.publish_position_setpoint(0.0, 0.0, self.cruise_altitude)

            # Strict safety gate: must reach at least 3.0m vertically before horizontal travel
            if current_altitude >= 3.0:
                self.get_logger().info(
                    f"✅ Safe clearance reached! Altitude: {current_altitude:.2f}m. Commencing room tour."
                )
                self.current_state = ScoutState.CRUISE
            elif self.timer_step % 10 == 0:
                self.get_logger().info(
                    f"⏳ Climbing vertically... Current altitude: {current_altitude:.2f}m / 3.20m target. Holding (0,0)."
                )

        # -------------------------------------------------------------
        # STATE 2: CRUISE (Navigate to current room waypoint)
        # -------------------------------------------------------------
        elif self.current_state == ScoutState.CRUISE:
            target_x, target_y = self.waypoints[self.current_wp_idx]
            self.publish_position_setpoint(target_x, target_y, self.cruise_altitude)

            # Compute horizontal distance to waypoint
            dist = ((self.pos_x - target_x) ** 2 + (self.pos_y - target_y) ** 2) ** 0.5
            if dist < self.acceptance_radius:
                self.get_logger().info(
                    f"🔎 Reached Room Waypoint {self.current_wp_idx + 1}/{len(self.waypoints)} "
                    f"at ({target_x:.2f}, {target_y:.2f}). Inspecting room..."
                )
                self.inspect_start_time = time.time()
                self.current_state = ScoutState.INSPECT

        # -------------------------------------------------------------
        # STATE 3: INSPECT (Hover for 3s, drop Candidate Pin)
        # -------------------------------------------------------------
        elif self.current_state == ScoutState.INSPECT:
            target_x, target_y = self.waypoints[self.current_wp_idx]
            # Hold position rock-solid
            self.publish_position_setpoint(target_x, target_y, self.cruise_altitude)

            # After 3 seconds of stable hover (_camera_cb may publish /detected_pins)
            if time.time() - self.inspect_start_time >= 3.0:
                # Move to next waypoint or return home
                self.current_wp_idx += 1
                if self.current_wp_idx < len(self.waypoints):
                    self.current_state = ScoutState.CRUISE
                else:
                    self.get_logger().info(
                        "🏁 All rooms surveyed! Returning to home base..."
                    )
                    self.current_state = ScoutState.RETURN_HOME

        # -------------------------------------------------------------
        # STATE 4: RETURN HOME (Fly back to origin 0, 0)
        # -------------------------------------------------------------
        elif self.current_state == ScoutState.RETURN_HOME:
            self.publish_position_setpoint(0.0, 0.0, self.cruise_altitude)

            dist_home = (self.pos_x**2 + self.pos_y**2) ** 0.5
            if dist_home < self.acceptance_radius:
                self.get_logger().info("🏠 Overhead home base. Landing...")
                self.send_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.current_state = ScoutState.LAND

        # -------------------------------------------------------------
        # STATE 5: LANDING
        # -------------------------------------------------------------
        elif self.current_state == ScoutState.LAND:
            if current_altitude < 0.2:
                self.get_logger().info(
                    "✅ Touchdown confirmed. Disarming. Mission Complete!"
                )
                self.send_cmd(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0
                )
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
