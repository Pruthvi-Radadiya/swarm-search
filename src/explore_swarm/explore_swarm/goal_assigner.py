"""
goal_assigner: central coordinator that sends NavigateToPose goals to every rover.

Priorities:
1. Detected pins (/detected_pins) go to the rover whose role matches the pin
   class and preempt its frontier goal; /target_confirmed clears them.
2. Otherwise idle rovers get frontiers (/frontiers) ranked by soft cost.

The map-only logic (goal backoff, claims, ranking, blacklist, escape, pin queue)
lives in explore_swarm.core; this node owns ROS I/O, TF, Nav2 actions and timers.
"""

import math

from explore_swarm.core.goal_selection import (
    claimed_by_other,
    CLAIM_RADIUS,
    escape_goal,
    find_goal,
    frontier_cost,
    in_teammate_bubble,
)
from explore_swarm.core.grid import MapGrid
from explore_swarm.core.memory import (
    arrival_hold_s,
    Blacklist,
    failure_hold_s,
    STATUS_SUCCEEDED,
    VisitCounter,
)
from explore_swarm.core.pins import ArrivalTimer, PinBook
from explore_swarm.pin_classes import class_from_z, ROLE_ROVER, ROVER_ROLE
from explore_swarm.scenario import load_scenario
from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformListener

MIN_GOAL_DIST = 0.5  # meters; frontiers closer than this to the robot are skipped
MIN_GOAL_MOVE = 0.2  # meters; a goal this close to the robot is pointless
IDLE_ESCAPE_S = 10.0  # no valid frontier for this long -> escape nudge

STUCK_S = 20.0
STUCK_MOVE_M = 0.3
MAX_STUCK_COUNT = 3

REDIRECT_MIN_CURRENT_M = 3.0  # only redirect rovers whose goal is at least this far
REDIRECT_MAX_NEW_M = 1.5  # ...to a frontier at most this close
REDIRECT_HYSTERESIS_S = 10.0

PIN_ARRIVED_M = 0.8  # fallback: role rover this close to its pin...
PIN_CONFIRM_TIMEOUT_S = 15.0  # ...for this long without a vision confirm clears it
# (longer than rover_vision's 12 s face/spin, so the camera gets to confirm first)
COOLDOWN_S = 0.1


class GoalAssigner(Node):
    """Assign pins and frontiers to rovers and supervise their Nav2 goals."""

    def __init__(self):
        super().__init__(
            'goal_assigner',
            parameter_overrides=[
                Parameter('use_sim_time', Parameter.Type.BOOL, value=True)
            ],
        )
        self.get_logger().info('Goal assigner node initialized successfully')

        self.create_subscription(PoseArray, '/frontiers', self._on_frontier, 10)
        self.get_logger().info('goal_assigner listening on /frontiers')
        self.create_subscription(PoseArray, '/detected_pins', self._on_detected_pins, 10)
        self.get_logger().info(
            'goal_assigner listening on /detected_pins '
            f'(roles: {ROLE_ROVER}; others frontiers only)'
        )
        self.create_subscription(
            PoseStamped, '/target_confirmed', self._on_target_confirmed, 10
        )
        self.get_logger().info('goal_assigner listening on /target_confirmed (rover vision)')

        self._pins = PinBook()
        self._pin_arrival = ArrivalTimer(PIN_ARRIVED_M)
        self._pending_pin_goal = {}  # ns -> (pose_robot, goal_xy) to send after cancel

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.robot_namespaces = load_scenario().rover_names
        self._nav_clients = {}
        self._busy = {}
        self._cooldown_until = {}  # ns -> sim time

        self._grid = None  # MapGrid of the latest /shared_map
        map_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/shared_map', self._on_shared_map, map_qos)

        for robot_ns in self.robot_namespaces:
            self._nav_clients[robot_ns] = ActionClient(
                self, NavigateToPose, f'/{robot_ns}/navigate_to_pose'
            )
            self._busy[robot_ns] = False
            self._cooldown_until[robot_ns] = 0.0

        self._claims = {}  # ns -> (x, y) of its current goal, in shared_map
        self._unassigned_since = {}  # ns -> sim time it was first left without a goal
        self._blacklist = Blacklist()
        self._visits = VisitCounter()

        self._goal_handles = {}  # ns -> active goal handle
        self._last_move = {}  # ns -> (x, y, time_s) when it last made progress
        self._stuck_count = {}  # ns -> how many times it has been stuck in a row
        self.create_timer(5.0, self._watchdog)
        # Pin dispatch must not depend on non-empty /frontiers
        self.create_timer(1.0, self._dispatch_detected_pins)

        self._redirect_goal = {}  # ns -> (pose_robot, goal) to send after cancel
        self._last_redirect = {}  # ns -> sim time of last redirect (prevents thrashing)

    # ------------------------------------------------------------------
    # Map and helpers
    # ------------------------------------------------------------------

    def _on_shared_map(self, msg):
        self._grid = MapGrid.from_msg(msg)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _is_blacklisted(self, x, y):
        return self._blacklist.contains(x, y, self._now())

    def _claimed_by_other(self, fx, fy, ns):
        return claimed_by_other(self._grid, self._claims, (fx, fy), ns)

    def _log_reject(self, reason):
        self.get_logger().info(f'reject: {reason}', throttle_duration_sec=1.0)

    def _find_goal(self, frontier_xy, robot_xy):
        if self._grid is None:
            return None
        return find_goal(self._grid, frontier_xy, robot_xy, on_reject=self._log_reject)

    def _get_robot_pose(self, robot_ns):
        t = self.tf_buffer.lookup_transform('shared_map', f'{robot_ns}/base_footprint', Time())
        return t.transform.translation.x, t.transform.translation.y

    def _transform_pose_to_robot_frame(self, goal_xy, ns):
        pose_shared = PoseStamped()
        pose_shared.header.frame_id = 'shared_map'
        pose_shared.header.stamp = Time().to_msg()
        pose_shared.pose.position.x = goal_xy[0]
        pose_shared.pose.position.y = goal_xy[1]
        pose_shared.pose.orientation.w = 1.0
        tf = self.tf_buffer.lookup_transform(f'{ns}/map', 'shared_map', Time())
        return do_transform_pose(pose_shared.pose, tf)

    def _is_idle(self, ns):
        now = self._now()
        if self._stuck_count.get(ns, 0) >= MAX_STUCK_COUNT:
            if now < self._cooldown_until.get(ns, 0.0):
                return False
            self._stuck_count[ns] = 0
        return (not self._busy[ns]) and (now >= self._cooldown_until[ns])

    # ------------------------------------------------------------------
    # Detected pins (priority over frontiers)
    # ------------------------------------------------------------------

    def _on_detected_pins(self, msg: PoseArray):
        """Classed pins: z=1 enemy, z=2 medical (drone or rover discover)."""
        new_pin = False
        for pose in msg.poses:
            pin = self._pins.add(
                pose.position.x, pose.position.y, class_from_z(pose.position.z)
            )
            if pin is None:
                continue
            new_pin = True
            self.get_logger().info(
                f'🚨 [ASSIGNER] New {pin[2]} pin at {pin[:2]}! '
                f'Queue: {len(self._pins.detected)}'
            )
        if new_pin:
            self._dispatch_detected_pins()

    def _clear_pin_at(self, x: float, y: float, reason: str):
        match = self._pins.clear_near(x, y)
        self.get_logger().info(
            f'✅ [PIN CLEARED] ({match[0]:.2f}, {match[1]:.2f}) {match[2]} via {reason}'
        )
        # Immediately send the role rover to its next queued pin (if any)
        self._dispatch_detected_pins()

    def _on_target_confirmed(self, msg: PoseStamped):
        """Role rover confirmed the target near a pin."""
        self._clear_pin_at(
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            'rover vision /target_confirmed',
        )

    def _check_pin_clearance(self, ns, rx, ry):
        """
        Fallback: clear the pin if vision never confirms it.

        Only once the role rover has stayed within PIN_ARRIVED_M for
        PIN_CONFIRM_TIMEOUT_S, so rover_vision can face/spin and confirm first.
        """
        claim = self._pins.claims.get(ns)
        if claim is not None and ROVER_ROLE.get(ns) != claim[2]:
            claim = None
        dist = math.hypot(rx - claim[0], ry - claim[1]) if claim else math.inf
        waited = self._pin_arrival.waited(ns, claim, dist, self._now())
        if waited >= PIN_CONFIRM_TIMEOUT_S:
            self._clear_pin_at(
                claim[0], claim[1],
                f'{ns} distance fallback (≤{PIN_ARRIVED_M}m for {waited:.0f}s, no vision confirm)',
            )

    def _dispatch_detected_pins(self):
        """Pins preempt frontiers: cancel the current Nav2 goal and go to the role pin."""
        for ns in self.robot_namespaces:
            try:
                rx, ry = self._get_robot_pose(ns)
            except Exception:
                continue
            self._check_pin_clearance(ns, rx, ry)

        for pin in self._pins.unclaimed():
            px, py, cls = pin
            ns = ROLE_ROVER.get(cls)
            if ns is None:
                continue
            if ns in self._pins.claims or ns in self._pending_pin_goal:
                continue  # already en route / cancel in flight for a pin
            try:
                rx, ry = self._get_robot_pose(ns)
            except Exception:
                continue
            if not self._nav_clients[ns].wait_for_server(timeout_sec=0.0):
                self.get_logger().warn(
                    f'{ns}: Nav2 not ready for {cls} pin', throttle_duration_sec=2.0
                )
                continue
            goal = self._find_goal((px, py), (rx, ry)) or (px, py)
            try:
                pose_robot = self._transform_pose_to_robot_frame(goal, ns)
            except Exception as e:
                self.get_logger().warn(f'Failed to transform pin goal for {ns}: {e}')
                continue

            self._pins.claims[ns] = pin
            self._unassigned_since.pop(ns, None)
            self._redirect_goal.pop(ns, None)  # kill frontier redirect
            self.get_logger().info(
                f'🚨 [DETECTED] PRIORITY pin → {ns} ({cls}) to ({px:.2f}, {py:.2f}) '
                f'({math.hypot(px - rx, py - ry):.2f}m) — preempting frontiers'
            )

            handle = self._goal_handles.get(ns)
            if self._is_idle(ns) or handle is None:
                self._send_goal(ns, pose_robot, goal)
            else:
                # Cancel the frontier goal; _on_result sends the pin next
                self._pending_pin_goal[ns] = (pose_robot, goal)
                self.get_logger().info(f'{ns}: cancelling current goal for {cls} pin preempt')
                handle.cancel_goal_async()

    # ------------------------------------------------------------------
    # Nav2 goal lifecycle
    # ------------------------------------------------------------------

    def _send_goal(self, ns, pose_robot, claim_xy):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = f'{ns}/map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = pose_robot

        self._busy[ns] = True
        self._claims[ns] = claim_xy
        send_future = self._nav_clients[ns].send_goal_async(goal)
        send_future.add_done_callback(
            lambda future, robot=ns: self._on_goal_response(future, robot)
        )

    def _on_goal_response(self, future, ns):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f'{ns}: goal rejected')
            self._busy[ns] = False
            self._claims.pop(ns, None)
            return
        self.get_logger().info(f'{ns}: goal accepted')
        self._goal_handles[ns] = goal_handle
        try:
            rx, ry = self._get_robot_pose(ns)
            self._last_move[ns] = (rx, ry, self._now())
        except Exception:
            self._last_move[ns] = None

        goal_handle.get_result_async().add_done_callback(
            lambda future, robot=ns: self._on_result(future, robot)
        )

    def _set_idle(self, ns, now):
        self._busy[ns] = False
        self._cooldown_until[ns] = now + COOLDOWN_S

    def _on_result(self, future, ns):
        claim = self._claims.pop(ns, None)
        self._goal_handles.pop(ns, None)
        self._last_move.pop(ns, None)
        status = future.result().status
        now = self._now()

        # Highest priority: finish a pin preempt after cancelling a frontier goal
        pin_goal = self._pending_pin_goal.pop(ns, None)
        if pin_goal is not None:
            pose_robot, goal_xy = pin_goal
            self.get_logger().info(
                f'{ns}: pin preempt executing ({goal_xy[0]:.2f},{goal_xy[1]:.2f})'
            )
            self._send_goal(ns, pose_robot, goal_xy)
            return

        # Pin claim active: no frontier redirect, never blacklist the pin
        if ns in self._pins.claims:
            self._redirect_goal.pop(ns, None)
            self._set_idle(ns, now)
            if status == STATUS_SUCCEEDED:
                self.get_logger().info(
                    f'{ns}: arrived near pin — holding for vision confirm (no frontier)'
                )
                return
            # Aborted/cancelled en route: release the claim and re-dispatch
            pin = self._pins.claims.pop(ns, None)
            self.get_logger().info(f'{ns}: pin nav status={status}; re-dispatching {pin}')
            self._dispatch_detected_pins()
            return

        new_goal = self._redirect_goal.pop(ns, None)
        if new_goal is not None:
            pose_robot, goal_xy = new_goal
            self.get_logger().info(
                f'{ns}: redirect executing new goal ({goal_xy[0]:.2f},{goal_xy[1]:.2f})'
            )
            self._send_goal(ns, pose_robot, goal_xy)
            return

        if claim is not None:
            cx, cy = claim
            if status == STATUS_SUCCEEDED:
                self._stuck_count[ns] = 0
                visits = self._visits.record(cx, cy)
                hold = arrival_hold_s(visits)
                if visits >= 2:
                    self.get_logger().info(
                        f'{ns}: frontier at ({cx:.2f},{cy:.2f}) visited {visits} times '
                        f'without clearing. Blacklisting {hold:.0f}s!'
                    )
            else:
                hold = failure_hold_s(status)
                self.get_logger().info(f'{ns}: blacklist ({cx:.2f},{cy:.2f}) for {hold:.0f}s')
            self._blacklist.add(cx, cy, now + hold)
        elif status == STATUS_SUCCEEDED:
            self._stuck_count[ns] = 0

        self.get_logger().info(f'{ns}: nav finished status = {status}')
        self._set_idle(ns, now)

    # ------------------------------------------------------------------
    # Stuck watchdog and escape (pattern 4)
    # ------------------------------------------------------------------

    def _try_escape(self, ns, rx, ry):
        def is_blocked(gx, gy):
            return self._is_blacklisted(gx, gy) or any(
                math.hypot(gx - cx, gy - cy) < CLAIM_RADIUS for cx, cy in self._claims.values()
            )

        goal = escape_goal(self._grid, (rx, ry), is_blocked)
        if goal is None:
            self.get_logger().info(f'{ns}: no escape goal', throttle_duration_sec=5.0)
            return
        if not self._nav_clients[ns].wait_for_server(timeout_sec=0.0):
            return
        try:
            pose_robot = self._transform_pose_to_robot_frame(goal, ns)
        except Exception as e:
            self.get_logger().warn(f'{ns}: TF failed: {e}', throttle_duration_sec=2.0)
            return
        self.get_logger().info(f'{ns}: escape goal ({goal[0]:.2f},{goal[1]:.2f})')
        self._send_goal(ns, pose_robot, goal)

    def _watchdog(self):
        now = self._now()
        for ns in self.robot_namespaces:
            if not self._busy.get(ns, False):
                continue
            handle = self._goal_handles.get(ns)
            if handle is None:
                continue
            try:
                rx, ry = self._get_robot_pose(ns)
            except Exception:
                continue

            last = self._last_move.get(ns)
            if last is None:
                self._last_move[ns] = (rx, ry, now)
                continue
            last_x, last_y, last_time = last

            if math.hypot(rx - last_x, ry - last_y) >= STUCK_MOVE_M:
                self._last_move[ns] = (rx, ry, now)
            elif now - last_time > STUCK_S:
                count = self._stuck_count.get(ns, 0) + 1
                self._stuck_count[ns] = count
                self.get_logger().warn(
                    f'{ns}: STUCK! No progress for {STUCK_S:.0f}s (streak: {count}). '
                    'Cancelling goal...'
                )
                handle.cancel_goal_async()
                self._goal_handles.pop(ns, None)

    # ------------------------------------------------------------------
    # Frontiers: in-flight redirect (pattern 6) and assignment
    # ------------------------------------------------------------------

    def _on_frontier(self, msg: PoseArray):
        if not msg.poses:
            return
        if self._grid is None:
            self.get_logger().info('waiting for /shared_map', throttle_duration_sec=5.0)
            return

        frontiers = [(p.position.x, p.position.y) for p in msg.poses]
        self._redirect_busy_rovers(frontiers)
        self._assign_idle_rovers(frontiers)

    def _redirect_busy_rovers(self, frontiers):
        """Retarget a rover heading somewhere far if a frontier appears right next to it."""
        now = self._now()
        for ns in self.robot_namespaces:
            if not self._busy.get(ns, False):
                continue
            # Enemy/medical pins beat frontiers: never redirect away from a pin
            if ns in self._pins.claims or ns in self._pending_pin_goal:
                continue
            if ns in self._redirect_goal:
                continue
            if now - self._last_redirect.get(ns, 0.0) < REDIRECT_HYSTERESIS_S:
                continue

            current_claim = self._claims.get(ns)
            handle = self._goal_handles.get(ns)
            if handle is None or current_claim is None:
                continue
            try:
                rx, ry = self._get_robot_pose(ns)
            except Exception:
                continue

            d_current = math.hypot(current_claim[0] - rx, current_claim[1] - ry)
            if d_current < REDIRECT_MIN_CURRENT_M:
                continue

            for f_xy in frontiers:
                fx, fy = f_xy
                d_new = math.hypot(fx - rx, fy - ry)
                if d_new >= REDIRECT_MAX_NEW_M:
                    continue
                if self._grid.line_crosses_occupied(rx, ry, fx, fy):
                    continue
                if self._is_blacklisted(fx, fy) or self._claimed_by_other(fx, fy, ns):
                    continue
                goal = self._find_goal(f_xy, (rx, ry))
                if goal is None or math.hypot(goal[0] - rx, goal[1] - ry) < MIN_GOAL_MOVE:
                    continue
                try:
                    pose_robot = self._transform_pose_to_robot_frame(goal, ns)
                except Exception:
                    continue

                self.get_logger().info(
                    f'{ns}: REDIRECT! Local frontier ({fx:.2f},{fy:.2f}) is {d_new:.1f}m '
                    f'away (cancelling {d_current:.1f}m goal)'
                )
                self._last_redirect[ns] = now
                self._redirect_goal[ns] = (pose_robot, goal)
                handle.cancel_goal_async()
                frontiers.remove(f_xy)
                break

    def _assign_idle_rovers(self, frontiers):
        idle = []
        for ns in self.robot_namespaces:
            if not self._is_idle(ns):
                self._unassigned_since.pop(ns, None)
                continue
            try:
                rx, ry = self._get_robot_pose(ns)
            except Exception as e:
                self.get_logger().warn(f'{ns}: TF failed: {e}', throttle_duration_sec=2.0)
                continue
            idle.append((ns, rx, ry))
        if not idle:
            return

        all_poses = {}
        for r_name in self.robot_namespaces:
            try:
                all_poses[r_name] = self._get_robot_pose(r_name)
            except Exception:
                pass

        # Pin dispatch runs on its own 1 Hz timer (and on new pin messages).
        for ns, rx, ry in idle:
            if ns in self._pins.claims:
                continue
            if not frontiers:
                break
            if not self._assign_frontier(ns, rx, ry, frontiers, all_poses):
                now = self._now()
                t0 = self._unassigned_since.setdefault(ns, now)
                if now - t0 > IDLE_ESCAPE_S:
                    self._try_escape(ns, rx, ry)
                    self._unassigned_since[ns] = now

    def _assign_frontier(self, ns, rx, ry, frontiers, all_poses):
        """Send ns to its best valid frontier; remove it from frontiers. Return success."""
        robot_xy = (rx, ry)
        robot_labels = self._grid.labels_near_xy(rx, ry)
        teammates = [xy for o_ns, xy in all_poses.items() if o_ns != ns]
        ranked = sorted(
            frontiers,
            key=lambda f: frontier_cost(self._grid, f, robot_xy, robot_labels, teammates),
        )

        reasons = []
        for f_xy in ranked:
            fx, fy = f_xy
            where = f'({fx:.2f},{fy:.2f})'
            d_self = math.hypot(fx - rx, fy - ry)
            if d_self < MIN_GOAL_DIST:
                reasons.append(f'{where}: too close ({d_self:.2f}m < {MIN_GOAL_DIST}m)')
                continue
            if self._claimed_by_other(fx, fy, ns):
                reasons.append(f'{where}: claimed by teammate')
                continue
            if self._is_blacklisted(fx, fy):
                reasons.append(f'{where}: blacklisted')
                continue
            if in_teammate_bubble(f_xy, robot_xy, teammates):
                reasons.append(f'{where}: in teammate bubble')
                continue
            goal = self._find_goal(f_xy, robot_xy)
            if goal is None:
                reasons.append(f'{where}: _find_goal failed (no clearance/crosses wall)')
                continue
            if math.hypot(goal[0] - rx, goal[1] - ry) < MIN_GOAL_MOVE:
                reasons.append(f'{where}: backoff goal too close (<{MIN_GOAL_MOVE}m)')
                continue
            try:
                pose_robot = self._transform_pose_to_robot_frame(goal, ns)
            except Exception as e:
                self.get_logger().warn(f'{ns}: TF failed: {e}', throttle_duration_sec=2.0)
                continue
            if not self._nav_clients[ns].wait_for_server(timeout_sec=0.0):
                self.get_logger().warn(f'{ns}: Nav2 not ready', throttle_duration_sec=2.0)
                continue

            self.get_logger().info(f'assign {ns} -> frontier {where}')
            self._send_goal(ns, pose_robot, goal)
            self._unassigned_since.pop(ns, None)
            frontiers.remove(f_xy)
            return True

        sample = '; '.join(reasons[:3]) if reasons else 'no frontiers in list'
        self.get_logger().info(
            f'{ns}: no valid frontier found ({len(ranked)} evaluated): [{sample}]',
            throttle_duration_sec=2.0,
        )
        return False


def main(args=None):
    rclpy.init(args=args)
    node = GoalAssigner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
