#!/usr/bin/env python3
"""
wait_for_nav2.py - exit once every rover's Nav2 is active (used by bringup).

Polls /<rover>/bt_navigator/get_state (lifecycle GetState) for every rover in
the scenario until all report "active", or until --timeout seconds pass. It
always exits 0, so the bringup starts exploration either way; rovers whose
Nav2 never came up are skipped by goal_assigner.

One long-lived node is used instead of `ros2 lifecycle get` in a loop: with the
whole simulation running, each CLI call can take longer than its discovery
window and never sees the node.
"""

import argparse
import sys
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.node import Node

from explore_swarm.scenario import load_scenario

POLL_S = 1.0
CALL_TIMEOUT_S = 3.0


def _is_active(node, client):
    if not client.service_is_ready():
        return False
    future = client.call_async(GetState.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT_S)
    result = future.result()
    return result is not None and result.current_state.id == State.PRIMARY_STATE_ACTIVE


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=180.0)
    args, ros_args = parser.parse_known_args(argv if argv is not None else sys.argv[1:])

    rclpy.init(args=ros_args)
    node = Node("wait_for_nav2")
    log = node.get_logger()
    rovers = load_scenario().rover_names
    clients = {
        ns: node.create_client(GetState, f"/{ns}/bt_navigator/get_state") for ns in rovers
    }
    deadline = time.monotonic() + args.timeout
    waiting = list(rovers)
    log.info(f"[bringup] waiting for Nav2 to become active on {waiting}...")
    while waiting and time.monotonic() < deadline:
        waiting = [ns for ns in waiting if not _is_active(node, clients[ns])]
        if waiting:
            rclpy.spin_once(node, timeout_sec=POLL_S)
    if waiting:
        log.warn(
            f"[bringup] Nav2 not active on {waiting} after {args.timeout:.0f} s; "
            "starting exploration anyway"
        )
    else:
        log.info("[bringup] Nav2 active on all rovers, starting exploration")
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
