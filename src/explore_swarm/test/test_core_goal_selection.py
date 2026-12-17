"""Unit tests for explore_swarm.core.goal_selection."""

import math

from core_maps import grid_from_art, open_room, two_rooms
from explore_swarm.core import goal_selection as gs
import pytest


def test_candidates_start_with_backoff_toward_robot():
    cands = gs.goal_candidates((2.0, 2.0), (2.0, 0.0))
    # First candidate: 0.4 m from the frontier, toward the robot (straight down)
    assert cands[0] == pytest.approx((2.0, 1.6))
    assert cands[1] == pytest.approx((2.0, 1.7))  # 0.3 m step
    # 4 backoff steps + 2 rings of 8
    assert len(cands) == 4 + 16


def test_candidates_skip_steps_past_the_robot():
    # Robot 0.5 m away: a step must stay 0.1 m short of the robot (< 0.4 m),
    # so only the 0.3 m step fits
    cands = gs.goal_candidates((2.0, 2.0), (2.0, 1.5))
    assert len(cands) == 1 + 16
    assert cands[0] == pytest.approx((2.0, 1.7))


def test_ring_is_sorted_closest_to_robot_first():
    robot = (2.0, 0.0)
    ring = gs.goal_candidates((2.0, 2.0), robot)[4:12]
    dists = [math.dist(p, robot) for p in ring]
    assert dists == sorted(dists)


def test_goal_rejection_reasons():
    g = two_rooms()
    assert gs.goal_rejection(g, (1.0, 1.0), (1.0, 0.8)) is None
    assert gs.goal_rejection(g, (1.0, 1.0), (2.05, 1.0)).startswith('goal cell value')
    assert gs.goal_rejection(g, (1.0, 1.0), (2.5, 1.0)) == 'frontier->goal crosses wall'
    assert gs.goal_rejection(g, (1.0, 1.0), (0.15, 1.0)) == 'too close to obstacle'
    assert gs.goal_rejection(g, (1.0, 1.0), (9.0, 1.0)) == 'goal off map'


def test_find_goal_backs_off_from_frontier_near_wall():
    g = open_room()
    # Frontier hugging the top wall: the plain 0.4 m backoff still has clearance
    goal = gs.find_goal(g, (2.0, 3.8), (2.0, 1.0))
    assert goal == pytest.approx((2.0, 3.4))
    assert g.has_clearance(*goal, 0.32)


def test_find_goal_reports_rejections_and_can_fail():
    g = two_rooms(width=10, height=6)  # tiny rooms, nothing has 0.22 m clearance
    reasons = []
    assert gs.find_goal(g, (0.3, 0.3), (0.2, 0.2), on_reject=reasons.append) is None
    assert reasons


def test_claimed_by_other_ignores_self_far_and_walled_claims():
    g = two_rooms()
    claims = {'A': (1.0, 1.0), 'B': (2.5, 1.0), 'C': (1.0, 1.5)}
    assert not gs.claimed_by_other(g, {'A': (1.0, 1.0)}, (1.2, 1.0), 'A')  # own claim
    assert gs.claimed_by_other(g, claims, (1.2, 1.0), 'A')  # C is 0.53 m away, same room
    assert not gs.claimed_by_other(g, {'B': (2.5, 1.0)}, (1.8, 1.0), 'A')  # wall between
    assert not gs.claimed_by_other(g, {'B': (1.0, 1.0)}, (0.5, 0.2), 'A', radius_m=0.5)


def test_teammate_bubble():
    robot = (0.0, 0.0)
    assert gs.in_teammate_bubble((3.0, 0.0), robot, [(3.5, 0.0)])
    assert not gs.in_teammate_bubble((2.0, 0.0), robot, [(2.5, 0.0)])  # near frontier
    assert not gs.in_teammate_bubble((3.0, 0.0), robot, [(5.0, 0.0)])  # teammate far
    assert gs.nearest_teammate_dist((0.0, 0.0), []) == gs.NO_TEAMMATE_DIST


def test_frontier_cost_prefers_own_room_and_spreads_out():
    g = two_rooms()
    robot = (1.0, 1.0)
    labels = g.labels_near_xy(*robot)
    same_room = gs.frontier_cost(g, (1.8, 1.0), robot, labels, [])
    other_room = gs.frontier_cost(g, (2.6, 1.0), robot, labels, [])
    # 0.8 m vs 1.6 m, plus gap + wall penalty for the other room
    assert same_room == pytest.approx(0.8)
    assert other_room == pytest.approx(1.6 + gs.GAP_PENALTY + gs.WALL_PENALTY)

    crowded = gs.frontier_cost(g, (1.8, 1.0), robot, labels, [(1.8, 1.5)])
    assert crowded == pytest.approx(0.8 + (gs.TEAMMATE_NEAR_M - 0.5) * gs.TEAMMATE_WEIGHT)


def test_escape_goal_moves_into_open_space_in_same_room():
    g = two_rooms()
    goal = gs.escape_goal(g, (0.3, 1.0), is_blocked=lambda x, y: False)
    assert goal is not None
    d = math.dist(goal, (0.3, 1.0))
    assert 0.5 <= d <= 2.0
    assert goal[0] < 2.0  # stayed in the left room
    assert g.has_clearance(*goal, 0.25)


def test_escape_goal_respects_blocked_points_and_off_map():
    g = two_rooms()
    assert gs.escape_goal(g, (0.3, 1.0), is_blocked=lambda x, y: True) is None
    assert gs.escape_goal(g, (-5.0, 1.0), is_blocked=lambda x, y: False) is None


def _corridor_with_alcove():
    # 4 m x 0.8 m corridor (y 0.1..0.9) with a 0.6 m wide alcove going up at x 1.0..1.6
    rows = ['#' * 40]
    for _ in range(9):
        rows.append('#' * 10 + '.' * 6 + '#' * 24)
    for _ in range(8):
        rows.append('#' + '.' * 38 + '#')
    rows.append('#' * 40)
    return grid_from_art('\n'.join(rows))


def test_pullover_goal_uses_the_alcove_off_the_other_rovers_path():
    g = _corridor_with_alcove()
    me, other = (2.0, 0.5), (3.0, 0.5)
    path = [(x / 10, 0.5) for x in range(30, 0, -1)]  # other drives west along the corridor
    goal = gs.pullover_goal(g, me, other, path, min_clear_m=0.2)
    assert goal is not None
    assert 1.0 <= goal[0] <= 1.6 and goal[1] >= 1.05  # inside the alcove, off the path
    assert math.dist(goal, other) > math.dist(me, other)


def test_pullover_goal_none_when_no_room_off_the_path():
    g = _corridor_with_alcove()
    path = [(x / 10, 0.5) for x in range(30, 0, -1)]
    # path passes the alcove mouth too and keep-clear covers it all
    assert gs.pullover_goal(g, (2.0, 0.5), (3.0, 0.5), path, path_clear_m=2.0) is None


def _room_corridor_room():
    # Left room x 0.1..1.9, corridor x 1.9..5.0 (y 0.1..0.9), right room x 5.0..6.9
    rows = ['#' * 70]
    for _ in range(20):
        rows.append('#' + '.' * 18 + '#' * 31 + '.' * 19 + '#')
    for _ in range(8):
        rows.append('#' + '.' * 68 + '#')
    rows.append('#' * 70)
    return grid_from_art('\n'.join(rows))


def test_pullover_goal_backs_down_the_corridor_never_past_the_other_rover():
    # Seen in a run: the other rover at the corridor mouth, open room behind it.
    # The old straight-line search sent the yielder into that room, past the
    # other rover's nose, and they blocked each other again.
    g = _room_corridor_room()
    me, other = (2.5, 0.5), (1.6, 0.5)
    path = [(x / 10, 0.5) for x in range(16, 66)]  # other drives east through it
    goal = gs.pullover_goal(g, me, other, path, max_move_m=4.0)
    assert goal is not None
    assert goal[0] >= 5.0 and goal[1] >= 1.05  # right room, beside the corridor exit
    assert math.dist(goal, other) > math.dist(me, other)


def test_pullover_goal_none_when_only_way_out_is_past_the_other_rover():
    g = _room_corridor_room()
    path = [(x / 10, 0.5) for x in range(16, 66)]
    assert gs.pullover_goal(g, (2.5, 0.5), (1.6, 0.5), path, max_move_m=1.5) is None


def test_pick_yielder_parked_then_role_priority():
    assert gs.pick_yielder(('TB3_1', 'enemy', False), ('TB3_2', 'medical', False)) == 'TB3_2'
    assert gs.pick_yielder(('TB3_3', None, False), ('TB3_2', 'medical', False)) == 'TB3_3'
    assert gs.pick_yielder(('TB3_1', 'enemy', True), ('TB3_3', None, False)) == 'TB3_1'
