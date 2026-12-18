"""
Where to send a rover: goal candidates, validity, ranking, claims and escape.

Implements the Phase 2 coordination patterns that need only the map:
clearance-aware goal backoff (1), spatial claims (2), escape goals (4) and
soft-cost frontier ranking with teammate dispersion (5).
"""

import heapq
import math
from typing import Callable, Iterable, Optional

import numpy as np

from explore_swarm.core.grid import MapGrid, OCCUPIED_THRESH

XY = tuple[float, float]

# Pattern 1: goal backoff from the frontier
BACKOFF_STEPS_M = (0.4, 0.3, 0.6, 0.9)  # along frontier -> robot, tried in this order
RING_RADII_M = (0.4, 0.7)  # then rings around the frontier, closest to robot first
CLEARANCE_LEVELS_M = (0.32, 0.22)  # strict first, relaxed for narrow spots

# Pattern 2: spatial claims
CLAIM_RADIUS = 1.2  # meters; a teammate's goal this close (same open space) blocks

# Pattern 5: soft-cost ranking
GAP_PENALTY = 1.0  # frontier in a different free blob than the robot
WALL_PENALTY = 2.5  # straight line to the frontier crosses a wall
TEAMMATE_NEAR_M = 2.5  # teammates closer than this to a frontier add cost...
TEAMMATE_WEIGHT = 2.0  # ...of (TEAMMATE_NEAR_M - distance) * this
NO_TEAMMATE_DIST = 10.0

# Teammate bubble: skip far frontiers a teammate is already standing at
BUBBLE_TEAMMATE_M = 1.2
BUBBLE_MIN_SELF_M = 2.5


def goal_candidates(frontier_xy: XY, robot_xy: XY) -> list[XY]:
    """Nav2 goal options for a frontier, most preferred first."""
    fx, fy = frontier_xy
    rx, ry = robot_xy
    cands = []
    vx, vy = rx - fx, ry - fy
    length = math.hypot(vx, vy)
    if length > 1e-3:
        ux, uy = vx / length, vy / length
        for step in BACKOFF_STEPS_M:
            if step < length - 0.1:
                cands.append((fx + step * ux, fy + step * uy))
    ring = []
    for radius in RING_RADII_M:
        for k in range(8):
            a = k * math.pi / 4
            ring.append((fx + radius * math.cos(a), fy + radius * math.sin(a)))
    ring.sort(key=lambda p: (p[0] - rx) ** 2 + (p[1] - ry) ** 2)
    return cands + ring


def goal_rejection(
    grid: MapGrid, frontier_xy: XY, goal_xy: XY, clearance_m: float = 0.3
) -> Optional[str]:
    """
    Check a candidate goal for a frontier.

    Return None if the goal is usable, else a short reason. A goal is usable
    when its cell is not a wall (unknown is fine), the frontier -> goal segment
    does not cross a wall, and it has ``clearance_m`` to the nearest wall.
    """
    gx, gy = goal_xy
    fx, fy = frontier_xy
    cell = grid.world_to_cell(gx, gy)
    if cell is None:
        return 'goal off map'
    value = grid.cell_value(*cell)
    if value is None or value >= OCCUPIED_THRESH:
        return f'goal cell value={value}'
    if grid.line_crosses_occupied(fx, fy, gx, gy):
        return 'frontier->goal crosses wall'
    if not grid.has_clearance(gx, gy, clearance_m):
        return 'too close to obstacle'
    # Unmapped doorways are not rejected here: ranking explores the local room
    # first, and Nav2 (allow_unknown: true) routes through doors afterwards.
    return None


def find_goal(
    grid: MapGrid,
    frontier_xy: XY,
    robot_xy: XY,
    on_reject: Optional[Callable[[str], None]] = None,
) -> Optional[XY]:
    """First valid candidate, trying strict clearance before relaxed."""
    cands = goal_candidates(frontier_xy, robot_xy)
    for clearance in CLEARANCE_LEVELS_M:
        for cand in cands:
            reason = goal_rejection(grid, frontier_xy, cand, clearance)
            if reason is None:
                return cand
            if on_reject is not None:
                on_reject(reason)
    return None


def claimed_by_other(
    grid: MapGrid,
    claims: dict[str, XY],
    frontier_xy: XY,
    robot_ns: str,
    radius_m: float = CLAIM_RADIUS,
) -> bool:
    """Check whether a teammate's goal is within radius_m with no wall in between."""
    fx, fy = frontier_xy
    for other_ns, (cx, cy) in claims.items():
        if other_ns == robot_ns:
            continue
        if math.hypot(fx - cx, fy - cy) > radius_m:
            continue
        if not grid.line_crosses_occupied(fx, fy, cx, cy):
            return True
    return False


def nearest_teammate_dist(frontier_xy: XY, teammates: Iterable[XY]) -> float:
    fx, fy = frontier_xy
    dists = [math.hypot(fx - ox, fy - oy) for ox, oy in teammates]
    return min(dists) if dists else NO_TEAMMATE_DIST


def in_teammate_bubble(frontier_xy: XY, robot_xy: XY, teammates: Iterable[XY]) -> bool:
    """Check for a far frontier that a teammate is already standing next to."""
    d_self = math.hypot(frontier_xy[0] - robot_xy[0], frontier_xy[1] - robot_xy[1])
    d_other = nearest_teammate_dist(frontier_xy, teammates)
    return d_other < BUBBLE_TEAMMATE_M and d_self > BUBBLE_MIN_SELF_M


def frontier_cost(
    grid: MapGrid,
    frontier_xy: XY,
    robot_xy: XY,
    robot_labels: set[int],
    teammates: Iterable[XY],
) -> float:
    """
    Soft cost for ranking frontiers for one robot (lower is better).

    Distance, plus penalties for a different free blob, a wall on the straight
    line (finish the current room first) and teammates working nearby.
    """
    fx, fy = frontier_xy
    rx, ry = robot_xy
    d_self = math.hypot(fx - rx, fy - ry)
    same_blob = bool(robot_labels & grid.labels_near_xy(fx, fy))
    gap_cost = 0.0 if same_blob else GAP_PENALTY
    wall_cost = WALL_PENALTY if grid.line_crosses_occupied(rx, ry, fx, fy) else 0.0
    d_other = nearest_teammate_dist(frontier_xy, teammates)
    teammate_cost = max(0.0, TEAMMATE_NEAR_M - d_other) * TEAMMATE_WEIGHT
    return d_self + gap_cost + wall_cost + teammate_cost


def escape_goal(
    grid: MapGrid,
    robot_xy: XY,
    is_blocked: Callable[[float, float], bool],
    radius_m: float = 2.0,
    min_move_m: float = 0.5,
    min_clear_m: float = 0.25,
) -> Optional[XY]:
    """
    Open spot near a stuck or idle robot, in its own free region.

    Picks the highest-clearance cell between min_move_m and radius_m away,
    skipping points where ``is_blocked(x, y)`` (blacklisted or claimed).
    """
    rc = grid.world_to_cell(*robot_xy)
    if rc is None:
        return None
    my_labels = list(grid.labels_near(rc))
    if not my_labels:
        return None

    ri, rj = rc
    res = grid.resolution
    r = int(radius_m / res)
    j0, j1 = max(0, rj - r), min(grid.height, rj + r + 1)
    i0, i1 = max(0, ri - r), min(grid.width, ri + r + 1)

    labels = grid.free_labels[j0:j1, i0:i1]
    clear = grid.clearance[j0:j1, i0:i1]
    jj, ii = np.mgrid[j0:j1, i0:i1]
    dist = np.hypot(ii - ri, jj - rj) * res

    for c_thresh in (min_clear_m, 0.18):  # strict first, then relaxed
        mask = (
            np.isin(labels, my_labels)
            & (clear >= c_thresh)
            & (dist >= min_move_m)
            & (dist <= radius_m)
        )
        if not mask.any():
            continue
        cand = sorted(np.argwhere(mask), key=lambda idx: clear[idx[0], idx[1]], reverse=True)
        for cj, ci in cand:
            gx, gy = grid.cell_to_world(i0 + ci, j0 + cj)
            if not is_blocked(gx, gy):
                return (gx, gy)
    return None


# Right of way when two rovers block each other (e.g. head-on in a corridor):
# lower rank keeps going, the other pulls over. Security before medic before mapper.
YIELD_RANK = {'enemy': 0, 'medical': 1, None: 2}


def pick_yielder(a: tuple, b: tuple) -> str:
    """
    Which of two blocking rovers gives way; each is (name, role, parked).

    A parked rover (no goal of its own) moves aside for one that is driving.
    Otherwise the lower-priority role yields (YIELD_RANK), ties by name.
    """
    if a[2] != b[2]:
        return a[0] if a[2] else b[0]
    ka = (YIELD_RANK.get(a[1], len(YIELD_RANK)), a[0])
    kb = (YIELD_RANK.get(b[1], len(YIELD_RANK)), b[0])
    return a[0] if ka > kb else b[0]


def pullover_goal(
    grid: MapGrid,
    robot_xy: XY,
    other_xy: XY,
    other_path: Iterable[XY] = (),
    min_move_m: float = 0.6,
    max_move_m: float = 3.5,
    min_clear_m: float = 0.25,
    path_clear_m: float = 0.55,
    pass_clear_m: float = 0.15,
    other_block_m: float = 0.45,
) -> Optional[XY]:
    """
    Nearest spot (by driving distance) where a rover can wait out of another's way.

    Searches outward from the robot over free cells with pass_clear_m wall
    clearance, never within other_block_m of the other rover: the way there
    never squeezes past its nose (a straight-line search did, and the two met
    again). In a corridor this backs the robot down it and into the room at its
    end. The spot is at least min_move_m and at most max_move_m of driving away,
    has min_clear_m wall clearance, is path_clear_m from the other rover and every
    point of its path, and is farther from the other rover than the robot is now.
    """
    rc = grid.world_to_cell(*robot_xy)
    if rc is None:
        return None
    res = grid.resolution
    keep = np.array([other_xy] + list(other_path), dtype=float)
    d_other_now = math.dist(robot_xy, other_xy)

    ri, rj = rc
    r = int(max_move_m / res) + 1
    j0, j1 = max(0, rj - r), min(grid.height, rj + r + 1)
    i0, i1 = max(0, ri - r), min(grid.width, ri + r + 1)
    jj, ii = np.mgrid[j0:j1, i0:i1]
    xs = grid.origin_x + (ii + 0.5) * res
    ys = grid.origin_y + (jj + 0.5) * res
    near_keep = np.full(xs.shape, np.inf)
    for kx, ky in keep:
        near_keep = np.minimum(near_keep, np.hypot(xs - kx, ys - ky))
    d_other = np.hypot(xs - other_xy[0], ys - other_xy[1])
    clear = grid.clearance[j0:j1, i0:i1]
    passable = (
        (grid.grid[j0:j1, i0:i1] == 0) & (clear >= pass_clear_m) & (d_other >= other_block_m)
    )
    target = (clear >= min_clear_m) & (near_keep >= path_clear_m) & (d_other > d_other_now)

    # Dijkstra over the window, 8-connected
    h, w = passable.shape
    start = (rj - j0, ri - i0)
    dist = {start: 0.0}
    heap = [(0.0, start)]
    steps = [(dj, di, res * math.hypot(dj, di))
             for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]
    while heap:
        d, (cj, ci) = heapq.heappop(heap)
        if d > dist.get((cj, ci), np.inf):
            continue
        if d >= min_move_m and target[cj, ci]:
            return (float(xs[cj, ci]), float(ys[cj, ci]))
        for dj, di, cost in steps:
            nj, ni = cj + dj, ci + di
            nd = d + cost
            if (0 <= nj < h and 0 <= ni < w and passable[nj, ni] and nd <= max_move_m
                    and nd < dist.get((nj, ni), np.inf)):
                dist[(nj, ni)] = nd
                heapq.heappush(heap, (nd, (nj, ni)))
    return None
    my_labels = list(grid.labels_near(rc))
    if not my_labels:
        return None
    keep = np.array([other_xy] + list(other_path), dtype=float)
    d_other_now = math.dist(robot_xy, other_xy)

    ri, rj = rc
    res = grid.resolution
    r = int(max_move_m / res)
    j0, j1 = max(0, rj - r), min(grid.height, rj + r + 1)
    i0, i1 = max(0, ri - r), min(grid.width, ri + r + 1)
    jj, ii = np.mgrid[j0:j1, i0:i1]
    xs = grid.origin_x + (ii + 0.5) * res
    ys = grid.origin_y + (jj + 0.5) * res
    dist = np.hypot(xs - robot_xy[0], ys - robot_xy[1])
    near_keep = np.full(dist.shape, np.inf)
    for kx, ky in keep:
        near_keep = np.minimum(near_keep, np.hypot(xs - kx, ys - ky))
    mask = (
        np.isin(grid.free_labels[j0:j1, i0:i1], my_labels)
        & (grid.clearance[j0:j1, i0:i1] >= min_clear_m)
        & (dist >= min_move_m)
        & (dist <= max_move_m)
        & (near_keep >= path_clear_m)
        & (np.hypot(xs - other_xy[0], ys - other_xy[1]) > d_other_now)
    )
    for cj, ci in sorted(np.argwhere(mask), key=lambda idx: dist[idx[0], idx[1]]):
        gx, gy = float(xs[cj, ci]), float(ys[cj, ci])
        if not grid.line_crosses_occupied(robot_xy[0], robot_xy[1], gx, gy):
            return (gx, gy)
    return None
