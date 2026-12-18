"""Unit tests for explore_swarm.core.scan_mask."""

import math

from explore_swarm.core.scan_mask import draw_rovers, mask_rover_hits, rear_clearance

N = 360
INC = 2 * math.pi / N  # 1 degree, starting at angle 0


def _scan(default=4.0, hits=None):
    r = [default] * N
    for i, d in (hits or {}).items():
        r[i] = d
    return r


def test_hit_on_rover_is_masked_and_walls_are_kept():
    # Rover 1 m straight ahead (angle 0): beams -2..2 deg hit it at ~0.9 m
    ranges = _scan(hits={0: 0.9, 1: 0.9, 359: 0.9})
    out, n = mask_rover_hits(ranges, 0.0, INC, (0.0, 0.0, 0.0), [(1.0, 0.0)])
    assert n == 3
    assert all(math.isinf(out[i]) for i in (0, 1, 359))
    assert out[90] == 4.0 and out[180] == 4.0  # walls elsewhere untouched


def test_beam_passing_the_rover_to_a_wall_is_kept():
    # Beam 0 ends at a wall 4 m away, beyond the rover at 1 m: not a rover hit
    out, n = mask_rover_hits(_scan(), 0.0, INC, (0.0, 0.0, 0.0), [(1.0, 0.0)])
    assert n == 0 and out[0] == 4.0


def test_sensor_pose_is_applied():
    # Sensor at (2, 1) facing +y (yaw 90 deg); beam 0 points along +y.
    # A rover at (2, 2) is 1 m ahead of it.
    ranges = _scan(hits={0: 0.9})
    out, n = mask_rover_hits(ranges, 0.0, INC, (2.0, 1.0, math.pi / 2), [(2.0, 2.0)])
    assert n == 1 and math.isinf(out[0])


def test_invalid_readings_and_no_rovers():
    ranges = _scan(hits={0: math.inf, 1: math.nan})
    out, n = mask_rover_hits(ranges, 0.0, INC, (0.0, 0.0, 0.0), [(0.0, 0.0)])
    assert n == 0 and math.isinf(out[0]) and math.isnan(out[1])
    out, n = mask_rover_hits(ranges, 0.0, INC, (0.0, 0.0, 0.0), [])
    assert n == 0 and len(out) == N


def test_draw_rovers_shortens_beams_to_the_footprint():
    # Rover 1 m ahead; the lidar only saw its puck at 0.97 m on beam 0
    ranges = _scan(hits={0: 0.97})
    out, n = draw_rovers(ranges, 0.0, INC, (0.0, 0.0, 0.0), [(1.0, 0.0)], radius_m=0.12)
    assert abs(out[0] - 0.88) < 1e-9  # front edge of the 0.12 m circle
    # beam 5 deg: perpendicular miss 0.087 m < 0.12, so it also hits the circle
    assert out[5] < 1.0
    # beam 10 deg passes 0.17 m from the centre: misses, wall kept
    assert out[10] == 4.0
    assert out[180] == 4.0  # behind: untouched
    assert n == sum(1 for i in range(N) if out[i] != ranges[i])


def test_draw_rovers_fills_empty_beams_and_keeps_closer_walls():
    ranges = _scan(default=math.inf, hits={0: 0.5})  # wall at 0.5 m, in front of the rover
    out, n = draw_rovers(ranges, 0.0, INC, (0.0, 0.0, 0.0), [(1.0, 0.0)], radius_m=0.12)
    assert out[0] == 0.5  # closer wall wins
    assert abs(out[1] - 0.88) < 0.01  # empty beam now ends at the rover
    assert math.isinf(out[90])


def test_rear_clearance_sees_only_the_arc_behind():
    # Wall 0.2 m ahead (the stuck case) and 1.5 m behind: only the rear counts
    ranges = _scan(default=math.inf, hits={0: 0.2, 10: 0.2, 180: 1.5, 200: 0.9})
    assert rear_clearance(ranges, 0.0, INC) == 0.9  # 200 deg is 20 deg off straight back
    assert math.isinf(rear_clearance(_scan(default=math.inf, hits={0: 0.2}), 0.0, INC))
    # Same scan expressed from -pi (Gazebo lidars start at -180 deg)
    shifted = ranges[180:] + ranges[:180]
    assert rear_clearance(shifted, -math.pi, INC) == 0.9
