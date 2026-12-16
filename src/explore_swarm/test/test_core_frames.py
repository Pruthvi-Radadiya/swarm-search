"""Unit tests for explore_swarm.core.frames."""

import math

from explore_swarm.core import frames
from explore_swarm.scenario import Geofence
import pytest

FENCE = Geofence(x_min=-8.5, x_max=8.5, y_min=-6.0, y_max=6.5, max_alt_m=5.0)
SPAWN = (0.5, -3.2)


def _quat_wxyz(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def test_enu_ned_round_trip():
    # 1 m east and 2 m north of spawn = NED (north 2, east 1)
    north, east = frames.enu_to_ned(1.5, -1.2, *SPAWN)
    assert (north, east) == pytest.approx((2.0, 1.0))
    assert frames.ned_to_enu(north, east, *SPAWN) == pytest.approx((1.5, -1.2))


def test_wrap_pi():
    assert frames.wrap_pi(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert frames.wrap_pi(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
    assert frames.wrap_pi(0.5) == 0.5


def test_yaw_from_ros_quat():
    w, x, y, z = _quat_wxyz(0.0, 0.0, 1.0)
    assert frames.yaw_from_quat(x, y, z, w) == pytest.approx(1.0)


def test_roll_pitch_and_level_gate():
    q = _quat_wxyz(0.05, -0.04, 2.0)
    assert frames.roll_pitch(q) == pytest.approx((0.05, -0.04))
    assert frames.is_level(q, 0.06)
    assert not frames.is_level(_quat_wxyz(0.0, 0.07, 0.0), 0.06)


def test_rotation_matrix_yaw_90():
    # Body x (forward) points east when yawed 90 deg in NED
    r = frames.rotation_matrix(_quat_wxyz(0.0, 0.0, math.pi / 2))
    assert (r[0][0], r[1][0], r[2][0]) == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_clamp_to_geofence():
    assert frames.clamp_to_geofence(1.0, 2.0, 3.0, FENCE) == (1.0, 2.0, 3.0)
    assert frames.clamp_to_geofence(10.0, -7.0, 6.0, FENCE) == (8.5, -6.0, 5.0)


def test_outside_geofence_uses_margin():
    assert not frames.outside_geofence(8.7, 0.0, 3.0, FENCE, margin=0.3)
    assert frames.outside_geofence(8.9, 0.0, 3.0, FENCE, margin=0.3)
    assert frames.outside_geofence(0.0, 0.0, 5.4, FENCE, margin=0.3)
