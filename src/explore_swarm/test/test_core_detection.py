"""Unit tests for explore_swarm.core.detection."""

import math

from explore_swarm.core.detection import (
    DetectionConfirmer,
    DOWN_CAM,
    in_frame_interior,
    is_duplicate_pin,
    pixel_to_ground,
)
import pytest

LEVEL = (1.0, 0.0, 0.0, 0.0)  # (w, x, y, z), yaw 0 = body x points north


def _yaw(rad):
    return (math.cos(rad / 2), 0.0, 0.0, math.sin(rad / 2))


def test_image_center_projects_straight_down():
    ground = pixel_to_ground(DOWN_CAM.cx, DOWN_CAM.cy, LEVEL, 3.0, 1.0, 2.0)
    assert ground == pytest.approx((1.0, 2.0))


def test_image_up_is_forward_and_right_is_right():
    f, h = DOWN_CAM.f, 3.0
    # f px above center at height h = h metres ahead (north at yaw 0)
    assert pixel_to_ground(DOWN_CAM.cx, DOWN_CAM.cy - f, LEVEL, h, 0.0, 0.0) == (
        pytest.approx((h, 0.0))
    )
    # right of center = east at yaw 0
    assert pixel_to_ground(DOWN_CAM.cx + f, DOWN_CAM.cy, LEVEL, h, 0.0, 0.0) == (
        pytest.approx((0.0, h))
    )
    # yawed 90 deg (facing east): image up = east
    assert pixel_to_ground(DOWN_CAM.cx, DOWN_CAM.cy - f, _yaw(math.pi / 2), h, 0.0, 0.0) == (
        pytest.approx((0.0, h), abs=1e-9)
    )


def test_flat_ray_is_rejected():
    pitched_up = (math.cos(0.75), 0.0, math.sin(0.75), 0.0)  # ~86 deg pitch
    assert pixel_to_ground(DOWN_CAM.cx, DOWN_CAM.cy, pitched_up, 3.0, 0.0, 0.0) is None


def test_edge_reject():
    assert in_frame_interior(25.0, 25.0)
    assert in_frame_interior(295.0, 215.0)
    assert not in_frame_interior(24.9, 120.0)
    assert not in_frame_interior(160.0, 215.1)


def test_confirmer_needs_two_close_hits_in_window():
    c = DetectionConfirmer(window_s=2.0, match_m=1.0, hits=2)
    assert c.observe(1.0, 1.0, 'enemy', now=0.0) is None
    assert c.observe(1.4, 1.0, 'enemy', now=1.0) == pytest.approx((1.2, 1.0))
    # consumed: next hit starts over
    assert c.observe(1.0, 1.0, 'enemy', now=1.5) is None


def test_confirmer_restarts_on_far_hit_or_expired_window():
    c = DetectionConfirmer(window_s=2.0, match_m=1.0, hits=2)
    c.observe(0.0, 0.0, 'enemy', now=0.0)
    assert c.observe(5.0, 0.0, 'enemy', now=0.5) is None  # far: restart at 5,0
    assert c.observe(5.2, 0.0, 'enemy', now=0.6) == pytest.approx((5.1, 0.0))
    c.observe(0.0, 0.0, 'enemy', now=10.0)
    assert c.observe(0.1, 0.0, 'enemy', now=12.5) is None  # window expired


def test_confirmer_tracks_classes_separately():
    c = DetectionConfirmer()
    c.observe(0.0, 0.0, 'enemy', now=0.0)
    assert c.observe(0.0, 0.0, 'medical', now=0.1) is None
    assert c.observe(0.0, 0.0, 'enemy', now=0.2) is not None


def test_duplicate_pin_is_per_class():
    pins = [(1.0, 1.0, 'enemy')]
    assert is_duplicate_pin(2.0, 1.0, 'enemy', pins, 2.0)
    assert not is_duplicate_pin(2.0, 1.0, 'medical', pins, 2.0)
    assert not is_duplicate_pin(3.5, 1.0, 'enemy', pins, 2.0)
