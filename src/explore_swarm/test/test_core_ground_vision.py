"""Unit tests for explore_swarm.core.ground_vision."""

import math

from explore_swarm.core import ground_vision as gv
import pytest

MARKERS = [
    ('m1', -3.2, 1.2, 'enemy'),
    ('m2', 4.88, 2.93, 'enemy'),
    ('m3', -6.0, 3.0, 'medical'),
]


def test_new_pins_skips_confirmed_known_and_repeats():
    incoming = [
        (0.0, 0.0, 'enemy'),   # confirmed
        (5.0, 0.0, 'enemy'),   # already known
        (9.0, 0.0, 'medical'),  # new
        (9.5, 0.0, 'medical'),  # same target as the previous one
    ]
    out = gv.new_pins(incoming, known=[(5.5, 0.0, 'enemy')], confirmed=[(0.5, 0.0)])
    assert out == [(9.0, 0.0, 'medical')]


def test_unconfirmed():
    pins = [(0.0, 0.0, 'enemy'), (3.0, 0.0, 'medical')]
    assert gv.unconfirmed(pins, [(0.5, 0.0)]) == [(3.0, 0.0, 'medical')]


def test_nearest_pin_filters_class_confirmed_and_range():
    pins = [(1.0, 0.0, 'medical'), (2.0, 0.0, 'enemy'), (0.5, 0.0, 'enemy')]
    pin, d = gv.nearest_pin(0.0, 0.0, pins, confirmed=[(0.4, 0.0)], prefer_cls='enemy')
    assert pin == (2.0, 0.0, 'enemy') and d == pytest.approx(2.0)
    pin, d = gv.nearest_pin(0.0, 0.0, [(3.0, 0.0, 'enemy')], [])
    assert pin is None and d == gv.DISCOVER_RANGE_M


def test_nearest_new_marker():
    seen = {'enemy'}
    marker, d = gv.nearest_new_marker(-3.0, 1.0, MARKERS, seen, pins=[], confirmed=[])
    assert marker[0] == 'm1' and d == pytest.approx(math.hypot(0.2, 0.2))
    # already pinned -> nothing new nearby
    marker, _ = gv.nearest_new_marker(-3.0, 1.0, MARKERS, seen, [(-3.0, 1.5, 'enemy')], [])
    assert marker is None
    # color not seen
    marker, _ = gv.nearest_new_marker(-6.0, 2.5, MARKERS, seen, [], [])
    assert marker is None


@pytest.mark.parametrize('pin, dist, seen, expected', [
    ((0, 0, 'enemy'), 0.8, {'enemy'}, gv.CONFIRM),
    ((0, 0, 'enemy'), 0.8, {'medical'}, gv.SCAN),
    ((0, 0, 'enemy'), 1.2, set(), None),  # between action and spin range
    ((0, 0, 'enemy'), 1.5, {'enemy'}, gv.STOP_SCAN),
    (None, gv.DISCOVER_RANGE_M, {'enemy'}, gv.STOP_SCAN),
])
def test_role_action(pin, dist, seen, expected):
    assert gv.role_action(pin, dist, seen) == expected


def test_scan_turn_rate():
    # pin straight ahead: sweep slowly
    assert gv.scan_turn_rate(0.0, 0.0, 0.0, 1.0, 0.1) == gv.SWEEP_TURN_RATE
    # pin to the left / right: turn toward it
    assert gv.scan_turn_rate(0.0, 0.0, 0.0, 0.0, 1.0) == gv.FACE_TURN_RATE
    assert gv.scan_turn_rate(0.0, 0.0, 0.0, 0.0, -1.0) == -gv.FACE_TURN_RATE
    # wrap: yaw just under +pi, pin just past -pi -> small left turn = sweep
    assert gv.scan_turn_rate(0.0, 0.0, math.pi - 0.05, -1.0, -0.05) == gv.SWEEP_TURN_RATE


def test_nearest_marker_for_recolor():
    assert gv.nearest_marker(-3.0, 1.0, MARKERS)[0] == 'm1'
    assert gv.nearest_marker(0.0, -5.0, MARKERS) is None
