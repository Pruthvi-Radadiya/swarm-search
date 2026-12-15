"""Unit tests for explore_swarm.core.grid."""

from core_maps import grid_from_art, open_room, two_rooms
import pytest


def test_world_to_cell_and_back():
    g = open_room(10, 10)
    assert g.world_to_cell(0.05, 0.05) == (0, 0)
    assert g.world_to_cell(0.95, 0.35) == (9, 3)
    x, y = g.cell_to_world(9, 3)
    assert x == pytest.approx(0.95) and y == pytest.approx(0.35)


@pytest.mark.parametrize('xy', [(-0.2, 0.5), (0.5, -0.2), (1.05, 0.5), (0.5, 1.05)])
def test_world_to_cell_off_map(xy):
    assert open_room(10, 10).world_to_cell(*xy) is None


def test_cell_values_follow_art():
    g = grid_from_art(
        """
        #?.
        ...
        """
    )
    # bottom row is the second text line
    assert [g.cell_value(i, 0) for i in range(3)] == [0, 0, 0]
    assert [g.cell_value(i, 1) for i in range(3)] == [100, -1, 0]
    assert g.cell_value(3, 0) is None


def test_line_crosses_wall_between_rooms():
    g = two_rooms()  # wall at column 20 -> x in [2.0, 2.1)
    assert not g.line_crosses_occupied(0.5, 1.0, 1.5, 1.0)  # inside left room
    assert g.line_crosses_occupied(0.5, 1.0, 3.5, 1.0)  # through the wall
    assert not g.line_crosses_occupied(0.5, 1.0, 0.5, 1.0)  # zero length


def test_line_off_map_counts_as_blocked():
    assert open_room().line_crosses_occupied(1.0, 1.0, 9.0, 1.0)


def test_clearance_grows_away_from_walls():
    g = open_room()  # 4 m square, walls at the border
    assert g.has_clearance(2.0, 2.0, 1.5)
    assert not g.has_clearance(0.15, 2.0, 0.3)
    assert not g.has_clearance(-1.0, 2.0, 0.0)  # off map


def test_free_regions_are_separated_by_walls():
    g = two_rooms()
    left = g.labels_near_xy(0.5, 1.0)
    right = g.labels_near_xy(3.5, 1.0)
    assert left and right
    assert not (left & right)
    assert g.labels_near_xy(0.5, 1.0) == g.labels_near_xy(1.5, 1.5)
