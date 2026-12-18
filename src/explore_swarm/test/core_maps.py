"""Tiny hand-drawn occupancy grids for the core/ unit tests."""

from explore_swarm.core.grid import MapGrid

RES = 0.1  # meters per cell, so cell i spans [i*0.1, (i+1)*0.1)

CHARS = {'.': 0, '#': 100, '?': -1}


def grid_from_art(art: str, res: float = RES) -> MapGrid:
    """
    Build a MapGrid from ASCII art: '.' free, '#' wall, '?' unknown.

    The first text line is the top row (largest y), like a plot of the map.
    Origin is (0, 0) at the bottom-left corner.
    """
    rows = [line.strip() for line in art.strip().splitlines()]
    height, width = len(rows), len(rows[0])
    data = []
    for row in reversed(rows):  # OccupancyGrid row 0 is the bottom
        assert len(row) == width
        data.extend(CHARS[c] for c in row)
    return MapGrid(data, width, height, res, 0.0, 0.0)


def open_room(width: int = 40, height: int = 40) -> MapGrid:
    """Free room with a one-cell wall all around."""
    rows = ['#' * width]
    rows += ['#' + '.' * (width - 2) + '#' for _ in range(height - 2)]
    rows += ['#' * width]
    return grid_from_art('\n'.join(rows))


def two_rooms(width: int = 40, height: int = 20) -> MapGrid:
    """Two free rooms split by a full-height wall at column width // 2."""
    mid = width // 2
    rows = ['#' * width]
    for _ in range(height - 2):
        rows.append('#' + '.' * (mid - 1) + '#' + '.' * (width - mid - 2) + '#')
    rows.append('#' * width)
    return grid_from_art('\n'.join(rows))
