"""Occupancy-grid geometry: world <-> cell, wall crossing, clearance, free regions."""

import math
from typing import Optional

import numpy as np
from scipy import ndimage

OCCUPIED_THRESH = 50  # cell value >= this is a wall

Cell = tuple[int, int]  # (i = column, j = row)


class MapGrid:
    """
    A snapshot of an occupancy grid plus derived layers.

    Values follow nav_msgs/OccupancyGrid: -1 unknown, 0 free, 100 occupied.
    ``free_labels`` numbers each connected blob of free cells; ``clearance``
    is the distance in meters from each cell to the nearest wall.
    """

    def __init__(self, data, width, height, resolution, origin_x, origin_y):
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.grid = np.array(data, dtype=np.int8).reshape(self.height, self.width)
        self.free_labels, _ = ndimage.label(self.grid == 0)
        occupied = self.grid >= OCCUPIED_THRESH
        self.clearance = ndimage.distance_transform_edt(~occupied) * self.resolution

    @classmethod
    def from_msg(cls, msg):
        """Build from a nav_msgs/OccupancyGrid message."""
        info = msg.info
        return cls(
            msg.data,
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
        )

    def world_to_cell(self, x: float, y: float) -> Optional[Cell]:
        i = int((x - self.origin_x) / self.resolution)
        j = int((y - self.origin_y) / self.resolution)
        if i < 0 or i >= self.width or j < 0 or j >= self.height:
            return None
        return (i, j)

    def cell_to_world(self, i: int, j: int) -> tuple[float, float]:
        """Center of cell (i, j) in world meters."""
        return (
            self.origin_x + (i + 0.5) * self.resolution,
            self.origin_y + (j + 0.5) * self.resolution,
        )

    def cell_value(self, i: int, j: int) -> Optional[int]:
        if i < 0 or i >= self.width or j < 0 or j >= self.height:
            return None
        return int(self.grid[j, i])

    def line_crosses_occupied(self, x0, y0, x1, y1) -> bool:
        """
        Sample the segment every half cell.

        Return True if any sample is a wall or off the map.
        """
        dx = x1 - x0
        dy = y1 - y0
        # Keep sqrt (not hypot): it sets the sample count, and changing it moves
        # samples by up to half a cell versus the tuned behavior.
        dist = math.sqrt(dx**2 + dy**2)
        if dist < 1e-3:
            return False

        step = self.resolution / 2.0
        n_steps = max(1, int(dist / step))
        for k in range(n_steps + 1):
            f = k / n_steps
            cell = self.world_to_cell(x0 + f * dx, y0 + f * dy)
            if cell is None:
                return True
            value = self.cell_value(*cell)
            if value is None or value >= OCCUPIED_THRESH:
                return True
        return False

    def has_clearance(self, x: float, y: float, radius_m: float) -> bool:
        cell = self.world_to_cell(x, y)
        if cell is None:
            return False
        return bool(self.clearance[cell[1], cell[0]] >= radius_m)

    def labels_near(self, cell: Cell, r: int = 3) -> set[int]:
        """Free-region labels within r cells of ``cell`` (0 = not free is dropped)."""
        i, j = cell
        patch = self.free_labels[max(0, j - r):j + r + 1, max(0, i - r):i + r + 1]
        return {int(v) for v in np.unique(patch)} - {0}

    def labels_near_xy(self, x: float, y: float) -> set[int]:
        cell = self.world_to_cell(x, y)
        return self.labels_near(cell) if cell else set()
