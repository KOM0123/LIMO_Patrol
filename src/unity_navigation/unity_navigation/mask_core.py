"""Conservative circular keepout rasterization and costmap verification."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    x: float
    y: float

    def validate(self):
        if (type(self.width) is not int or type(self.height) is not int
                or self.width <= 0 or self.height <= 0
                or self.width * self.height > 4000000
                or not all(math.isfinite(v) for v in
                           (self.resolution, self.x, self.y))
                or self.resolution <= 0):
            raise ValueError('invalid or oversized grid')


def circle_cells(grid, x, y, radius):
    """Mark any cell intersecting the circle, not just cells with centers inside."""
    grid.validate()
    if not all(math.isfinite(v) for v in (x, y, radius)) or radius <= 0:
        raise ValueError('finite center and positive radius required')
    r = grid.resolution
    if (x - radius < grid.x or y - radius < grid.y
            or x + radius > grid.x + grid.width * r
            or y + radius > grid.y + grid.height * r):
        raise ValueError('keepout crosses map boundary')
    cells = set()
    for row in range(max(0, math.floor((y - radius - grid.y) / r)),
                     min(grid.height, math.floor((y + radius - grid.y) / r) + 1)):
        for col in range(max(0, math.floor((x - radius - grid.x) / r)),
                         min(grid.width, math.floor((x + radius - grid.x) / r) + 1)):
            px = min(max(x, grid.x + col * r), grid.x + (col + 1) * r)
            py = min(max(y, grid.y + row * r), grid.y + (row + 1) * r)
            if (px - x) ** 2 + (py - y) ** 2 <= radius ** 2:
                cells.add(row * grid.width + col)
    return cells


def rasterize(grid, zones):
    grid.validate()
    data = [0] * (grid.width * grid.height)
    for zone in zones:
        for cell in circle_cells(grid, zone.map_position['x'],
                                 zone.map_position['y'], zone.radius_m):
            data[cell] = 100
    return data


def costmap_covers(grid, expected_cells, costmap_grid, data):
    """Require all corresponding global cells lethal in an identical grid.

Deliberately rejects resolution/origin changes rather than rounding an ack.
"""
    return (grid == costmap_grid and len(data) == grid.width * grid.height
            and bool(expected_cells)
            and all(data[index] == 100 for index in expected_cells))
