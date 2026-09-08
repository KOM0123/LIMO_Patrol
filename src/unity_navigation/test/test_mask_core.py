"""Synthetic map masks, never live map data."""

import pytest

from unity_navigation.mask_core import circle_cells, costmap_covers, Grid, rasterize
from unity_navigation.keepout_core import KeepoutRegistry


def test_circle_intersection_and_union():
    grid = Grid(10, 10, 1., 0., 0.)
    registry = KeepoutRegistry(default_radius_m=.2)
    zone = registry.register(event_id='a', map_position={'x': 5., 'y': 5.})
    cells = circle_cells(grid, 5., 5., .2)
    assert cells == {44, 45, 54, 55}
    mask = rasterize(grid, [zone])
    assert costmap_covers(grid, cells, grid, mask)
    mask[44] = -1
    assert not costmap_covers(grid, cells, grid, mask)


def test_out_of_map_and_changed_geometry_rejected():
    grid = Grid(10, 10, 1., 0., 0.)
    with pytest.raises(ValueError):
        circle_cells(grid, 0., 0., 1.)
    assert not costmap_covers(grid, {1}, Grid(10, 10, 1., 1., 0.), [100] * 100)


def test_empty_ack_does_not_prove_application():
    grid = Grid(2, 2, 1., 0., 0.)
    assert not costmap_covers(grid, set(), grid, [100] * 4)
