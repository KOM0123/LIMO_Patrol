"""Synthetic paths and costmaps; no Nav2 action or motion publication."""

import pytest

from unity_mission.detour_core import validate_path


def check(points, **changes):
    args = dict(goal=(7., 5.), resolution=.5, width=20, height=20,
                origin=(0., 0.), costs=[0] * 400,
                clearance_m=.1, goal_tolerance_m=.1)
    args.update(changes)
    return validate_path(points, **args)


def test_clear_polyline_passes():
    assert check([(3., 5.), (7., 5.)]) > 0


@pytest.mark.parametrize('cost', [100, -1, 1])
def test_blocked_cells_between_sparse_endpoints_rejected(cost):
    costs = [0] * 400
    costs[10 * 20 + 10] = cost
    with pytest.raises(ValueError, match='PATH_NOT_CLEAR'):
        check([(3., 5.), (7., 5.)], costs=costs)


@pytest.mark.parametrize('points,reason', [
    ([], 'INVALID_PATH'),
    ([(3., 5.), (float('nan'), 5.)], 'INVALID_PATH'),
    ([(3., 5.), (5., 5.)], 'PATH_DOES_NOT_REACH_GOAL'),
    ([(0., 5.), (7., 5.)], 'PATH_CLEARANCE_OUTSIDE_MAP'),
])
def test_invalid_paths_rejected(points, reason):
    with pytest.raises(ValueError, match=reason):
        check(points)


def test_work_is_bounded():
    with pytest.raises(ValueError, match='PATH_COMPLEXITY_LIMIT'):
        check([(3., 5.), (7., 5.)], work_limit=10)
