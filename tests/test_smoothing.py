import math

import pytest

from src.environment.parking_env import ParkingEnv
from src.metrics.metrics import gear_changes, path_length
from src.optimization.smoothing import (
    full_cost,
    max_path_curvature,
    path_cost,
    smooth_path,
    split_by_direction,
)
from src.planners.coarse_to_fine import CoarseToFinePlanner
from tests.test_hybrid_astar import assert_path_consistent


def line(x0, x1, y, direction):
    n = int(round(abs(x1 - x0) / 0.1))
    return [(x0 + (x1 - x0) * i / n, y, 0.0, direction) for i in range(n + 1)]


def detour_path():
    """Forward 5 m, back 1 m, forward 4 m along a straight line: two needless cusps."""
    a = line(3.0, 8.0, 6.0, 1)
    b = line(8.0, 7.0, 6.0, -1)
    c = line(7.0, 11.0, 6.0, 1)
    return a + b + c  # cusp poses appear twice (old / new direction)


def test_split_by_direction():
    segs = split_by_direction(detour_path())
    assert [s[0][3] for s in segs] == [1, -1, 1]
    assert segs[0][-1][:3] == segs[1][0][:3]
    assert split_by_direction([]) == []


def test_path_cost():
    p = line(0.0, 1.0, 0.0, 1) + line(1.0, 0.0, 0.0, -1)
    assert path_cost(p) == pytest.approx(1.0 + 2.0 * 1.0 + 10.0)


def test_removes_needless_gear_changes():
    env = ParkingEnv.from_scenario("parallel_easy")
    path = detour_path()
    assert env.is_path_collision_free(path) and gear_changes(path) == 2
    out = smooth_path(path, env)
    assert gear_changes(out) == 0
    assert path_length(out) == pytest.approx(8.0, abs=0.05)
    assert out[0][:3] == path[0][:3] and out[-1][:3] == pytest.approx(path[-1][:3])
    assert env.is_path_collision_free(out)
    assert_path_consistent(out)
    assert full_cost(out, env) < full_cost(path, env)


def test_keeps_good_paths_unchanged():
    # Hybrid A* paths are near-optimal: small gains are rejected (min_total_gain)
    env = ParkingEnv.from_scenario("perpendicular_easy")
    path = CoarseToFinePlanner().plan(env.start, env.goal, env)
    assert smooth_path(path, env) is path


def test_never_exceeds_input_curvature_and_keeps_endpoints():
    from src.planners.rrt_star import RRTStarPlanner

    env = ParkingEnv.from_scenario("perpendicular_hard")
    changed = 0
    for seed in range(3):
        path = RRTStarPlanner(seed=seed).plan(env.start, env.goal, env)
        out = smooth_path(path, env)
        changed += out is not path
        assert max_path_curvature(out) <= max_path_curvature(path) * (1 + 2e-3)
        assert out[0][:3] == pytest.approx(path[0][:3]) and out[-1][:3] == pytest.approx(path[-1][:3])
        assert env.is_path_collision_free(out)
        assert gear_changes(out) <= gear_changes(path)
        assert full_cost(out, env) <= full_cost(path, env)
    assert changed >= 1


def test_short_or_missing_path():
    env = ParkingEnv.from_scenario("parallel_easy")
    assert smooth_path(None, env) is None
    p = line(3.0, 3.1, 6.0, 1)
    assert smooth_path(p, env) == p
