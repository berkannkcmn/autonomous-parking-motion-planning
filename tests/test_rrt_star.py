import math

import pytest
from shapely.geometry import box

from src.environment.parking_env import ParkingEnv
from src.planners import PLANNERS
from src.planners.rrt_star import RRTStarConfig, RRTStarPlanner
from tests.test_hybrid_astar import angle_diff, assert_path_consistent


def plan(name, seed=0, **cfg):
    env = ParkingEnv.from_scenario(name)
    planner = RRTStarPlanner(RRTStarConfig(**cfg), seed=seed)
    return env, planner, planner.plan(env.start, env.goal, env)


def check_path(env, path):
    assert path[0][:2] == pytest.approx(env.start[:2], abs=1e-6)
    assert path[-1][:2] == pytest.approx(env.goal[:2], abs=1e-6)
    assert angle_diff(path[-1][2], env.goal[2]) < 1e-6
    assert env.is_path_collision_free(path)
    assert_path_consistent(path)


def test_registered():
    assert PLANNERS["rrt_star"] is RRTStarPlanner


@pytest.mark.parametrize("name", ["parallel_easy", "perpendicular_easy"])
def test_solves_easy_scenarios(name):
    env, planner, path = plan(name, seed=0)
    assert path is not None, planner.last_stats
    s = planner.last_stats
    assert s.success and s.failure_reason == "" and math.isfinite(s.cost) and s.time_ms > 0
    check_path(env, path)


def test_same_seed_same_path_different_seed_differs():
    _, _, a = plan("parallel_medium", seed=3, max_iterations=600)
    _, _, b = plan("parallel_medium", seed=3, max_iterations=600)
    _, _, c = plan("parallel_medium", seed=4, max_iterations=600)
    assert a == b
    assert a != c


def test_search_from_start_in_open_space():
    env = ParkingEnv.from_scenario("parallel_easy")
    start, goal = (5.0, 6.0, 0.0), (15.0, 6.5, math.pi)  # U-turn on the road
    planner = RRTStarPlanner(RRTStarConfig(search_from_goal=False, max_iterations=300), seed=0)
    path = planner.plan(start, goal, env)
    assert path is not None
    assert path[0][:2] == pytest.approx(start[:2], abs=1e-6)
    assert path[-1][:2] == pytest.approx(goal[:2], abs=1e-6)
    assert env.is_path_collision_free(path)
    assert_path_consistent(path)


def test_colliding_goal_and_unreachable():
    env = ParkingEnv.from_scenario("parallel_easy")
    gx, gy, _ = env.goal
    env.add_obstacle(box(gx - 0.5, gy - 0.5, gx + 0.5, gy + 0.5))
    planner = RRTStarPlanner(seed=0)
    assert planner.plan(env.start, env.goal, env) is None
    assert planner.last_stats.failure_reason == "goal_in_collision"

    env = ParkingEnv.from_scenario("parallel_easy")
    env.add_obstacle(box(env.start[0] - 6.0, 2.9, env.start[0] + 6.0, 3.0))  # wall between lane and slot
    planner = RRTStarPlanner(RRTStarConfig(max_iterations=300), seed=0)
    assert planner.plan(env.start, env.goal, env) is None
    assert planner.last_stats.failure_reason in {"max_iterations", "timeout"}


def test_time_limit():
    _, planner, _ = plan("perpendicular_hard", seed=0, time_limit_s=0.3, max_iterations=100_000)
    assert planner.last_stats.time_ms < 1500.0


def test_curvature_scale_limits_path_curvature():
    from src.vehicle.params import DEFAULT_PARAMS

    env, planner, path = plan("parallel_medium", seed=1, max_iterations=800)
    assert path is not None
    k_max = planner.config.curvature_scale * DEFAULT_PARAMS.max_curvature
    for a, b in zip(path, path[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if ds > 1e-6:
            assert angle_diff(a[2], b[2]) <= 2 * math.asin(min(1.0, ds * k_max / 2)) + 1e-6
    with pytest.raises(ValueError):
        RRTStarPlanner(RRTStarConfig(curvature_scale=1.5))
