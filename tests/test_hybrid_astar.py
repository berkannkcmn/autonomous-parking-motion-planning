import math

import pytest
from shapely.geometry import box

from src.environment.parking_env import ParkingEnv
from src.planners.hybrid_astar import HybridAStarConfig, HybridAStarPlanner, reverse_path
from src.planners.reeds_shepp import reeds_shepp_path
from src.vehicle.params import DEFAULT_PARAMS

K = DEFAULT_PARAMS.max_curvature
SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def assert_path_consistent(path, max_step=0.1 + 1e-6):
    """Direction labels match the actual motion, steps are small, curvature is feasible."""
    for a, b in zip(path, path[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        ds = math.hypot(dx, dy)
        assert ds <= max_step
        if ds < 1e-9:
            continue
        # sign of the displacement along the heading must equal the direction label
        proj = dx * math.cos(b[2]) + dy * math.sin(b[2])
        assert (proj > 0) == (b[3] > 0), (a, b)
        assert angle_diff(a[2], b[2]) <= 2 * math.asin(min(1.0, ds * K / 2)) + 1e-6


def path_length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def gear_changes(path):
    return sum(1 for a, b in zip(path, path[1:]) if a[3] != b[3])


# ------------------------------------------------------------------ reverse_path
def test_reverse_path_flips_directions_consistently():
    p = reeds_shepp_path((0.0, 0.0, 0.0), (0.0, 1.5, 0.0), K)  # needs gear changes
    assert gear_changes(p) >= 1
    assert_path_consistent(p)
    r = reverse_path(p)
    assert_path_consistent(r)
    assert r[0][:3] == p[-1][:3] and r[-1][:3] == p[0][:3]
    assert gear_changes(r) == gear_changes(p)
    assert reverse_path(r) == p


# ------------------------------------------------------------------ planner
@pytest.mark.parametrize("name", SCENARIOS)
def test_solves_all_scenarios(name):
    env = ParkingEnv.from_scenario(name)
    planner = HybridAStarPlanner()
    path = planner.plan(env.start, env.goal, env)
    assert path is not None, planner.last_stats
    assert planner.last_stats.success
    assert path[0][:2] == pytest.approx(env.start[:2], abs=1e-9)
    assert path[-1][:2] == pytest.approx(env.goal[:2], abs=1e-6)
    assert angle_diff(path[-1][2], env.goal[2]) < 1e-6
    assert env.is_path_collision_free(path)
    assert_path_consistent(path)


@pytest.mark.parametrize("from_goal", [True, False])
def test_open_space_both_search_directions(from_goal):
    env = ParkingEnv(bounds=(0.0, 0.0, 24.0, 12.0), obstacles=[box(10.0, 0.0, 11.0, 5.0)],
                     start=(3.0, 2.5, 0.0), goal=(17.0, 2.5, 0.0))
    planner = HybridAStarPlanner(HybridAStarConfig(search_from_goal=from_goal, max_extra_expansions=1000))
    path = planner.plan(env.start, env.goal, env)
    assert path is not None
    assert env.is_path_collision_free(path)
    assert_path_consistent(path)
    assert path[-1][:2] == pytest.approx(env.goal[:2], abs=1e-6)
    # a wall is in the way: the path must be longer than the straight line
    assert path_length(path) > 14.0


def test_deterministic():
    env = ParkingEnv.from_scenario("parallel_medium")
    a = HybridAStarPlanner().plan(env.start, env.goal, env)
    b = HybridAStarPlanner().plan(env.start, env.goal, env)
    assert a == b


def test_returns_none_when_goal_unreachable():
    # goal enclosed by walls
    env = ParkingEnv(bounds=(0.0, 0.0, 30.0, 20.0),
                     obstacles=[box(18.0, 6.0, 30.0, 6.5), box(18.0, 13.5, 30.0, 14.0),
                                box(18.0, 6.0, 18.5, 14.0)],
                     start=(4.0, 10.0, 0.0), goal=(23.0, 10.0, 0.0))
    planner = HybridAStarPlanner(HybridAStarConfig(max_iterations=2000))
    assert planner.plan(env.start, env.goal, env) is None
    assert planner.last_stats.failure_reason in {"exhausted", "max_iterations"}


def test_returns_none_for_colliding_goal():
    env = ParkingEnv.from_scenario("parallel_easy")
    planner = HybridAStarPlanner()
    bad_goal = (9.75 - DEFAULT_PARAMS.center_offset, 1.25, 0.0)  # inside a parked car
    assert planner.plan(env.start, bad_goal, env) is None
    assert planner.last_stats.failure_reason == "goal_in_collision"


def test_clearance_cost_keeps_paths_away_from_obstacles():
    env = ParkingEnv.from_scenario("parallel_easy")
    env.safety_margin = 0.0  # isolate the soft cost from the hard margin
    # full-lock planning: at curvature_scale 0.95 this start's path does not hug the car anyway
    without = HybridAStarPlanner(HybridAStarConfig(clearance_cost=0.0, curvature_scale=1.0)).plan(
        env.start, env.goal, env)
    with_cost = HybridAStarPlanner(HybridAStarConfig(curvature_scale=1.0)).plan(env.start, env.goal, env)
    clr = lambda p: min(env.min_clearance(q[:3]) for q in p)  # noqa: E731
    assert clr(without) < 0.05  # hugs the parked car without the term
    assert clr(with_cost) > 0.2
    assert env.is_path_collision_free(with_cost)
    assert_path_consistent(with_cost)


def test_clearance_penalty_rate():
    planner = HybridAStarPlanner(HybridAStarConfig(clearance_cost=10.0, clearance_safe_dist=0.4))
    assert planner._clearance_penalty_rate(0.0) == pytest.approx(10.0)
    assert planner._clearance_penalty_rate(0.2) == pytest.approx(2.5)
    assert planner._clearance_penalty_rate(0.4) == 0.0
    assert planner._clearance_penalty_rate(1.0) == 0.0
    assert HybridAStarPlanner(HybridAStarConfig(clearance_cost=0.0))._clearance_penalty_rate(0.0) == 0.0


def test_curvature_scale_leaves_steering_reserve():
    """Paths are planned at curvature_scale x the vehicle limit (default 0.95), so the
    tracking controller keeps some steering authority; 1.0 restores full-lock planning."""
    env = ParkingEnv.from_scenario("parallel_easy")

    def peak(path):
        return max(angle_diff(a[2], b[2]) / math.hypot(b[0] - a[0], b[1] - a[1])
                   for a, b in zip(path, path[1:]) if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6)

    path = HybridAStarPlanner().plan(env.start, env.goal, env)
    assert path is not None
    assert HybridAStarConfig().curvature_scale == pytest.approx(0.95)
    assert peak(path) <= 0.95 * K * 1.01
    full = HybridAStarPlanner(HybridAStarConfig(curvature_scale=1.0)).plan(env.start, env.goal, env)
    assert full is not None and peak(full) > 0.97 * K
    with pytest.raises(ValueError):
        HybridAStarPlanner(HybridAStarConfig(curvature_scale=1.2))
