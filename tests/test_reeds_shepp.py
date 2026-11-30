import math
import random

import pytest

from src.planners.reeds_shepp import (
    all_reeds_shepp_paths,
    reeds_shepp_length,
    reeds_shepp_path,
    shortest_reeds_shepp,
)
from src.vehicle.params import DEFAULT_PARAMS

K = DEFAULT_PARAMS.max_curvature
R = DEFAULT_PARAMS.min_turn_radius


def random_pose(rng: random.Random, span: float = 15.0):
    return (rng.uniform(-span, span), rng.uniform(-span, span), rng.uniform(-math.pi, math.pi))


def angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def test_straight_forward():
    path = reeds_shepp_path((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), K, step_size=0.1)
    assert reeds_shepp_length((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), K) == pytest.approx(5.0)
    assert all(p[3] == 1 for p in path)
    assert all(abs(p[1]) < 1e-9 for p in path)


def test_straight_reverse():
    path = reeds_shepp_path((0.0, 0.0, 0.0), (-4.0, 0.0, 0.0), K)
    assert reeds_shepp_length((0.0, 0.0, 0.0), (-4.0, 0.0, 0.0), K) == pytest.approx(4.0)
    assert all(p[3] == -1 for p in path)


def test_same_pose_has_zero_length():
    assert reeds_shepp_length((1.0, 2.0, 0.3), (1.0, 2.0, 0.3), K) == pytest.approx(0.0, abs=1e-9)
    path = reeds_shepp_path((1.0, 2.0, 0.3), (1.0, 2.0, 0.3), K)
    assert len(path) == 1


def test_quarter_turn_left_is_single_arc():
    # goal reached by a forward left arc of radius R and angle 90 deg
    best = shortest_reeds_shepp((0.0, 0.0, 0.0), (R, R, math.pi / 2), K)
    assert best.types == ("L",)
    assert best.length(K) == pytest.approx(R * math.pi / 2)


def test_lateral_shift_needs_gear_change():
    # pure sideways shift (parallel-parking like) cannot be done without reversing
    best = shortest_reeds_shepp((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), K)
    assert best.gear_changes >= 1


@pytest.mark.parametrize("seed", range(5))
def test_sampled_path_ends_at_goal_and_respects_curvature(seed):
    rng = random.Random(seed)
    for _ in range(40):
        start, goal = random_pose(rng), random_pose(rng)
        path = reeds_shepp_path(start, goal, K, step_size=0.1)
        assert path is not None
        assert path[0][:2] == pytest.approx(start[:2], abs=1e-9)
        assert angle_diff(path[0][2], start[2]) < 1e-9
        assert path[-1][:2] == pytest.approx(goal[:2], abs=1e-6)
        assert angle_diff(path[-1][2], goal[2]) < 1e-6
        # consecutive samples: chord <= step_size, and the heading change is no larger
        # than that of a min-radius arc with the same chord: 2 * asin(chord * kappa / 2)
        for a, b in zip(path, path[1:]):
            ds = math.hypot(b[0] - a[0], b[1] - a[1])
            assert ds <= 0.1 + 1e-9
            assert angle_diff(a[2], b[2]) <= 2 * math.asin(min(1.0, ds * K / 2)) + 1e-9
            # nonholonomic: motion is along the heading (forward or backward)
            if ds > 1e-9:
                heading = math.atan2(b[1] - a[1], b[0] - a[0])
                expected = b[2] if b[3] > 0 else b[2] + math.pi
                # chord direction lies between start/end heading of the sample
                assert angle_diff(heading, expected) <= ds * K + 1e-6


def test_sampled_length_matches_analytic_length():
    rng = random.Random(42)
    for _ in range(30):
        start, goal = random_pose(rng), random_pose(rng)
        path = reeds_shepp_path(start, goal, K, step_size=0.01)
        sampled = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
        assert sampled == pytest.approx(reeds_shepp_length(start, goal, K), rel=1e-3)


def test_length_at_least_euclidean():
    rng = random.Random(1)
    for _ in range(200):
        start, goal = random_pose(rng), random_pose(rng)
        d = math.hypot(goal[0] - start[0], goal[1] - start[1])
        assert reeds_shepp_length(start, goal, K) >= d - 1e-9


def test_metric_symmetry():
    """RS distance is symmetric; a missing path family would typically break this."""
    rng = random.Random(2)
    for _ in range(300):
        a, b = random_pose(rng, 10.0), random_pose(rng, 10.0)
        assert reeds_shepp_length(a, b, K) == pytest.approx(reeds_shepp_length(b, a, K), abs=1e-6)


def test_triangle_inequality():
    rng = random.Random(3)
    for _ in range(300):
        a, b, c = (random_pose(rng, 8.0) for _ in range(3))
        assert reeds_shepp_length(a, c, K) <= (
            reeds_shepp_length(a, b, K) + reeds_shepp_length(b, c, K) + 1e-6
        )


def test_candidates_sorted_and_shortest_first():
    cands = all_reeds_shepp_paths((0.0, 0.0, 0.0), (3.0, 4.0, 1.0), K)
    lengths = [c.normalized_length for c in cands]
    assert len(cands) > 1
    assert lengths == sorted(lengths)


def test_invalid_arguments():
    with pytest.raises(ValueError):
        all_reeds_shepp_paths((0, 0, 0), (1, 1, 0), 0.0)
    with pytest.raises(ValueError):
        reeds_shepp_path((0, 0, 0), (1, 1, 0), K, step_size=0.0)


# ------------------------------------------------------------ baseline planner
from shapely.geometry import box  # noqa: E402

from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.planners.reeds_shepp import (  # noqa: E402
    ReedsSheppPlanner,
    first_collision_free_path,
    sample_rs_path,
)


def _open_env(obstacles=()):
    return ParkingEnv(bounds=(-30.0, -30.0, 30.0, 30.0), obstacles=list(obstacles),
                      start=(0.0, 0.0, 0.0), goal=(6.0, 3.0, 1.0))


def test_planner_returns_shortest_path_in_free_space():
    env = _open_env()
    path = ReedsSheppPlanner().plan(env.start, env.goal, env)
    assert path == reeds_shepp_path(env.start, env.goal, K, step_size=0.1)


def test_planner_skips_colliding_candidates():
    env = _open_env()
    env.set_goal((15.0, 8.0, 0.5))
    cands = all_reeds_shepp_paths(env.start, env.goal, K)
    shortest = sample_rs_path(cands[0], env.start, K)
    others = [[env.footprint(p[:3]) for p in sample_rs_path(c, env.start, K, 0.2)] for c in cands[1:]]
    # small obstacle on the shortest path that at least one other candidate avoids
    for p in shortest[len(shortest) // 4: 3 * len(shortest) // 4]:
        obs = box(p[0] - 0.2, p[1] - 0.2, p[0] + 0.2, p[1] + 0.2)
        if any(not any(fp.intersects(obs) for fp in fps) for fps in others):
            break
    else:
        pytest.fail("test setup: no separating obstacle position found")
    env.add_obstacle(obs)
    assert not env.is_path_collision_free(shortest)
    path = ReedsSheppPlanner().plan(env.start, env.goal, env)
    assert path is not None and path != shortest
    assert env.is_path_collision_free(path)
    assert path[-1][:2] == pytest.approx(env.goal[:2], abs=1e-6)


def test_planner_returns_none_when_goal_is_enclosed():
    env = _open_env([box(3.0, 0.0, 12.0, 0.5), box(3.0, 6.0, 12.0, 6.5),
                     box(3.0, 0.0, 3.5, 6.5), box(11.5, 0.0, 12.0, 6.5)])
    assert first_collision_free_path(env.start, env.goal, env, K) is None
