import math

import pytest
from shapely.geometry import box

from src.common.utils import SCENARIO_DIR
from src.environment.parking_env import ParkingEnv
from src.vehicle.params import DEFAULT_PARAMS

SCENARIOS = sorted(p.stem for p in SCENARIO_DIR.glob("*.yaml"))


def make_env() -> ParkingEnv:
    """Empty 20 x 10 m workspace with a single 2 x 2 m obstacle at x in [10, 12], y in [4, 6]."""
    return ParkingEnv(
        bounds=(0.0, 0.0, 20.0, 10.0),
        obstacles=[box(10.0, 4.0, 12.0, 6.0)],
        start=(2.0, 5.0, 0.0),
        goal=(15.0, 5.0, 0.0),
    )


def test_all_six_scenarios_exist():
    expected = {f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")}
    assert expected.issubset(set(SCENARIOS))


@pytest.mark.parametrize("name", SCENARIOS)
def test_start_and_goal_are_collision_free(name):
    env = ParkingEnv.from_scenario(name)
    assert not env.is_collision(env.start)
    assert not env.is_collision(env.goal)
    assert env.min_clearance(env.goal) > 0.0


@pytest.mark.parametrize("difficulty,ratio", [("easy", 1.6), ("medium", 1.4), ("hard", 1.3)])
def test_parallel_gap_ratios(difficulty, ratio):
    env = ParkingEnv.from_scenario(f"parallel_{difficulty}")
    assert env.spot.length == pytest.approx(ratio * DEFAULT_PARAMS.length, abs=1e-3)


def test_free_pose():
    env = make_env()
    assert not env.is_collision((2.0, 5.0, 0.0))


def test_overlap_with_obstacle_collides():
    env = make_env()
    # body centre placed on the obstacle centre
    state = (11.0 - DEFAULT_PARAMS.center_offset, 5.0, 0.0)
    assert env.is_collision(state)
    assert env.min_clearance(state) == 0.0


def test_leaving_workspace_collides():
    env = make_env()
    assert env.is_collision((5.0, 0.2, 0.0))  # half of the body below y = 0
    assert env.is_collision((19.0, 5.0, 0.0))  # front bumper beyond x = 20


def test_orientation_matters():
    env = make_env()
    # Rear axle at x=8.5 facing +x reaches x = 8.5 + 3.6 = 12.1 (hits obstacle);
    # facing +y it stays at x <= 9.4 (free).
    assert env.is_collision((8.5, 5.0, 0.0))
    assert not env.is_collision((8.5, 2.0, math.pi / 2))
    assert not env.is_collision((8.5, 1.0, math.pi))


def test_min_clearance_exact_value():
    env = make_env()
    # Front bumper at x = 5.4 + 3.6 = 9.0 -> 1.0 m to the obstacle; walls are farther.
    state = (5.4, 5.0, 0.0)
    assert env.min_clearance(state) == pytest.approx(1.0, abs=1e-9)


def test_min_clearance_decreases_when_approaching():
    env = make_env()
    far = env.min_clearance((3.0, 5.0, 0.0))
    near = env.min_clearance((5.0, 5.0, 0.0))
    assert far > near > 0.0


def test_safety_margin_inflates_footprint():
    env = make_env()
    state = (6.3, 5.0, 0.0)  # front bumper at 9.9 -> 0.1 m clearance
    assert not env.is_collision(state)
    env.safety_margin = 0.2
    assert env.is_collision(state)


def test_add_obstacle_at_runtime():
    env = make_env()
    state = (2.0, 5.0, 0.0)
    assert not env.is_collision(state)
    env.add_obstacle(box(3.0, 4.5, 3.5, 5.5))
    assert env.is_collision(state)


@pytest.mark.parametrize("name", ["parallel_hard", "perpendicular_hard"])
def test_fast_precheck_matches_exact_check(name):
    """The clearance-grid pre-check is only an accelerator: results must equal shapely."""
    import random

    from src.vehicle.footprint import vehicle_polygon

    env = ParkingEnv.from_scenario(name)
    rng = random.Random(0)
    x0, y0, x1, y1 = env.bounds
    for margin in (0.0, 0.3):
        env.safety_margin = margin
        for _ in range(3000):
            s = (rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(-math.pi, math.pi))
            fp = vehicle_polygon(s, env.params, margin)
            exact = (not env._prepared_workspace.contains(fp)) or env._prepared_obstacles.intersects(fp)
            assert env.is_collision(s) == exact
