import pytest
from shapely.ops import unary_union

from src.environment.parking_env import ParkingEnv
from src.environment.scenario_builder import (
    min_parallel_slot_single_arc,
    parallel_scenario,
    perpendicular_scenario,
)
from src.vehicle.params import DEFAULT_PARAMS


def same_geometry(a: ParkingEnv, b: ParkingEnv) -> bool:
    ua, ub = unary_union(a.obstacles), unary_union(b.obstacles)
    return (
        a.bounds == pytest.approx(b.bounds)
        and ua.symmetric_difference(ub).area < 1e-6
        and a.start == pytest.approx(b.start, abs=1e-3)
        and a.goal == pytest.approx(b.goal, abs=1e-3)
    )


@pytest.mark.parametrize("diff,ratio", [("easy", 1.6), ("medium", 1.4), ("hard", 1.3)])
def test_parallel_builder_matches_yaml(diff, ratio):
    assert same_geometry(parallel_scenario(ratio), ParkingEnv.from_scenario(f"parallel_{diff}"))


@pytest.mark.parametrize("diff,ratio,aisle", [("easy", 1.6, 7.0), ("medium", 1.4, 6.0), ("hard", 1.25, 5.0)])
def test_perpendicular_builder_matches_yaml(diff, ratio, aisle):
    built = perpendicular_scenario(ratio, aisle)
    assert same_geometry(built, ParkingEnv.from_scenario(f"perpendicular_{diff}"))


@pytest.mark.parametrize("ratio", [1.05, 1.3, 2.0])
def test_built_parallel_start_goal_free(ratio):
    env = parallel_scenario(ratio)
    assert not env.is_collision(env.start) and not env.is_collision(env.goal)


def test_single_arc_bound_value():
    # R = 3.856, w/2 = 0.9, L_wb + f_o = 3.6, r_o = 0.9  ->  ~6.08 m (~1.35 x vehicle length)
    assert min_parallel_slot_single_arc() == pytest.approx(6.08, abs=0.01)
    assert min_parallel_slot_single_arc() / DEFAULT_PARAMS.length == pytest.approx(1.351, abs=0.002)
