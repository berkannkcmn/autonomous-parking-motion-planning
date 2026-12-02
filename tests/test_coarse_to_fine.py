import math

import pytest
from shapely.geometry import box

from src.environment.parking_env import ParkingEnv
from src.planners import PLANNERS
from src.planners.coarse_to_fine import CoarseToFineConfig, CoarseToFinePlanner
from tests.test_hybrid_astar import angle_diff, assert_path_consistent


def plan(name, **cfg):
    env = ParkingEnv.from_scenario(name)
    planner = CoarseToFinePlanner(CoarseToFineConfig(**cfg))
    return env, planner, planner.plan(env.start, env.goal, env)


def test_registered():
    assert PLANNERS["hybrid_astar_c2f"] is CoarseToFinePlanner


def test_coarse_stage_solves_open_perpendicular_slot():
    env, planner, path = plan("perpendicular_easy")
    assert path is not None, planner.last_stats
    assert planner.last_stage == "coarse"
    assert planner.last_stats.success and planner.last_stats.failure_reason == ""
    assert env.is_path_collision_free(path)
    assert path[-1][:2] == pytest.approx(env.goal[:2], abs=1e-6)
    assert angle_diff(path[-1][2], env.goal[2]) < 1e-6
    assert_path_consistent(path)  # output stays densely sampled (<= 0.1 m)


def test_falls_back_to_fine_when_coarse_primitives_do_not_fit():
    # 0.5 m primitives cannot leave the tight parallel_hard slot
    env, planner, path = plan("parallel_hard")
    assert path is not None, planner.last_stats
    assert planner.last_stage == "fine"
    assert env.is_path_collision_free(path)
    assert_path_consistent(path)


def test_clearance_gate_rejects_close_coarse_path():
    # the coarse path on parallel_medium passes ~6 cm from a parked car
    _, gated, _ = plan("parallel_medium")
    assert gated.last_stage == "fine"
    env, ungated, path = plan("parallel_medium", coarse_min_clearance=None)
    assert ungated.last_stage == "coarse"
    assert min(env.min_clearance(p[:3]) for p in path) < 0.15


def test_input_errors_do_not_trigger_fine_stage():
    env = ParkingEnv.from_scenario("parallel_easy")
    gx, gy, _ = env.goal
    env.add_obstacle(box(gx - 0.5, gy - 0.5, gx + 0.5, gy + 0.5))
    planner = CoarseToFinePlanner()
    assert planner.plan(env.start, env.goal, env) is None
    assert planner.last_stats.failure_reason == "goal_in_collision"
    assert planner.last_stage == ""


def test_overall_time_budget_is_respected():
    env = ParkingEnv.from_scenario("parallel_hard")
    cfg = CoarseToFineConfig(time_limit_s=0.05)
    planner = CoarseToFinePlanner(cfg)
    path = planner.plan(env.start, env.goal, env)
    assert path is None
    assert planner.last_stats.failure_reason in {"timeout", "exhausted"}
    assert planner.last_stats.time_ms < 1000.0
    assert not math.isinf(planner.last_stats.time_ms)
