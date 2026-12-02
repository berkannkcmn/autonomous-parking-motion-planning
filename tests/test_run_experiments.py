import math
import sys

import numpy as np
import pandas as pd
import pytest

from src.common.utils import REPO_ROOT
from src.environment.parking_env import ParkingEnv
from src.environment.scenario_builder import random_start

sys.path.insert(0, str(REPO_ROOT / "simulation"))
import run_experiments as rx  # noqa: E402


def test_random_start_is_reproducible_and_free():
    env = ParkingEnv.from_scenario("parallel_hard")
    a = random_start(env, np.random.default_rng(5))
    b = random_start(env, np.random.default_rng(5))
    c = random_start(env, np.random.default_rng(6))
    assert a == b and a != c
    for seed in range(20):
        s = random_start(env, np.random.default_rng(seed))
        assert not env.is_collision(s)
        assert abs(s[0] - env.start[0]) <= 3.0 and abs(s[1] - env.start[1]) <= 0.5
        assert abs(s[2] - env.start[2]) <= math.radians(15.0) + 1e-9


def test_run_one_success_row():
    row = rx.run_one("parallel_easy", "hybrid_astar_c2f", seed=0)
    assert row["success"], row["failure_reason"]
    assert row["final_position_error_m"] < rx.GOAL_TOL_XY
    assert row["final_heading_error_deg"] < rx.GOAL_TOL_YAW_DEG
    assert row["gear_changes"] >= 1 and row["path_length_m"] > 5.0
    assert row["min_clearance_m"] > 0.0 and row["rms_tracking_error_m"] < 0.1
    assert row["planning_time_ms"] > 0.0 and row["drive_time_s"] > 0.0


def test_run_one_reports_planner_failure():
    from src.planners import PLANNERS
    from src.planners.rrt_star import RRTStarConfig, RRTStarPlanner

    PLANNERS["_tiny_rrt"] = lambda seed=None: RRTStarPlanner(RRTStarConfig(max_iterations=3), seed=seed)
    try:
        row = rx.run_one("parallel_hard", "_tiny_rrt", seed=0)
    finally:
        del PLANNERS["_tiny_rrt"]
    assert not row["success"]
    assert row["failure_reason"] == "no_path:max_iterations"
    assert pd.isna(row["final_position_error_m"])


def test_summary_and_markdown():
    runs = pd.DataFrame([
        {"scenario": "parallel_easy", "planner": "rrt_star", "seed": 0, "success": True, "failure_reason": "",
         "final_position_error_m": 0.02, "final_heading_error_deg": 1.0, "gear_changes": 1, "path_length_m": 8.0,
         "min_clearance_m": 0.2, "planning_time_ms": 100.0, "rms_tracking_error_m": 0.03},
        {"scenario": "parallel_easy", "planner": "rrt_star", "seed": 1, "success": False,
         "failure_reason": "no_path:timeout", "final_position_error_m": None, "final_heading_error_deg": None,
         "gear_changes": None, "path_length_m": None, "min_clearance_m": None, "planning_time_ms": 300.0,
         "rms_tracking_error_m": None},
    ])
    s = rx.summarize(runs)
    assert len(s) == 1
    r = s.iloc[0]
    assert r.success_rate == pytest.approx(50.0) and r.plan_rate == pytest.approx(50.0)
    assert r.final_position_error_m == pytest.approx(0.02)  # successful runs only
    assert r.planning_time_ms == pytest.approx(200.0)  # median over all runs
    assert "no_path:timeout x1" in r.failures
    md = rx.markdown_table(s)
    assert r"| Paralel | easy | RRT\* | 50 |" in md


def test_cli_small_run(tmp_path):
    assert rx.main(["--scenarios", "parallel_easy", "--planners", "hybrid_astar_c2f", "--seeds", "1",
                    "--out", str(tmp_path)]) == 0
    for name in ("runs.csv", "summary.csv", "summary.md", "meta.json"):
        assert (tmp_path / name).exists()
    assert rx.main(["--summarize-only", "--out", str(tmp_path)]) == 0
