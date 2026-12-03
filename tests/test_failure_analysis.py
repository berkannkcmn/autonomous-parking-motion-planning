import sys
from types import SimpleNamespace

from src.common.utils import REPO_ROOT

sys.path.insert(0, str(REPO_ROOT / "simulation"))
from failure_analysis import classify  # noqa: E402
from failure_plots import OUTCOMES  # noqa: E402


def _result(success, failure_reason="", n_replans=0, planner_reason=""):
    replans = [SimpleNamespace(planner_failure_reason="")]
    if n_replans:
        replans.append(SimpleNamespace(planner_failure_reason=planner_reason))
    return SimpleNamespace(success=success, failure_reason=failure_reason,
                           n_replans=n_replans, replans=replans)


def test_classify_separates_impossible_task_from_planner_failure():
    assert classify(_result(True)) == "no_effect"
    assert classify(_result(True, n_replans=1)) == "replanned_ok"
    assert classify(_result(False, "obstacle_on_vehicle")) == "on_vehicle"
    assert classify(_result(False, "replan_failed", 1, "goal_in_collision")) == "goal_blocked"
    assert classify(_result(False, "replan_failed", 1, "exhausted")) == "failed"
    assert classify(_result(False, "replan_failed", 1, "timeout")) == "failed"
    assert classify(_result(False, "replan_failed", 1, "start_in_collision")) == "start_in_margin"


def test_every_class_has_a_figure_style():
    for key in ("no_effect", "replanned_ok", "failed", "goal_blocked", "on_vehicle", "start_in_margin"):
        label, color, marker, size = OUTCOMES[key]
        assert label and color.startswith("#") and marker and size > 0


# ---------------------------------------------------------- closed-loop sweeps
import math  # noqa: E402

import pandas as pd  # noqa: E402

from failure_analysis import evaluate_tracking, make_planner  # noqa: E402
from failure_plots import planner_compare_figure, seed_median  # noqa: E402
from src.environment.scenario_builder import parallel_scenario  # noqa: E402


def test_evaluate_tracking_without_path_is_not_a_tracking_failure():
    row = evaluate_tracking(parallel_scenario(1.4), None)
    assert row.track_failure == "no_path" and math.isnan(row.parked)


def test_evaluate_tracking_parks_on_a_wide_parallel_slot():
    env = parallel_scenario(1.5)
    env.safety_margin = 0.1
    path = make_planner("hybrid_astar_c2f", 10.0, 0).plan(env.start, env.goal, env)
    row = evaluate_tracking(env, path)
    assert row.parked, row.track_failure
    assert row.final_position_error_m <= 0.1 and row.final_heading_error_deg <= 3.0
    assert row.driven_min_clearance_m > 0.0


def _sweep_frame():
    return pd.DataFrame({
        "gap_ratio": [1.2, 1.2, 1.2, 1.3, 1.3, 1.3],
        "planner": ["rrt_star"] * 6,
        "seed": [0, 1, 2, 0, 1, 2],
        "success": [False, True, True, True, True, True],
        "failure_reason": ["timeout", "", "", "", "", ""],
        "gear_changes": [math.nan, 3, 5, 1, 1, 2],
        "parked": [math.nan, True, False, True, True, True],
    })


def test_seed_median_aggregates_per_sweep_point():
    agg = seed_median(_sweep_frame(), "gap_ratio").set_index("gap_ratio")
    assert agg.loc[1.2, "gear_changes"] == 4.0  # median over successful seeds only
    assert math.isclose(agg.loc[1.2, "plan_rate"], 200 / 3)
    assert math.isclose(agg.loc[1.2, "park_rate"], 100 / 3)
    assert agg.loc[1.3, "park_rate"] == 100.0


def test_seed_median_keeps_single_seed_frames():
    df = _sweep_frame()[lambda d: d.seed == 0]
    assert seed_median(df, "gap_ratio") is df


def test_planner_compare_figure_renders():
    df = pd.concat([_sweep_frame(), _sweep_frame().assign(planner="hybrid_astar_c2f")])
    fig = planner_compare_figure(df, "gap_ratio", "oran", (1.25, "sınır"))
    assert len(fig.axes) == 2 and len(fig.axes[0].lines) >= 2
