import sys
from types import SimpleNamespace

import pandas as pd

from src.common.utils import REPO_ROOT

sys.path.insert(0, str(REPO_ROOT / "simulation"))
from run_dynamic_experiments import markdown_table, outcome, run_one, summarize  # noqa: E402


def _res(success, reason="", planner_reason=""):
    return SimpleNamespace(success=success, failure_reason=reason,
                           replans=[SimpleNamespace(planner_failure_reason=planner_reason)])


def test_outcome_expects_a_clean_stop_when_the_slot_is_blocked():
    blocked = "dynamic/parallel_blocked_slot"
    assert outcome(blocked, _res(False, "replan_failed", "goal_in_collision")) == "expected"
    assert outcome(blocked, _res(False, "collision")) == "collision"
    assert outcome("dynamic/parallel_goal_shift", _res(True)) == "expected"
    assert outcome("dynamic/parallel_goal_shift", _res(False, "replan_failed", "timeout")) == "replan_failed:timeout"


def test_one_run_per_scenario_and_summary():
    rows = [run_one(s, "hybrid_astar_c2f", 0) for s in
            ("dynamic/parallel_goal_shift", "dynamic/parallel_blocked_slot")]
    assert [r["outcome"] for r in rows] == ["expected", "expected"]
    assert rows[0]["n_replans"] >= 1 and rows[0]["final_position_error_m"] <= 0.1
    summary = summarize(pd.DataFrame(rows))
    assert list(summary.expected_rate) == [100.0, 100.0]
    table = markdown_table(summary)
    assert table.count("\n") == 4 and "| dur |" in table
