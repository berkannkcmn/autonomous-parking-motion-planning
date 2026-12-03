import sys

import pandas as pd

from src.common.utils import REPO_ROOT

sys.path.insert(0, str(REPO_ROOT / "simulation"))
from rrt_iteration_study import dynamic_run, gap_run, summary_md  # noqa: E402


def test_gap_run_respects_iteration_limit():
    row = gap_run(1.3, iterations=20, seed=0)
    assert row["max_iterations"] == 20 and row["iterations"] <= 20
    if not row["success"]:
        assert row["failure_reason"] in {"max_iterations", "timeout"}


def test_summary_tables_from_small_runs():
    gap = pd.DataFrame([gap_run(1.3, 20, 0), gap_run(1.3, 40, 0)])
    dyn = pd.DataFrame([dynamic_run(20, 0)])
    md = summary_md(gap, dyn)
    assert "| 20 | 1.300 |" in md and "| 40 | 1.300 |" in md
    assert "parallel_goal_shift" in md
