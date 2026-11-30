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


def test_every_class_has_a_figure_style():
    for key in ("no_effect", "replanned_ok", "failed", "goal_blocked", "on_vehicle"):
        label, color, marker, size = OUTCOMES[key]
        assert label and color.startswith("#") and marker and size > 0
