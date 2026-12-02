import math

import pytest

from src.environment.parking_env import ParkingEnv
from src.metrics.metrics import (
    RunMetrics,
    final_errors,
    gear_changes,
    min_clearance_along,
    path_length,
    rms_tracking_error,
)

FWD_BACK = [(0.0, 0.0, 0.0, 1), (1.0, 0.0, 0.0, 1), (2.0, 0.0, 0.0, 1), (1.5, 0.0, 0.0, -1), (1.0, 0.0, 0.0, -1)]


def test_path_length_counts_reverse_positive():
    assert path_length(FWD_BACK) == pytest.approx(3.0)
    assert path_length([]) == 0.0 and path_length(FWD_BACK[:1]) == 0.0


def test_gear_changes():
    assert gear_changes(FWD_BACK) == 1
    assert gear_changes(FWD_BACK + [(1.5, 0.0, 0.0, 1)]) == 2
    assert gear_changes([]) == 0


def test_final_errors_wraps_heading():
    pos, yaw = final_errors((3.0, 4.0, math.radians(179.0)), (0.0, 0.0, math.radians(-179.0)))
    assert pos == pytest.approx(5.0)
    assert yaw == pytest.approx(2.0)


def test_rms_tracking_error():
    ref = [(0.1 * i, 0.0, 0.0, 1) for i in range(101)]
    assert rms_tracking_error([(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)], ref) == pytest.approx(0.0)
    assert rms_tracking_error([(1.0, 0.3, 0.0), (2.0, -0.4, 0.0)], ref) == pytest.approx(math.sqrt((0.09 + 0.16) / 2))
    assert math.isnan(rms_tracking_error([], ref))


def test_min_clearance_along_uses_real_footprint():
    env = ParkingEnv.from_scenario("parallel_easy")
    pose = (*env.goal, -1)
    assert min_clearance_along([pose], env) == pytest.approx(env.min_clearance(env.goal))
    assert min_clearance_along([pose], env) > 0.0
    assert math.isnan(min_clearance_along([], env))


def test_run_metrics_to_dict():
    m = RunMetrics("parallel_easy", "hybrid_astar_c2f", 0, True, gear_changes=1)
    d = m.to_dict()
    assert d["scenario"] == "parallel_easy" and d["gear_changes"] == 1 and d["failure_reason"] == ""
