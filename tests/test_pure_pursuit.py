import math

import numpy as np
import pytest

from src.common.utils import wrap_angle
from src.control.pure_pursuit import PurePursuitConfig, PurePursuitController, is_s_curve, split_segments
from src.environment.scenario_builder import random_start
from src.metrics.metrics import final_errors
from src.optimization.smoothing import smooth_path
from src.environment.parking_env import ParkingEnv
from src.planners.coarse_to_fine import CoarseToFineConfig, CoarseToFinePlanner
from src.planners.hybrid_astar import HybridAStarConfig
from src.planners.reeds_shepp import reeds_shepp_path
from src.planners.replanning import ReplanningExecutor, load_dynamic_scenario
from src.vehicle.bicycle_model import step
from src.vehicle.params import DEFAULT_PARAMS

P = DEFAULT_PARAMS
DT = 0.1


def full_lock_planner() -> CoarseToFinePlanner:
    """The planner these regression cases were found with: paths at full steering lock
    (curvature_scale 1.0, the default before 0.95) -- the hardest case for the controller."""
    return CoarseToFinePlanner(CoarseToFineConfig(fine=HybridAStarConfig(curvature_scale=1.0)))


SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]


def drive(ref, start=None, env=None, cfg=None, max_time=120.0):
    """Closed loop; returns (driven states, commands, crashed)."""
    ctrl = PurePursuitController(cfg, P)
    s = start or ref[0][:3]
    states, cmds = [s], []
    for _ in range(int(max_time / DT)):
        v, st = ctrl.step(s, ref, DT)
        cmds.append((v, st))
        s = step(s, v, st, DT, P)
        states.append(s)
        if env is not None and env.is_collision(s, margin=0.0):
            return states, cmds, True
        if ctrl.is_finished(s, ref):
            break
    return states, cmds, False


def straight(x0, x1, direction, n=None):
    n = n or int(round(abs(x1 - x0) / 0.1))
    return [(x0 + (x1 - x0) * i / n, 0.0, 0.0, direction) for i in range(n + 1)]


def lateral_error(states, ref):
    return max(min(math.hypot(s[0] - p[0], s[1] - p[1]) for p in ref) for s in states)


# ---------------------------------------------------------------- speed zones
def test_speed_zones_cruise_on_straights_only():
    """A long straight is driven at up to cruise_speed (1.5 m/s) and still stops at its end;
    a full-lock arc stays at target_speed; cruise_speed = target_speed restores 0.5 m/s."""
    ref = straight(0.0, 20.0, 1)
    states, cmds, crashed = drive(ref)
    assert not crashed and max(v for v, _ in cmds) > 1.4
    assert math.hypot(states[-1][0] - 20.0, states[-1][1]) < 0.1  # stopped at the end
    slow_states, slow_cmds, _ = drive(ref, cfg=PurePursuitConfig(cruise_speed=0.5))
    assert max(v for v, _ in slow_cmds) <= 0.5 + 1e-9
    assert len(states) < 0.6 * len(slow_states)  # the approach takes far less time
    k = P.max_curvature
    arc = [(math.sin(k * s) / k, (1 - math.cos(k * s)) / k, k * s, 1) for s in np.arange(0.0, 6.0, 0.1)]
    _, arc_cmds, _ = drive(arc)
    assert max(v for v, _ in arc_cmds) <= 0.5 + 1e-9


# ---------------------------------------------------------------- segments
def test_split_segments_shares_the_cusp():
    path = straight(0.0, 1.0, 1) + [(1.0 - 0.1 * i, 0.0, 0.0, -1) for i in range(1, 6)]
    segs = split_segments(path)
    assert [s[0][3] for s in segs] == [1, -1]
    assert segs[0][-1][:3] == segs[1][0][:3] == (1.0, 0.0, 0.0)
    assert all(p[3] == 1 for p in segs[0]) and all(p[3] == -1 for p in segs[1])
    assert split_segments([]) == []


# ------------------------------------------------------------ basic tracking
@pytest.mark.parametrize("direction", [1, -1])
def test_straight_line_with_lateral_offset(direction):
    ref = straight(0.0, 8.0 * direction, direction)
    states, cmds, _ = drive(ref, start=(0.0, 0.3, 0.0))
    end = states[-1]
    assert abs(end[0] - ref[-1][0]) < 0.05
    assert abs(end[1]) < 0.03  # converged to the line
    assert all(v * direction >= 0 for v, _ in cmds)  # never drives the wrong way


@pytest.mark.parametrize("goal", [(4.0, 3.0, math.pi / 2), (-4.0, 2.0, -math.pi / 4)])
def test_reeds_shepp_path_with_cusps(goal):
    ref = reeds_shepp_path((0.0, 0.0, 0.0), goal, P.max_curvature, 0.1)
    states, cmds, _ = drive(ref)
    end = states[-1]
    assert math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.1
    assert abs(wrap_angle(end[2] - goal[2])) < math.radians(3.0)
    assert lateral_error(states, ref) < 0.15


def test_limits_and_gear_changes():
    ref = reeds_shepp_path((0.0, 0.0, 0.0), (-3.0, 2.0, math.pi), P.max_curvature, 0.1)
    assert len(split_segments(ref)) >= 2
    _, cmds, _ = drive(ref)
    assert all(abs(v) <= P.max_speed + 1e-9 and abs(st) <= P.max_steer + 1e-9 for v, st in cmds)
    for (v0, s0), (v1, s1) in zip(cmds, cmds[1:]):
        assert abs(s1 - s0) <= P.max_steer_rate * DT + 1e-9
        assert abs(v1 - v0) <= P.max_accel * DT + 1e-9 or v1 == 0.0  # stop is exact
        assert v0 * v1 >= 0.0  # direction changes only through standstill


def test_reset_and_new_reference():
    ctrl = PurePursuitController()
    a = straight(0.0, 2.0, 1)
    ctrl.step((0.0, 0.0, 0.0), a, DT)
    b = straight(0.0, -2.0, -1)
    v, _ = ctrl.step((0.0, 0.0, 0.0), b, DT)  # a new reference is picked up automatically
    assert v <= 0.0
    ctrl.reset()
    assert ctrl.segment_index == 0 and ctrl.current_speed == 0.0


# ------------------------------------------------------- closed loop, scenarios
@pytest.mark.parametrize("name", SCENARIOS)
def test_parks_in_every_scenario(name):
    env = ParkingEnv.from_scenario(name)
    ref = CoarseToFinePlanner().plan(env.start, env.goal, env)
    states, _, crashed = drive(ref, env=env)
    end, g = states[-1], env.goal
    assert not crashed
    assert math.hypot(end[0] - g[0], end[1] - g[1]) < 0.1
    assert abs(wrap_angle(end[2] - g[2])) < math.radians(3.0)
    assert lateral_error(states, ref) < env.safety_margin  # the margin absorbs the error


def test_executor_with_controller_on_dynamic_scenario():
    env, events = load_dynamic_scenario("dynamic/perpendicular_obstacle")
    res = ReplanningExecutor(CoarseToFinePlanner(), PurePursuitController()).run(env, events)
    assert res.success, res.failure_reason
    assert res.n_replans >= 1


def test_executor_stops_when_controller_finishes_off_goal():
    env = ParkingEnv.from_scenario("parallel_easy")
    ref = CoarseToFinePlanner().plan(env.start, env.goal, env)
    short = ref[: len(ref) // 2]  # ends far from the goal
    res = ReplanningExecutor(CoarseToFinePlanner(), PurePursuitController()).run(env, [], initial_path=short)
    assert not res.success and res.failure_reason == "goal_not_reached"
    assert res.drive_time < 60.0


# Random-start poses (run_experiments seeds) that failed before the steering-rate-aware
# speed cap and the short-segment lookahead: a crash in the reverse S-curve, or a final
# heading error of 4-8 deg after the short final segments.
HARD_STARTS = [
    ("parallel_easy", (17.714, 3.987, 0.158)),
    ("parallel_medium", (19.371, 4.7, -0.186)),
    ("parallel_hard", (17.812, 4.737, -0.095)),
]


def drive_from(name, start, cfg=None):
    env = ParkingEnv.from_scenario(name)
    ref = full_lock_planner().plan(start, env.goal, env)
    assert ref is not None
    states, _, crashed = drive(ref, start=start, env=env, cfg=cfg)
    end, g = states[-1], env.goal
    return (not crashed and math.hypot(end[0] - g[0], end[1] - g[1]) < 0.1
            and abs(wrap_angle(end[2] - g[2])) < math.radians(3.0)), lateral_error(states, ref)


@pytest.mark.parametrize("name,start", HARD_STARTS)
def test_parks_from_hard_random_starts(name, start):
    ok, err = drive_from(name, start)
    assert ok
    assert err < 0.1


def test_hard_starts_fail_without_the_fixes():
    old = PurePursuitConfig(steer_preview=0.0, short_lookahead=0.5)
    assert sum(not drive_from(n, s, old)[0] for n, s in HARD_STARTS) >= 2


# ------------------------------------------------------------ short S-curves
def test_is_s_curve():
    tol = 0.05
    assert not is_s_curve(np.radians([35.0, 35.0, 35.0]), tol)  # one-way arc
    assert not is_s_curve(np.radians([0.0, 1.0, -1.0]), tol)  # straight (noise)
    assert is_s_curve(np.radians([-35.0, -35.0, 17.5]), tol)


def goal_shift_seed_18(cfg):
    """dynamic/parallel_goal_shift from random start seed 18: the re-planned path ends
    with a 0.99 m forward S-curve (full right, then full left lock)."""
    env, events = load_dynamic_scenario("dynamic/parallel_goal_shift")
    env.start = random_start(env, np.random.default_rng(18))
    ctrl = PurePursuitController(cfg, env.params)
    res = ReplanningExecutor(full_lock_planner(), ctrl, smoother=smooth_path).run(env, events)
    _, yaw_err = final_errors(res.driven[-1][:3], res.final_goal)
    return res, yaw_err


def test_short_s_curve_keeps_base_lookahead():
    res, yaw_err = goal_shift_seed_18(PurePursuitConfig())
    assert res.success, res.failure_reason
    assert yaw_err < 1.5
    old, old_err = goal_shift_seed_18(PurePursuitConfig(short_lookahead_on_s_curves=True))
    assert not old.success and old_err > 3.0  # the old rule: 3.7 deg
