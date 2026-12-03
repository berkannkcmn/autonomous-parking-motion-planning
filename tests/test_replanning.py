import math

import pytest
from shapely.geometry import box

from src.environment.parking_env import ParkingEnv
from src.planners.hybrid_astar import HybridAStarPlanner
from src.planners.reeds_shepp import reeds_shepp_path
from src.planners.replanning import (
    ExecutorConfig,
    GoalShiftEvent,
    ObstacleEvent,
    ReplanningExecutor,
    events_from_config,
    load_dynamic_scenario,
)
from src.vehicle.params import DEFAULT_PARAMS


def run(env, events=(), **cfg):
    return ReplanningExecutor(HybridAStarPlanner(), config=ExecutorConfig(**cfg)).run(env, list(events))


def at(result, goal, tol=1e-6):
    x, y, yaw = result.driven[-1][:3]
    return math.hypot(x - goal[0], y - goal[1]) < tol and abs(
        (yaw - goal[2] + math.pi) % (2 * math.pi) - math.pi) < tol


def collision_free(result, env):
    return all(not env.is_collision(p[:3]) for p in result.driven)


def test_no_events_follows_initial_plan():
    env = ParkingEnv.from_scenario("parallel_medium")
    r = run(env)
    assert r.success and r.failure_reason == ""
    assert r.n_replans == 0 and len(r.references) == 1
    assert at(r, env.goal) and collision_free(r, env)


def test_obstacle_off_path_does_not_trigger_replan():
    env = ParkingEnv.from_scenario("parallel_medium")
    r = run(env, [ObstacleEvent(1.0, box(2.0, 6.0, 3.0, 7.0))])
    assert r.success and r.n_replans == 0
    assert len(r.applied_events) == 1


def test_obstacle_on_path_triggers_successful_replan():
    env = ParkingEnv.from_scenario("parallel_medium")
    # lies on the initial path (vehicle reaches it at ~2 s) but leaves the slot entry open
    r = run(env, [ObstacleEvent(1.0, box(16.5, 3.8, 16.9, 4.2))])
    assert [rec.reason for rec in r.replans] == ["initial", "path_blocked"]
    assert r.success, r.failure_reason
    assert at(r, env.goal) and collision_free(r, env)  # env now contains the new obstacle


def test_goal_shift_reaches_new_goal():
    env = ParkingEnv.from_scenario("parallel_medium")
    new_goal = (env.goal[0] + 0.4, env.goal[1], env.goal[2])
    r = run(env, [GoalShiftEvent(3.0, new_goal)])
    assert r.success and r.n_replans == 1 and r.replans[1].reason == "goal_shift"
    assert at(r, new_goal) and r.final_goal == new_goal


def test_blocked_slot_fails_cleanly():
    env, events = load_dynamic_scenario("dynamic/parallel_blocked_slot")
    r = ReplanningExecutor(HybridAStarPlanner()).run(env, events)
    assert not r.success and r.failure_reason == "replan_failed"
    assert r.replans[-1].planner_failure_reason == "goal_in_collision"
    assert collision_free(r, env)


def test_obstacle_on_vehicle():
    env = ParkingEnv.from_scenario("parallel_medium")
    x, y, _ = env.start
    r = run(env, [ObstacleEvent(0.5, box(x - 2.0, y - 2.0, x + 4.0, y + 2.0))])
    assert not r.success and r.failure_reason == "obstacle_on_vehicle"


def test_event_timing_independent_of_planning_time():
    """Events fire on driving time, so the pose at the event does not depend on the CPU."""
    poses = []
    for account in (True, False):
        env = ParkingEnv.from_scenario("parallel_medium")
        r = run(env, [ObstacleEvent(2.0, box(2.0, 6.0, 3.0, 7.0))], account_planning_time=account)
        frame = r.applied_events[0][0]
        poses.append(r.driven[frame][:3])
    assert poses[0] == pytest.approx(poses[1])


def test_dynamic_scenarios_load_and_behave():
    for name, ok in [("dynamic/perpendicular_obstacle", True), ("dynamic/parallel_goal_shift", True)]:
        env, events = load_dynamic_scenario(name)
        assert events
        r = ReplanningExecutor(HybridAStarPlanner()).run(env, events)
        assert r.success == ok and r.n_replans >= 1


def test_events_from_config_parsing():
    env = ParkingEnv.from_scenario("parallel_easy")
    evs = events_from_config({"events": [
        {"time": 3.0, "type": "goal_shift", "goal": [1.0, 2.0, 90.0]},
        {"time": 1.0, "type": "obstacle", "car": [5.0, 5.0, 0.0]},
        {"time": 2.0, "type": "obstacle", "polygon": [[0, 0], [1, 0], [1, 1]]},
    ]}, env)
    assert [e.time for e in evs] == [1.0, 2.0, 3.0]  # sorted
    assert evs[0].polygon.area == pytest.approx(DEFAULT_PARAMS.length * DEFAULT_PARAMS.width)
    assert evs[2].goal == pytest.approx((1.0, 2.0, math.pi / 2))
    with pytest.raises(ValueError):
        events_from_config({"events": [{"time": 1.0, "type": "meteor"}]}, env)


# ---------------------------------------------------------- controller mode
class _StraightController:
    """Ignores the reference and drives straight: tracking error must trigger a re-plan."""

    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1

    def step(self, state, ref, dt):
        return 1.0, 0.0


class _RSPlanner:
    def plan(self, start, goal, env):
        return reeds_shepp_path(start, goal, DEFAULT_PARAMS.max_curvature)


def test_tracking_error_triggers_replan_in_controller_mode():
    env = ParkingEnv(bounds=(-50.0, -50.0, 50.0, 50.0), obstacles=[],
                     start=(0.0, 0.0, 0.0), goal=(0.0, 10.0, math.pi))  # needs a U-turn
    ctrl = _StraightController()
    ex = ReplanningExecutor(_RSPlanner(), ctrl, ExecutorConfig(max_sim_time=5.0, max_tracking_error=0.5))
    r = ex.run(env)
    assert any(rec.reason == "tracking_error" for rec in r.replans)
    assert ctrl.resets == len(r.references)  # controller reset whenever a new reference is adopted
    assert r.failure_reason == "timeout"


class _OvershootController:
    """Drives straight at 1 m/s and only 'finishes' 2 m past the goal."""

    def __init__(self, goal_x):
        self.goal_x = goal_x

    def step(self, state, ref, dt):
        return 1.0, 0.0

    def is_finished(self, state, ref):
        return state[0] >= self.goal_x + 2.0


class _StraightPlanner:
    def plan(self, start, goal, env):
        n = int(round((goal[0] - start[0]) / 0.1))
        return [(start[0] + 0.1 * i, start[1], 0.0, 1) for i in range(n + 1)]


def test_controller_mode_does_not_stop_on_entering_the_tolerance():
    """A vehicle that passes THROUGH the goal tolerance while still driving has not parked:
    the result is decided when the controller finishes (same rule as run_experiments)."""
    env = ParkingEnv(bounds=(-50.0, -50.0, 50.0, 50.0), obstacles=[],
                     start=(0.0, 0.0, 0.0), goal=(5.0, 0.0, 0.0))
    r = ReplanningExecutor(_StraightPlanner(), _OvershootController(5.0)).run(env)
    assert r.failure_reason == "goal_not_reached"
    assert r.driven[-1][0] >= 7.0 - 1e-9


def test_controller_without_finish_test_stops_at_the_goal():
    env = ParkingEnv(bounds=(-50.0, -50.0, 50.0, 50.0), obstacles=[],
                     start=(0.0, 0.0, 0.0), goal=(5.0, 0.0, 0.0))
    ctrl = _OvershootController(5.0)
    ctrl.is_finished = None  # no finish test -> stop as soon as the tolerance is reached
    r = ReplanningExecutor(_StraightPlanner(), ctrl).run(env)
    assert r.success and abs(r.driven[-1][0] - 5.0) <= 0.1


class _MarginRecordingPlanner:
    """Plans with Hybrid A* and remembers the safety margin it was called with."""

    def __init__(self) -> None:
        self.inner = HybridAStarPlanner()
        self.margins: list[float] = []

    @property
    def last_stats(self):
        return self.inner.last_stats

    def plan(self, start, goal, env):
        self.margins.append(env.safety_margin)
        return self.inner.plan(start, goal, env)


def _env_with_obstacle_in_margin(gap: float = 0.05):
    """parallel_medium with a box ``gap`` m in front of the start pose (inside 0.1 m)."""
    env = ParkingEnv.from_scenario("parallel_medium")
    assert env.safety_margin == pytest.approx(0.1)
    x, y, yaw = env.start
    front = env.footprint(env.start).bounds  # inflated; yaw 0 in parallel_medium
    assert abs(yaw) < 1e-9
    nose = front[2] - env.safety_margin  # real front bumper x
    env.add_obstacle(box(nose + gap, y - 0.3, nose + gap + 0.3, y + 0.3))
    assert env.is_collision(env.start) and not env.is_collision(env.start, margin=0.0)
    return env


def test_start_inside_margin_is_planned_with_relaxed_margin():
    env = _env_with_obstacle_in_margin(0.05)
    planner = _MarginRecordingPlanner()
    r = ReplanningExecutor(planner).run(env)
    assert r.success, r.failure_reason
    rec = r.replans[0]
    assert rec.relaxed and rec.margin_m == pytest.approx(0.04) and r.n_relaxed == 1
    assert planner.margins == [pytest.approx(0.04)]
    assert env.safety_margin == pytest.approx(0.1)  # restored afterwards
    assert all(not env.is_collision(p[:3], margin=0.0) for p in r.driven)


def test_relaxation_can_be_disabled():
    env = _env_with_obstacle_in_margin(0.05)
    r = ReplanningExecutor(HybridAStarPlanner(), config=ExecutorConfig(relax_start_margin=False)).run(env)
    assert not r.success and r.failure_reason == "initial_plan_failed"
    assert r.replans[0].planner_failure_reason == "start_in_collision" and not r.replans[0].relaxed


def test_smoother_is_applied_to_every_plan():
    env = ParkingEnv.from_scenario("parallel_medium")
    calls = []

    def smoother(path, env_):
        calls.append(len(path))
        return path

    new_goal = (env.goal[0] + 0.4, env.goal[1], env.goal[2])
    r = ReplanningExecutor(HybridAStarPlanner(), smoother=smoother).run(env, [GoalShiftEvent(1.0, new_goal)])
    assert r.success and len(calls) == len(r.replans) == 2
    assert r.replans[0].margin_m == pytest.approx(0.1) and not r.replans[0].relaxed
