"""Dynamic re-planning: execute a plan while the world changes.

Owner: Person A.

Events (new obstacle, goal shift) are applied at given simulation times. After every
event the executor decides whether the current reference is still valid:

    * new obstacle   -> re-plan only if the REMAINING path is now in collision
    * goal shift     -> always re-plan (the old path ends at the wrong pose)
    * tracking error -> re-plan if the vehicle drifted more than ``max_tracking_error``
                        from the reference (controller mode only)

While planning, the vehicle stands still; the measured planning time is added to the
simulation clock as standing frames, so animations and maneuver times stay honest.

Event ``time`` is DRIVING time (simulation time excluding planning waits). Otherwise the
vehicle position at which an event fires would depend on the CPU speed and experiments
would not be reproducible across machines.

Two execution modes:
    * ``controller=None``: ideal tracking. The vehicle moves along the reference at
      ``speed`` (poses are taken from the path itself). Useful before Pure Pursuit exists
      and to separate planning effects from tracking effects.
    * ``controller=<Controller>``: closed loop with the kinematic bicycle model.

Scenario YAML ``events`` section (yaw in degrees)::

    events:
      - {time: 2.0, type: obstacle, box: [x_min, y_min, x_max, y_max]}
      - {time: 2.0, type: obstacle, car: [x, y, yaw_deg]}
      - {time: 3.0, type: goal_shift, goal: [x, y, yaw_deg]}
"""

from __future__ import annotations

import math
import time
from bisect import bisect_left
from dataclasses import dataclass, field
from pathlib import Path as FsPath

import yaml
from shapely.geometry import Polygon, box

from src.common.types import Controller, Path, Planner, State
from src.common.utils import SCENARIO_DIR, wrap_angle
from src.environment.parking_env import ParkingEnv
from src.vehicle.bicycle_model import step as bicycle_step
from src.vehicle.footprint import rectangle

# ------------------------------------------------------------------------ events


@dataclass(frozen=True)
class ObstacleEvent:
    time: float
    polygon: Polygon


@dataclass(frozen=True)
class GoalShiftEvent:
    time: float
    goal: State


Event = ObstacleEvent | GoalShiftEvent


def events_from_config(cfg: dict, env: ParkingEnv) -> list[Event]:
    """Parse the ``events`` list of a scenario dict (yaw in degrees)."""
    out: list[Event] = []
    for ev in cfg.get("events", []) or []:
        t = float(ev["time"])
        kind = ev["type"]
        if kind == "obstacle":
            if "box" in ev:
                out.append(ObstacleEvent(t, box(*map(float, ev["box"]))))
            elif "car" in ev:
                x, y, yaw_deg = map(float, ev["car"])
                out.append(ObstacleEvent(t, rectangle(x, y, math.radians(yaw_deg),
                                                      env.params.length, env.params.width)))
            elif "polygon" in ev:
                out.append(ObstacleEvent(t, Polygon([tuple(p) for p in ev["polygon"]])))
            else:
                raise ValueError(f"obstacle event needs 'box', 'car' or 'polygon': {ev}")
        elif kind == "goal_shift":
            x, y, yaw_deg = map(float, ev["goal"])
            out.append(GoalShiftEvent(t, (x, y, math.radians(yaw_deg))))
        else:
            raise ValueError(f"unknown event type '{kind}'")
    return sorted(out, key=lambda e: e.time)


def load_dynamic_scenario(name: str) -> tuple[ParkingEnv, list[Event]]:
    """Load ``simulation/scenarios/<name>.yaml`` (e.g. ``dynamic/parallel_goal_shift``)."""
    path = FsPath(name)
    if not (path.suffix.lower() in {".yaml", ".yml"} and path.exists()):
        path = SCENARIO_DIR / f"{name}.yaml"
    env = ParkingEnv.from_yaml(path)
    with path.open("r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    return env, events_from_config(cfg, env)


# ------------------------------------------------------------------------ result


@dataclass
class ReplanRecord:
    sim_time: float  # [s] simulation clock when the re-plan was triggered
    reason: str  # "initial", "path_blocked", "goal_shift", "tracking_error"
    planning_time_ms: float
    success: bool
    frame: int  # index into ``driven`` at which the new reference becomes active
    planner_failure_reason: str = ""  # from planner.last_stats if available


@dataclass
class ExecutionResult:
    success: bool
    failure_reason: str  # "", "initial_plan_failed", "replan_failed", "collision",
    #                      "obstacle_on_vehicle", "timeout", "goal_not_reached"
    driven: Path  # one PathPoint per simulation step (dt)
    references: list[tuple[int, Path]]  # (frame, reference) each time a plan is adopted
    replans: list[ReplanRecord]
    applied_events: list[tuple[int, Event]]  # (frame, event)
    final_goal: State
    sim_time: float  # incl. planning waits
    drive_time: float  # excl. planning waits

    @property
    def n_replans(self) -> int:
        """Number of re-plans after the initial plan."""
        return sum(1 for r in self.replans if r.reason != "initial")

    @property
    def total_planning_time_ms(self) -> float:
        return sum(r.planning_time_ms for r in self.replans)


# ---------------------------------------------------------------------- executor


@dataclass
class ExecutorConfig:
    dt: float = 0.1  # [s]
    speed: float = 1.0  # [m/s] ideal-tracking speed
    max_sim_time: float = 120.0  # [s]
    max_tracking_error: float = 0.5  # [m] controller mode re-plan trigger
    goal_tolerance_xy: float = 0.1  # [m]
    goal_tolerance_yaw: float = math.radians(3.0)  # [rad]
    account_planning_time: bool = True  # vehicle stands still while planning


@dataclass
class _Ref:
    path: Path
    s: list[float] = field(default_factory=list)  # cumulative arc length per point

    def __post_init__(self) -> None:
        acc = 0.0
        self.s = [0.0]
        for a, b in zip(self.path, self.path[1:]):
            acc += math.hypot(b[0] - a[0], b[1] - a[1])
            self.s.append(acc)

    @property
    def length(self) -> float:
        return self.s[-1]

    def index_at(self, s: float) -> int:
        return min(bisect_left(self.s, s - 1e-9), len(self.path) - 1)


def _closest_index(path: Path, state: State, start: int = 0) -> tuple[int, float]:
    best_i, best_d = start, math.inf
    for i in range(start, len(path)):
        d = math.hypot(path[i][0] - state[0], path[i][1] - state[1])
        if d < best_d:
            best_i, best_d = i, d
    return best_i, best_d


class ReplanningExecutor:
    def __init__(
        self,
        planner: Planner,
        controller: Controller | None = None,
        config: ExecutorConfig | None = None,
    ) -> None:
        self.planner = planner
        self.controller = controller
        self.config = config or ExecutorConfig()

    # ------------------------------------------------------------------ helpers
    def _plan(self, start: State, goal: State, env: ParkingEnv) -> tuple[Path | None, float]:
        t0 = time.perf_counter()
        path = self.planner.plan(start, goal, env)
        return path, (time.perf_counter() - t0) * 1000.0

    def _planner_reason(self) -> str:
        stats = getattr(self.planner, "last_stats", None)
        return getattr(stats, "failure_reason", "") or ""

    def _at_goal(self, state: State, goal: State) -> bool:
        cfg = self.config
        return (
            math.hypot(state[0] - goal[0], state[1] - goal[1]) <= cfg.goal_tolerance_xy
            and abs(wrap_angle(state[2] - goal[2])) <= cfg.goal_tolerance_yaw
        )

    # --------------------------------------------------------------------- run
    def run(
        self, env: ParkingEnv, events: list[Event] | None = None, initial_path: Path | None = None
    ) -> ExecutionResult:
        """Execute from ``env.start`` to ``env.goal``. NOTE: ``env`` is modified by events.

        ``initial_path`` skips the initial planning call (e.g. when many runs share the
        same initial plan); it is recorded with 0 ms planning time.
        """
        cfg = self.config
        pending = sorted(events or [], key=lambda e: e.time)
        driven: Path = []
        references: list[tuple[int, Path]] = []
        replans: list[ReplanRecord] = []
        applied: list[tuple[int, Event]] = []
        sim_t = 0.0  # simulation clock incl. planning waits
        drive_t = 0.0  # driving time; events are scheduled on this clock
        state: State = env.start
        direction = 1

        def result(success: bool, reason: str) -> ExecutionResult:
            return ExecutionResult(success, reason, driven, references, replans, applied,
                                   env.goal, sim_t, drive_t)

        def stand_still(ms: float) -> None:
            nonlocal sim_t
            if not cfg.account_planning_time:
                return
            for _ in range(int(math.ceil(ms / 1000.0 / cfg.dt))):
                driven.append((*state, direction))
                sim_t += cfg.dt

        def adopt(path: Path) -> _Ref:
            references.append((len(driven), path))
            reset = getattr(self.controller, "reset", None)
            if callable(reset):
                reset()
            return _Ref(path)

        # ---- initial plan
        if initial_path is not None:
            path, ms, reason = initial_path, 0.0, ""
        else:
            path, ms = self._plan(state, env.goal, env)
            reason = self._planner_reason()
        replans.append(ReplanRecord(sim_t, "initial", ms, path is not None, len(driven), reason))
        driven.append((*state, path[0][3] if path else 1))
        if path is None:
            return result(False, "initial_plan_failed")
        stand_still(ms)
        ref = adopt(path)
        s_cur = 0.0  # ideal mode: arc length travelled along ref
        idx = 0  # index of the current reference point

        while sim_t < cfg.max_sim_time:
            # ---- events due now
            need_replan: str | None = None
            while pending and pending[0].time <= drive_t + 1e-9:
                ev = pending.pop(0)
                applied.append((len(driven) - 1, ev))
                if isinstance(ev, ObstacleEvent):
                    env.add_obstacle(ev.polygon)
                    if env.is_collision(state, margin=0.0):
                        return result(False, "obstacle_on_vehicle")
                    if not env.is_path_collision_free(ref.path[idx:]):
                        need_replan = need_replan or "path_blocked"
                else:
                    env.set_goal(ev.goal)
                    need_replan = "goal_shift"

            # ---- tracking error (controller mode)
            if self.controller is not None and need_replan is None:
                idx, err = _closest_index(ref.path, state, idx)
                if err > cfg.max_tracking_error:
                    need_replan = "tracking_error"

            if need_replan is not None:
                path, ms = self._plan(state, env.goal, env)
                replans.append(ReplanRecord(sim_t, need_replan, ms, path is not None, len(driven),
                                            self._planner_reason()))
                stand_still(ms)
                if path is None:
                    return result(False, "replan_failed")
                ref = adopt(path)
                s_cur, idx = 0.0, 0

            # ---- finished?
            if self.controller is None and s_cur >= ref.length - 1e-9:
                ok = self._at_goal(state, env.goal)
                return result(ok, "" if ok else "goal_not_reached")
            if self.controller is not None:
                # Drive until the controller has finished the reference (vehicle stopped at
                # its end), THEN check the tolerance -- same rule as run_experiments.py.
                # Stopping as soon as the tolerance is entered would end a still-moving
                # manoeuvre and report an error of ~the tolerance itself.
                finished = getattr(self.controller, "is_finished", None)
                if callable(finished):
                    if finished(state, ref.path):
                        ok = self._at_goal(state, env.goal)
                        return result(ok, "" if ok else "goal_not_reached")
                elif self._at_goal(state, env.goal):  # controller without a finish test
                    return result(True, "")

            # ---- move one step
            if self.controller is None:
                s_cur = min(ref.length, s_cur + cfg.speed * cfg.dt)
                idx = ref.index_at(s_cur)
                x, y, yaw, direction = ref.path[idx]
                state = (x, y, yaw)
            else:
                v, steer = self.controller.step(state, ref.path, cfg.dt)
                state = bicycle_step(state, v, steer, cfg.dt, env.params)
                direction = 1 if v >= 0 else -1
            sim_t += cfg.dt
            drive_t += cfg.dt
            driven.append((*state, direction))
            if env.is_collision(state, margin=0.0):
                return result(False, "collision")

        return result(False, "timeout")
