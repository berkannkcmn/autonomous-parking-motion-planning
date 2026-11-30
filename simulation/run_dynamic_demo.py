"""Run a dynamic scenario (new obstacle / goal shift) with re-planning and animate it.

Examples (from the repo root):
    python simulation/run_dynamic_demo.py --scenario dynamic/perpendicular_obstacle
    python simulation/run_dynamic_demo.py --scenario dynamic/parallel_goal_shift
    python simulation/run_dynamic_demo.py --scenario dynamic/parallel_blocked_slot --save results/blocked.gif --no-show

Uses Pure Pursuit if it is implemented (and --controller pure_pursuit is given),
otherwise ideal tracking along the planned path.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.common.utils import SCENARIO_DIR, set_seed  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.planners import PLANNERS  # noqa: E402
from src.planners.replanning import (  # noqa: E402
    ExecutionResult,
    ExecutorConfig,
    GoalShiftEvent,
    ObstacleEvent,
    ReplanningExecutor,
    load_dynamic_scenario,
)
from src.visualization.animator import DynamicOverlay, animate_path  # noqa: E402


def overlay_from_result(result: ExecutionResult, initial_goal) -> DynamicOverlay:
    goals = [(0, initial_goal)]
    obstacles = []
    for frame, ev in result.applied_events:
        if isinstance(ev, ObstacleEvent):
            obstacles.append((frame, ev.polygon))
        elif isinstance(ev, GoalShiftEvent):
            goals.append((frame, ev.goal))
    return DynamicOverlay(obstacles=obstacles, goals=goals, references=result.references)


def print_summary(result: ExecutionResult) -> None:
    print(f"[dynamic] success={result.success} failure_reason={result.failure_reason!r} "
          f"re-plans={result.n_replans} sim_time={result.sim_time:.1f} s "
          f"total planning={result.total_planning_time_ms:.0f} ms")
    for r in result.replans:
        extra = f" ({r.planner_failure_reason})" if r.planner_failure_reason else ""
        print(f"    t={r.sim_time:5.1f} s  {r.reason:14s} {r.planning_time_ms:7.0f} ms  "
              f"{'OK' if r.success else 'FAILED'}{extra}")
    x, y, yaw = result.driven[-1][:3]
    print(f"    final pose: x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f} deg")


def main(argv: list[str] | None = None) -> int:
    dynamic = sorted(p.relative_to(SCENARIO_DIR).with_suffix("").as_posix()
                     for p in (SCENARIO_DIR / "dynamic").glob("*.yaml"))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", default="dynamic/perpendicular_obstacle",
                        help=f"one of: {', '.join(dynamic)} (or a path to a .yaml file)")
    parser.add_argument("--planner", default="hybrid_astar", choices=list(PLANNERS.keys()))
    parser.add_argument("--controller", default="none", choices=["none", "pure_pursuit"])
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--speed", type=float, default=1.0, help="ideal-tracking speed [m/s]")
    parser.add_argument("--save", type=FsPath, default=None)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args(argv)

    set_seed(args.seed)
    env, events = load_dynamic_scenario(args.scenario)
    initial_goal = env.goal
    planner = PLANNERS[args.planner](seed=args.seed)
    controller = PurePursuitController(params=env.params) if args.controller == "pure_pursuit" else None
    executor = ReplanningExecutor(planner, controller, ExecutorConfig(dt=args.dt, speed=args.speed))
    print(f"[dynamic] scenario={env.name} planner={args.planner} controller={args.controller} "
          f"events={len(events)}")

    result = executor.run(env, events)
    print_summary(result)

    title = (f"{env.name} | {args.planner} | "
             f"{'OK' if result.success else 'FAIL: ' + result.failure_reason} | re-plans: {result.n_replans}")
    animate_path(env, result.driven, dt=args.dt, title=title, save_path=args.save,
                 show=not args.no_show, overlay=overlay_from_result(result, initial_goal))
    return 0 if result.success else 1


if __name__ == "__main__":
    raise SystemExit(main())
