"""Run a single parking scenario and show the animation.

Pipeline: scenario -> planner -> (smoothing) -> Pure Pursuit -> bicycle model -> animation.
Every stage that is still a stub (NotImplementedError) is skipped gracefully:
    * no planner / planner not implemented -> drive with a constant (v, steer) command
    * controller not implemented            -> animate the planned path directly

Examples (from the repo root):
    python simulation/run_demo.py --scenario parallel_easy
    python simulation/run_demo.py --scenario perpendicular_hard --planner hybrid_astar
    python simulation/run_demo.py --scenario parallel_easy --save results/demo.gif --no-show
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path as FsPath

# Make `src` importable when running this file directly (works on Windows and Linux).
REPO_ROOT = FsPath(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.common.types import Path, State  # noqa: E402
from src.common.utils import set_seed  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.optimization.smoothing import smooth_path  # noqa: E402
from src.planners import PLANNERS  # noqa: E402
from src.vehicle.bicycle_model import step  # noqa: E402
from src.visualization.animator import animate_path  # noqa: E402


def drive_constant(env: ParkingEnv, v: float, steer: float, duration: float, dt: float) -> Path:
    """Open-loop drive with a constant command; stops at the first collision."""
    state: State = env.start
    direction = 1 if v >= 0 else -1
    path: Path = [(*state, direction)]
    for _ in range(int(round(duration / dt))):
        state = step(state, v, steer, dt, env.params)
        path.append((*state, direction))
        if env.is_collision(state, margin=0.0):
            print(f"[demo] collision at x={state[0]:.2f}, y={state[1]:.2f} -> stopping")
            break
    return path


def track(env: ParkingEnv, ref: Path, dt: float, max_time: float = 120.0) -> Path:
    """Closed-loop tracking of ``ref`` with Pure Pursuit on the bicycle model."""
    controller = PurePursuitController(params=env.params)
    controller.reset()
    state: State = env.start
    driven: Path = [(*state, ref[0][3])]
    for _ in range(int(max_time / dt)):
        v, steer = controller.step(state, ref, dt)
        state = step(state, v, steer, dt, env.params)
        driven.append((*state, 1 if v >= 0 else -1))
        if env.is_collision(state, margin=0.0) or controller.is_finished(state, ref):
            break
    return driven


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", default="parallel_easy",
                        help="scenario name in simulation/scenarios (or a path to a .yaml file)")
    parser.add_argument("--planner", default="none", choices=["none", *PLANNERS.keys()])
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--dt", type=float, default=0.1, help="simulation step [s]")
    parser.add_argument("--v", type=float, default=1.0, help="fallback constant speed [m/s]")
    parser.add_argument("--steer-deg", type=float, default=0.0, help="fallback constant steering [deg]")
    parser.add_argument("--duration", type=float, default=6.0, help="fallback drive duration [s]")
    parser.add_argument("--smooth", action="store_true", help="apply path smoothing after planning")
    parser.add_argument("--save", type=FsPath, default=None, help="save animation as GIF to this path")
    parser.add_argument("--no-show", action="store_true", help="do not open a window")
    args = parser.parse_args(argv)

    set_seed(args.seed)
    env = ParkingEnv.from_scenario(args.scenario)
    print(f"[demo] scenario={env.name} type={env.scenario_type} difficulty={env.difficulty}")

    ref: Path | None = None
    if args.planner != "none":
        planner = PLANNERS[args.planner](seed=args.seed)
        try:
            t0 = time.perf_counter()
            ref = planner.plan(env.start, env.goal, env)
            print(f"[demo] planning took {(time.perf_counter() - t0) * 1000:.1f} ms, "
                  f"{'found' if ref else 'NO PATH'}")
        except NotImplementedError as exc:
            print(f"[demo] planner '{args.planner}' not available yet: {exc}")
        if ref and args.smooth:
            try:
                ref = smooth_path(ref, env)
            except NotImplementedError as exc:
                print(f"[demo] smoothing skipped: {exc}")

    if ref:
        try:
            driven = track(env, ref, args.dt)
            title = f"{env.name} | {args.planner} + Pure Pursuit"
        except NotImplementedError as exc:
            print(f"[demo] controller not available yet ({exc}); animating the planned path")
            driven = ref
            title = f"{env.name} | {args.planner} (planned path, no controller)"
    else:
        print(f"[demo] fallback: constant command v={args.v} m/s, steer={args.steer_deg} deg "
              f"for {args.duration} s")
        driven = drive_constant(env, args.v, math.radians(args.steer_deg), args.duration, args.dt)
        title = f"{env.name} | constant command (no planner)"

    final: State = driven[-1][:3]
    print(f"[demo] final pose: x={final[0]:.2f} y={final[1]:.2f} yaw={math.degrees(final[2]):.1f} deg, "
          f"collision={env.is_collision(final, margin=0.0)}, clearance={env.min_clearance(final):.2f} m")

    animate_path(env, driven, reference=ref, dt=args.dt, title=title,
                 save_path=args.save, show=not args.no_show)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
