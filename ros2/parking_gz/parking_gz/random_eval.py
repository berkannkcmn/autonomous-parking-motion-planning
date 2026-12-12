"""Batch evaluation on random layouts: Gazebo (physics) vs. the repo's 2D simulator.

For each layout seed: generate a random scenario (NOT filtered for feasibility, so planner
failures count), run it headless in Gazebo (isolated GZ partition / ROS domain), and run the
same scenario through the 2D pipeline (plan -> smooth -> Pure Pursuit on the ideal bicycle
model, as in simulation/run_demo.py). Success criterion is the repo's: no real-footprint
collision, final pose within 0.1 m / 3 deg.

    ros2 run parking_gz random_eval --n 20 --kind mixed --first-seed 1
Output: ~/parking_gz_results/random_eval_<time>.csv + a summary table.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import random
import re
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

from parking_gz.common import add_repo_to_path
from parking_gz.random_scenario import generate

RESULT_RE = re.compile(
    r"RESULT (?P<status>SUCCESS|FAIL)(?: \((?P<reason>[^)]*)\))? \| pos err (?P<pos>[\d.na]+) m, yaw err (?P<yaw>[\d.na]+) deg"
    r" \| collision (?P<col>\w+) \| min clearance (?P<clr>[\d.na]+) m \| RMS tracking (?P<rms>[\d.na]+) m.*?"
    r"gear changes (?P<gears>\d+) \| time (?P<t>[\d.]+) s \(sim\) \| replans (?P<replans>\d+), planning (?P<plan>\d+) ms")
PLAN_RE = re.compile(r"\[initial\] \S+: path in (?P<ms>\d+) ms, length (?P<len>[\d.]+) m(?:.*?chose (?P<choice>[\w -]+?) \()?")


def run_gazebo(yaml_path: Path, planner: str, timeout: float, give_up: float, log_dir: Path,
               extra: list[str] | None = None, tag: str = "") -> dict:
    """Headless Gazebo run in its own GZ partition / ROS domain (``extra``: launch arguments)."""
    env = dict(os.environ, GZ_PARTITION=f"pk_eval_{os.getpid()}_{random.randrange(10**6)}",
               ROS_DOMAIN_ID=str(100 + random.randrange(100)))
    log_path = log_dir / f"{yaml_path.stem}{'_' + tag if tag else ''}.log"
    cmd = ["ros2", "launch", "parking_gz", "park.launch.py", f"scenario:={yaml_path}", f"planner:={planner}",
           "gui:=false", "rviz:=false", f"give_up:={give_up}",
           "isolate:=false",  # isolated HERE (env above)
           *(extra or [])]
    t0 = time.time()
    row: dict = {"gz_status": "TIMEOUT"}
    with log_path.open("w") as log:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env,
                                start_new_session=True)
        try:
            for line in proc.stdout:
                log.write(line)
                if (m := PLAN_RE.search(line)) is not None:
                    row.update(gz_plan_ms=int(m["ms"]), gz_plan_len=float(m["len"]), gz_choice=m["choice"] or "")
                if (m := RESULT_RE.search(line)) is not None:
                    row.update(gz_status=m["status"], gz_reason=m["reason"] or "", gz_pos_err=float(m["pos"]),
                               gz_yaw_err=float(m["yaw"]), gz_collision=m["col"] == "True",
                               gz_min_clear=float(m["clr"]), gz_rms=float(m["rms"]), gz_gears=int(m["gears"]),
                               gz_time=float(m["t"]), gz_replans=int(m["replans"]))
                    break
                if time.time() - t0 > timeout:
                    break
        finally:
            for sig, wait in ((signal.SIGINT, 5), (signal.SIGKILL, 2)):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=wait)
                    break
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    continue
    row["gz_wall_s"] = round(time.time() - t0, 1)
    return row


def run_2d(yaml_path: Path, planner_name: str) -> dict:
    """The repo's 2D pipeline (run_demo.track: Pure Pursuit on the kinematic bicycle model)."""
    repo = add_repo_to_path()
    import sys
    sys.path.insert(0, str(repo / "simulation"))
    os.environ.setdefault("MPLBACKEND", "Agg")
    from run_demo import track  # noqa: E402
    from src.environment.parking_env import ParkingEnv
    from src.metrics import metrics as M
    from src.optimization.smoothing import smooth_path
    from src.planners import PLANNERS

    import yaml
    from parking_gz.goal_select import plan_best

    env = ParkingEnv.from_yaml(yaml_path)
    cfg = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    labels = {"nose_in": ("nose-in", "tail-in"), "tail_in": ("tail-in", "nose-in")}.get(
        cfg.get("goal_kind"), ("scenario goal", "flipped goal"))
    t0 = time.perf_counter()
    best, _ = plan_best(PLANNERS[planner_name](seed=0), env.start, env.goal, env, labels,
                        cfg.get("goal_mode") == "auto", smooth_path, M)
    ms = (time.perf_counter() - t0) * 1000
    if best is None:
        return {"d2_status": "FAIL", "d2_reason": "no path", "d2_plan_ms": round(ms)}
    env.set_goal(best.goal)
    ref = best.path
    driven = track(env, ref, 0.1)
    final = driven[-1][:3]
    pos, yaw = M.final_errors(final, env.goal)
    col = any(env.is_collision(d[:3], margin=0.0) for d in driven)
    ok = not col and pos <= 0.1 and yaw <= 3.0
    return {"d2_status": "SUCCESS" if ok else "FAIL", "d2_choice": best.label,
            "d2_reason": "" if ok else ("collision" if col else "goal tolerance"),
            "d2_plan_ms": round(ms), "d2_pos_err": round(pos, 4), "d2_yaw_err": round(yaw, 3),
            "d2_min_clear": round(M.min_clearance_along(driven, env), 3), "d2_gears": M.gear_changes(driven)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--first-seed", type=int, default=1)
    ap.add_argument("--kind", choices=["parallel", "perpendicular", "angled", "mixed"], default="mixed")
    ap.add_argument("--planner", default="hybrid_astar_c2f")
    ap.add_argument("--timeout", type=float, default=180.0, help="wall seconds per Gazebo run")
    ap.add_argument("--give-up", type=float, default=15.0, help="sim seconds without a path -> FAIL")
    ap.add_argument("--out-dir", type=Path, default=Path.home() / "parking_gz_results")
    args, _ = ap.parse_known_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = args.out_dir / f"random_eval_{stamp}"
    (run_dir / "scenarios").mkdir(parents=True, exist_ok=True)
    (run_dir / "logs").mkdir(parents=True, exist_ok=True)
    rows = []
    for seed in range(args.first_seed, args.first_seed + args.n):
        kind = args.kind if args.kind != "mixed" else ("parallel", "perpendicular", "angled")[seed % 3]
        yaml_path = run_dir / "scenarios" / f"random_{kind}_{seed}.yaml"
        cfg = generate(kind, seed, yaml_path, require_feasible=False, log=lambda *_: None)
        row = {"seed": seed, "kind": kind, "difficulty": cfg["difficulty"], "gap_ratio": cfg["gap_ratio"],
               "n_obstacles": len(cfg["obstacles"]),
               "start": " ".join(map(str, cfg["start"]))}
        row.update(run_2d(yaml_path, args.planner))
        row.update(run_gazebo(yaml_path, args.planner, args.timeout, args.give_up, run_dir / "logs"))
        rows.append(row)
        print(f"[{len(rows)}/{args.n}] seed {seed:3d} {kind:13s} {cfg['difficulty']:6s} ratio {cfg['gap_ratio']:.2f} | "
              f"2D {row['d2_status']:7s} {row.get('d2_reason', ''):14s} | Gazebo {row['gz_status']:7s} "
              f"{row.get('gz_reason', ''):14s} {row.get('gz_choice', '') or '':8s} pos {row.get('gz_pos_err', math.nan):.3f} m "
              f"replans {row.get('gz_replans', '-')} ({row['gz_wall_s']} s)", flush=True)

    keys = sorted({k for r in rows for k in r}, key=lambda k: (not k[:1].isalpha(), k))
    lead = ["seed", "kind", "difficulty", "gap_ratio", "n_obstacles", "start"]
    keys = lead + [k for k in keys if k not in lead]
    csv_path = run_dir / "results.csv"
    with csv_path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    print("\nsummary (success rate)")
    for kind in sorted({r["kind"] for r in rows}):
        rs = [r for r in rows if r["kind"] == kind]
        s2 = sum(r["d2_status"] == "SUCCESS" for r in rs)
        sg = sum(r["gz_status"] == "SUCCESS" for r in rs)
        print(f"  {kind:13s} n={len(rs):3d} | 2D {s2}/{len(rs)} ({100 * s2 / len(rs):.0f} %) | "
              f"Gazebo {sg}/{len(rs)} ({100 * sg / len(rs):.0f} %)")
    s2 = sum(r["d2_status"] == "SUCCESS" for r in rows)
    sg = sum(r["gz_status"] == "SUCCESS" for r in rows)
    print(f"  {'all':13s} n={len(rows):3d} | 2D {s2}/{len(rows)} | Gazebo {sg}/{len(rows)}")
    print(f"\nCSV: {csv_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
