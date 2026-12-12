"""Hybrid A* search animation (2D scenario): the explored tree grows, then the chosen path appears.

    ros2 run parking_gz search_animation perpendicular_medium out.mp4

The planner's nodes are recorded by wrapping ``hybrid_astar._Node`` during one ``plan`` call, so
the planner itself is unchanged. The search runs from the goal (``search_from_goal``), so a search
edge of direction d is driven as -d in the final path; the tree is coloured by the driven direction.
Parallel 2D scenarios are solved in ~30-70 expansions (tiny tree); perpendicular ones show more.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Polygon as MplPolygon  # noqa: E402

from parking_gz.common import add_repo_to_path  # noqa: E402

FWD, REV, GOAL, EGO = "#00a884", "#f47230", "#e0b000", "#d23c3c"  # as in the videos
INK, MUTED = "#1f2430", "#5b6170"
FPS, W, H = 30, 1280, 720


def record_search(scenario: str):
    add_repo_to_path()
    import src.planners.hybrid_astar as ha
    from src.environment.parking_env import ParkingEnv

    env = ParkingEnv.from_scenario(scenario)
    recorded = []
    orig = ha._Node

    def rec(*a, **k):  # heuristic probe nodes have no samples: skipped
        node = orig(*a, **k)
        if node.samples or not recorded:
            recorded.append(node)
        return node

    ha._Node = rec
    try:
        planner = ha.HybridAStarPlanner(ha.HybridAStarConfig())
        path = planner.plan(env.start, env.goal, env)
    finally:
        ha._Node = orig
    if path is None:
        raise SystemExit(f"no path: {planner.last_stats}")
    return env, recorded, path, planner.last_stats


def animate(scenario: str, out: Path, size: tuple[int, int] = (W, H)) -> int:
    W, H = size  # noqa: N806
    env, recorded, path, stats = record_search(scenario)
    from src.vehicle.footprint import vehicle_polygon

    segs, cols = [], []
    for n in recorded[1:]:
        p = recorded[n.parent].pose
        segs.append([p[:2]] + [s[:2] for s in n.samples])
        cols.append(REV if n.direction > 0 else FWD)
    dirs = [q[3] for q in path]
    gears = sum(a != b for a, b in zip(dirs, dirs[1:]))
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))

    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0.02, 0.10, 0.96, 0.78])
    x0, y0, x1, y1 = env.bounds
    allp = np.array([p for s in segs for p in s] + [q[:2] for q in path])  # zoom to the action
    lo = np.maximum(allp.min(0) - 3.0, (x0 - 0.5, y0 - 0.5))
    hi = np.minimum(allp.max(0) + 3.0, (x1 + 0.5, y1 + 0.5))
    cx, cy = (lo + hi) / 2
    aspect = (0.96 * W) / (0.78 * H)
    half_w = max((hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2 * aspect)
    ax.set_xlim(cx - half_w, cx + half_w)
    ax.set_ylim(cy - half_w / aspect, cy + half_w / aspect)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(MplPolygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], fill=False, edgecolor=MUTED, lw=1.5))
    for o in env.obstacles:
        ax.add_patch(MplPolygon(list(o.exterior.coords), facecolor="#9aa0ab", edgecolor=MUTED, lw=0.8))

    def outline(state, **kw):
        return ax.add_patch(MplPolygon(list(vehicle_polygon(state, env.params).exterior.coords), **kw))

    outline(env.goal, fill=False, edgecolor=GOAL, lw=2.0, ls="--")
    outline(env.start, facecolor=EGO, edgecolor="#7a1c1c", lw=1.0, alpha=0.85)
    tree = LineCollection([], linewidths=0.7, alpha=0.55)
    ax.add_collection(tree)

    fig.text(0.02, 0.95, "Hybrid A* araması", fontsize=22, weight="bold", color=INK, va="center")
    counter = fig.text(0.98, 0.95, "", fontsize=16, color=MUTED, ha="right", va="center")
    caption = fig.text(0.5, 0.05, "", fontsize=15, color=INK, ha="center", va="center")
    for x, sym, c, label in ((0.02, "—", FWD, "ileri"), (0.09, "—", REV, "geri"),
                             (0.16, "- -", GOAL, "hedef park yeri"), (0.30, "■", EGO, "araç (başlangıç)")):
        fig.text(x, 0.90, sym, color=c, fontsize=16, weight="bold", va="center")
        fig.text(x + 0.025, 0.90, label, color=MUTED, fontsize=13, va="center")

    out.parent.mkdir(parents=True, exist_ok=True)
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))

    def emit(k=1):
        fig.canvas.draw()
        frame = cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba())[:, :, :3], cv2.COLOR_RGB2BGR)
        for _ in range(k):
            vw.write(frame)

    caption.set_text("Arama park yerinden başlar ve araca doğru, aracın yapabileceği küçük hareketlerle genişler")
    emit(FPS * 2)
    n, steps = len(segs), FPS * 7
    for i in range(1, steps + 1):
        k = int(n * (i / steps) ** 1.6)  # slow start so the first moves are visible
        tree.set_segments(segs[:k])
        tree.set_color(cols[:k])
        counter.set_text(f"denenen hareket: {k}")
        if i == steps // 3:
            caption.set_text("Her adımda: ileri ya da geri × sol, düz, sağ direksiyon; çarpan hareketler elenir")
        if i == 2 * steps // 3:
            caption.set_text("Ara sıra, hedefe tek bir eğriyle (Reeds–Shepp) bağlanmayı dener")
        emit()
    tree.set_alpha(0.25)
    caption.set_text(f"En düşük maliyetli yol: {length:.1f} m, {gears} vites değişimi · "
                     f"gerçek süre {stats.time_ms:.0f} ms")
    pts = np.array([q[:2] for q in path])
    runs, cur = [], [0]
    for j in range(1, len(path)):
        if path[j][3] != path[cur[0]][3] and len(cur) > 1:
            runs.append(cur)
            cur = [j - 1]
        cur.append(j)
    runs.append(cur)
    for r in runs:
        ax.plot(pts[r, 0], pts[r, 1], color=FWD if path[r[-1]][3] > 0 else REV, lw=3.2, solid_capstyle="round")
    emit(FPS)
    tree.set_alpha(0.12)
    idx = list(range(0, len(path), max(1, len(path) // 7)))[1:] + [len(path) - 1]
    for m, j in enumerate(idx):
        c = FWD if path[j][3] > 0 else REV
        outline(path[j][:3], facecolor=matplotlib.colors.to_rgba(c, 0.10 + 0.25 * m / max(1, len(idx) - 1)),
                edgecolor=c, lw=1.2)
        emit(FPS // 3)
    emit(FPS * 4)
    vw.release()
    print(f"{n} search moves, {stats.expansions} expansions, {stats.time_ms:.0f} ms -> {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", help="2D scenario name, e.g. perpendicular_medium")
    ap.add_argument("out", type=Path)
    ap.add_argument("--size", default=f"{W}x{H}", help="WxH in pixels (presentation video: 1280x1282)")
    args, _ = ap.parse_known_args(argv)
    w, h = (int(v) for v in args.size.lower().split("x"))
    return animate(args.scenario, args.out, (w, h))


if __name__ == "__main__":
    raise SystemExit(main())
