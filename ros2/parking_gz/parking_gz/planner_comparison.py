"""Hybrid A* vs RRT* on the same 2D cell (scenario + seed = run_experiments' random start): both
search trees grow side by side, then the found paths and their numbers.

    ros2 run parking_gz planner_comparison perpendicular_medium 0 karsilastirma.mp4
    ros2 run parking_gz planner_comparison parallel_hard 0 basarisizlik.mp4 \\
        --caption "Dar boşluk: rastgele örnekler park yerine nadiren düşer"

The planners are the experiments' ones (``PLANNERS[name](seed=seed)``) and are not modified: their
node constructors are wrapped during one ``plan`` call to record the trees. Both trees grow from the
goal (``search_from_goal``); edges are coloured by the direction they are driven in the final path.
RRT* rewiring is not replayed: an edge is drawn as it was when its node was added.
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

FWD, REV, GOAL, EGO = "#00a884", "#f47230", "#e0b000", "#d23c3c"
INK, MUTED, OK_C, FAIL_C = "#1f2430", "#5b6170", "#1e7a46", "#c0392b"
FPS = 30
NAMES = {"hybrid_astar_c2f": "Hybrid A*", "rrt_star": "RRT*"}


def _split_by_dir(pts):
    """(x, y, yaw, dir) samples -> [(segment xy, dir)] pieces of constant direction."""
    out, cur = [], [pts[0]]
    for p in pts[1:]:
        if p[3] != cur[-1][3] and len(cur) > 1:
            out.append(([q[:2] for q in cur], cur[-1][3]))
            cur = [cur[-1]]
        cur.append(p)
    if len(cur) > 1:
        out.append(([q[:2] for q in cur], cur[-1][3]))
    return out


def record_hybrid(planner, start, goal, env):
    """Edges of every Hybrid A* search run (coarse and fine stage), in creation order."""
    import src.planners.hybrid_astar as ha

    edges, stage = [], {"nodes": None}
    orig_node, orig_search = ha._Node, ha.HybridAStarPlanner._search

    def search(self, *a, **k):
        stage["nodes"] = []  # a new search: its own node list
        return orig_search(self, *a, **k)

    def node(*a, **k):
        n = orig_node(*a, **k)
        nodes = stage["nodes"]
        if nodes is not None and (n.samples or not nodes):
            nodes.append(n)
            if n.samples:
                p = nodes[n.parent].pose
                pts = [(*p[:3], n.direction)] + [(*s[:3], n.direction) for s in n.samples]
                edges.append(pts)
        return n

    ha._Node, ha.HybridAStarPlanner._search = node, search
    try:
        path = planner.plan(start, goal, env)
    finally:
        ha._Node, ha.HybridAStarPlanner._search = orig_node, orig_search
    return path, edges


def record_rrt(planner, start, goal, env):
    import src.planners.rrt_star as rs

    edges = []
    orig = rs._Node

    def node(*a, **k):
        n = orig(*a, **k)
        if n.parent >= 0 and len(n.edge) > 1:
            edges.append([tuple(q) for q in n.edge])
        return n

    rs._Node = node
    try:
        path = planner.plan(start, goal, env)
    finally:
        rs._Node = orig
    return path, edges


def compare(scenario: str, seed: int, out: Path, size, caption: str, title: str) -> int:
    add_repo_to_path()
    from src.environment.parking_env import ParkingEnv
    from src.environment.scenario_builder import random_start
    from src.planners import PLANNERS
    from src.vehicle.footprint import vehicle_polygon

    env = ParkingEnv.from_scenario(scenario)
    start = random_start(env, np.random.default_rng(seed))
    results = []
    for name, rec in (("hybrid_astar_c2f", record_hybrid), ("rrt_star", record_rrt)):
        planner = PLANNERS[name](seed=seed)
        path, edges = rec(planner, start, env.goal, env)
        # search from the goal: a tree edge driven as -direction in the final path
        pieces = [(xy, -d) for e in edges for xy, d in _split_by_dir(e)]
        results.append((name, path, pieces, planner.last_stats))
        print(f"{name}: {'OK' if path else 'FAIL'} {len(edges)} tree edges, {planner.last_stats}")

    W, H = size
    stacked = H > 0.8 * W
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    if stacked:
        rects = [[0.03, 0.53, 0.94, 0.33], [0.03, 0.10, 0.94, 0.33]]
    else:
        rects = [[0.01, 0.20, 0.485, 0.60], [0.505, 0.20, 0.485, 0.60]]
    allp = np.array([p for _, path, pieces, _ in results for xy, _ in pieces for p in xy]
                    + [start[:2], env.goal[:2]])
    x0, y0, x1, y1 = env.bounds
    lo = np.maximum(np.percentile(allp, 1, axis=0) - 3.0, (x0 - 0.5, y0 - 0.5))
    hi = np.minimum(np.percentile(allp, 99, axis=0) + 3.0, (x1 + 0.5, y1 + 0.5))
    for s in (start, env.goal):  # both cars fully in view
        fp = np.array(vehicle_polygon(s, env.params).exterior.coords)
        lo = np.minimum(lo, fp.min(0) - 2.5)
        hi = np.maximum(hi, fp.max(0) + 2.5)

    axes, trees, infos = [], [], []
    for (name, path, pieces, stats), r in zip(results, rects):
        ax = fig.add_axes(r)
        aspect = (r[2] * W) / (r[3] * H)
        cx, cy = (lo + hi) / 2
        half_w = max((hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2 * aspect)
        ax.set_xlim(cx - half_w, cx + half_w)
        ax.set_ylim(cy - half_w / aspect, cy + half_w / aspect)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color("#d5d8de")
        ax.add_patch(MplPolygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], fill=False, edgecolor=MUTED, lw=1.2))
        for o in env.obstacles:
            ax.add_patch(MplPolygon(list(o.exterior.coords), facecolor="#9aa0ab", edgecolor=MUTED, lw=0.8))
        ax.add_patch(MplPolygon(list(vehicle_polygon(env.goal, env.params).exterior.coords), fill=False,
                                edgecolor=GOAL, lw=2.0, ls="--", zorder=5))
        ax.add_patch(MplPolygon(list(vehicle_polygon(start, env.params).exterior.coords), facecolor=EGO,
                                edgecolor="#7a1c1c", lw=1.0, alpha=0.85, zorder=4))
        tree = LineCollection([], linewidths=0.6, alpha=0.5)
        ax.add_collection(tree)
        ax.set_title(NAMES[name], fontsize=18, weight="bold", color=INK, loc="left")
        info = ax.text(1.0, 1.02, "", transform=ax.transAxes, ha="right", va="bottom", fontsize=13, color=MUTED)
        axes.append(ax)
        trees.append(tree)
        infos.append(info)

    fig.text(0.02 if not stacked else 0.03, 0.95, title, fontsize=22, weight="bold", color=INK, va="center")
    for x, sym, c, label in ((0.02, "—", FWD, "ileri"), (0.09, "—", REV, "geri"),
                             (0.16, "- -", GOAL, "hedef park yeri"), (0.30, "■", EGO, "araç (başlangıç)")):
        xx = x if not stacked else x + 0.01
        fig.text(xx, 0.905, sym, color=c, fontsize=16, weight="bold", va="center")
        fig.text(xx + 0.025, 0.905, label, color=MUTED, fontsize=13, va="center")
    fig.text(0.5, 0.05, caption.replace("|", "\n"), fontsize=15, color=INK, ha="center", va="center",
             linespacing=1.5)

    out.parent.mkdir(parents=True, exist_ok=True)
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))

    def emit(k=1):
        fig.canvas.draw()
        frame = cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba())[:, :, :3], cv2.COLOR_RGB2BGR)
        for _ in range(k):
            vw.write(frame)

    emit(FPS)
    steps = FPS * 7
    for i in range(1, steps + 1):
        for (name, path, pieces, stats), tree, info in zip(results, trees, infos):
            k = int(len(pieces) * (i / steps) ** 1.4)
            tree.set_segments([xy for xy, _ in pieces[:k]])
            tree.set_color([FWD if d > 0 else REV for _, d in pieces[:k]])
            info.set_text(f"ağaçtaki kenar: {k}")
        emit()

    for (name, path, pieces, stats), ax, tree, info in zip(results, axes, trees, infos):
        tree.set_alpha(0.18)
        if path:
            dirs = [q[3] for q in path]
            gears = sum(a != b for a, b in zip(dirs, dirs[1:]))
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
            for xy, d in _split_by_dir(path):
                xy = np.array(xy)
                ax.plot(xy[:, 0], xy[:, 1], color=FWD if d > 0 else REV, lw=3.2, solid_capstyle="round", zorder=6)
            ax.add_patch(MplPolygon(list(vehicle_polygon(env.goal, env.params).exterior.coords),
                                    facecolor=matplotlib.colors.to_rgba(FWD if path[-1][3] > 0 else REV, 0.35),
                                    edgecolor=FWD if path[-1][3] > 0 else REV, lw=1.5, zorder=6))
            info.set_text(f"✓ {length:.1f} m · {gears} vites değişimi · {stats.time_ms:.0f} ms")
            info.set_color(OK_C)
        else:
            info.set_text(f"✗ yol bulunamadı · {stats.expansions} deneme · {stats.time_ms:.0f} ms")
            info.set_color(FAIL_C)
    emit(FPS * 5)
    vw.release()
    print(f"-> {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario")
    ap.add_argument("seed", type=int)
    ap.add_argument("out", type=Path)
    ap.add_argument("--size", default="1280x720", help="WxH (presentation video: 1280x1282 -> stacked panels)")
    ap.add_argument("--title", default="Aynı park, iki planlayıcı")
    ap.add_argument("--caption", help="bottom text; '|' breaks the line", default="Hybrid A* hedefe yönelerek düzenli genişler; RRT* alanı rastgele örnekler")
    args, _ = ap.parse_known_args(argv)
    w, h = (int(v) for v in args.size.lower().split("x"))
    return compare(args.scenario, args.seed, args.out, (w, h), args.caption, args.title)


if __name__ == "__main__":
    raise SystemExit(main())
