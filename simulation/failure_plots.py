"""Figures for the failure analysis, rendered from the CSV files only.

    python simulation/failure_analysis.py plot     # re-render every figure, no re-running

Style follows the project's chart rules: one hue for the measured series, the
status "critical" red + an x marker (never colour alone) for failures, recessive
grid/axes, no dual axes.
"""

from __future__ import annotations

import math
from pathlib import Path as FsPath

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

INK = "#191919"
INK_2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SERIES = "#257de0"  # categorical slot 1 (blue)
FAIL = "#dc3c3d"  # status critical
NEUTRAL = "#9c9c9c"

PLANNER_NAMES = {"hybrid_astar": "Hybrid A*", "rrt_star": "RRT*", "reeds_shepp": "tek RS eğrisi"}

STYLE = {
    "figure.facecolor": "white", "axes.facecolor": "white",
    "axes.edgecolor": AXIS, "axes.labelcolor": INK_2, "axes.titlecolor": INK,
    "xtick.color": INK_2, "ytick.color": INK_2, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.grid": True, "axes.spines.top": False, "axes.spines.right": False,
    "font.size": 10, "legend.frameon": False, "legend.labelcolor": INK,
}

# outcome classes of the obstacle map: (label, colour, marker, size)
OUTCOMES = {
    "no_effect": ("Etkisiz (yol serbest kaldı)", NEUTRAL, ".", 30),
    "replanned_ok": ("Yeniden planlandı, park etti", SERIES, "o", 34),
    "failed": ("Planlayıcı yol bulamadı", FAIL, "x", 44),
    "goal_blocked": ("Hedef bloke (görev imkânsız)", INK_2, "s", 22),
    "on_vehicle": ("Geçersiz: engel aracın üzerinde", INK, "^", 26),
}


def pretty(planner: str) -> str:
    return PLANNER_NAMES.get(planner, planner)


def save_fig(fig, out: FsPath) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"  -> {out}")


def sweep_figure(
    df: pd.DataFrame,
    x: str,
    xlabel: str,
    title: str,
    panels: list[tuple[str, str]],
    vline: tuple[float, str] | None = None,
    margin: float = 0.0,
):
    """Stacked panels sharing x. Panel 1 is the gear-change count; failures are drawn
    there (and only there) as red x on a labelled 'no path' band below zero."""
    with plt.rc_context(STYLE):
        fig, axes = plt.subplots(len(panels), 1, figsize=(8, 2.9 * len(panels)), sharex=True,
                                 gridspec_kw={"hspace": 0.12})
        axes = np.atleast_1d(axes)
        ok, bad = df[df.success], df[~df.success]
        for ax, (col, ylabel) in zip(axes, panels):
            ax.plot(ok[x], ok[col], color=SERIES, lw=2, marker="o", ms=5, label="yol bulundu")
            ax.set_ylabel(ylabel)
            if vline is not None:
                ax.axvline(vline[0], color=INK_2, lw=1, ls="--", zorder=1)
            if "clearance" in col:
                ax.set_ylim(bottom=0.0)  # distances: keep the zero baseline honest
                if margin:
                    ax.axhline(margin, color=FAIL, lw=1, ls=":")
                    ax.annotate(f"güvenlik payı {margin:g} m", xy=(1.0, margin),
                                xycoords=("axes fraction", "data"), xytext=(-4, 3),
                                textcoords="offset points", ha="right", va="bottom",
                                fontsize=9, color=INK_2)
        top = axes[0]
        top.yaxis.get_major_locator().set_params(integer=True)
        if len(bad):
            y_fail = -1.2
            top.scatter(bad[x], np.full(len(bad), y_fail), marker="x", s=60, linewidths=2,
                        color=FAIL, zorder=3, label="yol bulunamadı")
            top.axhline(-0.6, color=AXIS, lw=0.8)
            reasons = ", ".join(sorted(set(bad.failure_reason.astype(str))))
            top.annotate(f"yol yok ({reasons})", xy=(bad[x].mean(), -0.6), xytext=(0, 3),
                         textcoords="offset points", ha="center", va="bottom",
                         fontsize=9, color=INK_2)
        lo, hi = top.get_ylim()
        top.set_ylim(min(lo, -1.8) if len(bad) else lo, hi + 0.25 * (hi - max(lo, 0)) + 0.5)
        top.set_yticks([t for t in top.get_yticks() if 0 <= t <= hi])
        if vline is not None:
            top.annotate(vline[1], xy=(vline[0], 1.0), xycoords=("data", "axes fraction"),
                         xytext=(-5, -4), textcoords="offset points", ha="right", va="top",
                         fontsize=9, color=INK_2)
        top.set_title(title, loc="left")
        top.legend(loc="upper right")
        axes[-1].set_xlabel(xlabel)
        return fig


def gap_sweep_figure(df: pd.DataFrame, bound_ratio: float):
    planner = pretty(df.planner.iloc[0])
    margin = float(df.get("safety_margin_m", pd.Series([0.0])).iloc[0] or 0.0)
    title = f"Paralel park: boşluk oranına göre {planner}"
    if margin:
        title += f" (güvenlik payı {margin:g} m)"
    return sweep_figure(
        df, "gap_ratio", "Boşluk uzunluğu / araç boyu", title,
        [("gear_changes", "Vites değişimi"), ("min_clearance_m", "Min. engel mesafesi [m]")],
        (bound_ratio, f"tek yay alt sınırı ≈ {bound_ratio:.2f}"), margin,
    )


def aisle_sweep_figure(df: pd.DataFrame):
    planner = pretty(df.planner.iloc[0])
    margin = float(df.get("safety_margin_m", pd.Series([0.0])).iloc[0] or 0.0)
    title = f"Dik park (park yeri = {df.stall_ratio.iloc[0]:g} × araç eni): koridora göre {planner}"
    if margin:
        title += f", güvenlik payı {margin:g} m"
    df = df.assign(planning_time_s=df.planning_time_ms / 1000.0)
    return sweep_figure(
        df, "aisle_width_m", "Koridor genişliği [m]", title,
        [("gear_changes", "Vites değişimi"), ("planning_time_s", "Planlama süresi [s]"),
         ("min_clearance_m", "Min. engel mesafesi [m]")], None, margin,
    )


def obstacle_map_figure(df: pd.DataFrame, env, initial_path, draw_env):
    planner = pretty(df.planner.iloc[0])
    size, t = df.size_m.iloc[0], df.event_time_s.iloc[0]
    with plt.rc_context(STYLE):
        fig, ax = plt.subplots(figsize=(10, 4.8))
        draw_env(ax, env)
        ax.plot([p[0] for p in initial_path], [p[1] for p in initial_path], color=INK, lw=1.2,
                label="İlk plan (arka aks)")
        for key, (label, color, marker, s) in OUTCOMES.items():
            sub = df[df.outcome == key]
            if len(sub):
                ax.scatter(sub.x, sub.y, marker=marker, s=s, color=color,
                           linewidths=1.8 if marker == "x" else None, zorder=3,
                           label=f"{label} ({len(sub)})")
        pad = math.ceil(size)
        ax.set_xlim(df.x.min() - pad, df.x.max() + pad)
        ax.set_ylim(env.bounds[1] - 0.5, env.bounds[3] + 0.5)
        ax.set_title(f"{df.scenario.iloc[0]}: {t:g} s sürüşten sonra beliren {size:g}×{size:g} m "
                     f"engelin merkezine göre sonuç ({planner})", loc="left")
        ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0))
        return fig
