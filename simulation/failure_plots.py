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

PLANNER_NAMES = {"hybrid_astar": "Hybrid A*", "hybrid_astar_c2f": "Hybrid A* (kaba→ince)",
                 "rrt_star": "RRT*", "reeds_shepp": "tek RS eğrisi"}
# colour follows the planner (fixed categorical slots 1-3), never its rank in a figure
PLANNER_COLORS = {"hybrid_astar_c2f": "#257de0", "rrt_star": "#f47230", "hybrid_astar": "#00b894"}
PLANNER_MARKERS = {"hybrid_astar_c2f": "o", "rrt_star": "s", "hybrid_astar": "D"}
# drawing order + sizes: the two Hybrid A* variants often coincide, so the fine one is
# drawn first and larger and the coarse-to-fine one stays visible on top of it
PLANNER_DRAW = {"hybrid_astar": (9, 4.5), "rrt_star": (6, 2), "hybrid_astar_c2f": (5, 2)}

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
    "start_in_margin": ("Engel aracın güvenlik payı içinde", INK_2, "v", 26),
}


def pretty(planner: str) -> str:
    return PLANNER_NAMES.get(planner, planner)


def save_fig(fig, out: FsPath) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"  -> {out}")


def seed_median(df: pd.DataFrame, x: str) -> pd.DataFrame:
    """One row per sweep point. With several seeds: success if ANY seed found a path,
    numeric columns are medians over the successful seeds, plus ``plan_rate`` /
    ``park_rate`` [%] over all seeds. Single-seed frames are returned unchanged."""
    if "seed" not in df.columns or df.seed.nunique() <= 1:
        return df
    rows = []
    for xv, g in df.groupby(x, sort=True):
        ok = g[g.success]
        numeric = [c for c in g.columns if pd.api.types.is_numeric_dtype(g[c])
                   and not pd.api.types.is_bool_dtype(g[c]) and c not in ("success", "parked")]
        row = {c: g[c].iloc[0] for c in g.columns if c not in numeric}
        row.update({c: ok[c].median() if len(ok) else np.nan for c in numeric})
        row[x] = xv
        row["success"] = len(ok) > 0
        row["failure_reason"] = "" if len(ok) else g.failure_reason.astype(str).mode().iloc[0]
        row["plan_rate"] = 100.0 * g.success.mean()
        if "parked" in g.columns:
            row["park_rate"] = 100.0 * (g.parked == True).mean()  # noqa: E712 (NaN-safe)
            row["parked"] = (g.parked == True).any()  # noqa: E712
        rows.append(row)
    return pd.DataFrame(rows)


def n_seeds(df: pd.DataFrame) -> int:
    return int(df.seed.nunique()) if "seed" in df.columns else 1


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
        if "parked" in df.columns:  # closed loop: planned, but Pure Pursuit did not park
            miss = ok[ok.parked != True]  # noqa: E712
            if len(miss):
                top.scatter(miss[x], miss["gear_changes"], marker="o", s=90, facecolors="none",
                            edgecolors=FAIL, linewidths=2, zorder=4, label="takipte park edemedi")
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


def _margin(df: pd.DataFrame) -> float:
    return float(df.get("safety_margin_m", pd.Series([0.0])).fillna(0.0).max())


def _seed_note(df: pd.DataFrame) -> str:
    n = n_seeds(df)
    return f", {n} seed medyanı" if n > 1 else ""


def gap_sweep_figure(df: pd.DataFrame, bound_ratio: float):
    note, margin = _seed_note(df), _margin(df)
    df = seed_median(df, "gap_ratio")
    planner = pretty(df.planner.iloc[0])
    title = f"Paralel park: boşluk oranına göre {planner}"
    if margin:
        title += f" (güvenlik payı {margin:g} m{note})"
    return sweep_figure(
        df, "gap_ratio", "Boşluk uzunluğu / araç boyu", title,
        [("gear_changes", "Vites değişimi"), ("min_clearance_m", "Min. engel mesafesi [m]")],
        (bound_ratio, f"tek yay alt sınırı ≈ {bound_ratio:.2f}"), margin,
    )


def aisle_sweep_figure(df: pd.DataFrame):
    note, margin = _seed_note(df), _margin(df)
    df = seed_median(df, "aisle_width_m")
    planner = pretty(df.planner.iloc[0])
    title = f"Dik park (park yeri = {df.stall_ratio.iloc[0]:g} × araç eni): koridora göre {planner}"
    if margin:
        title += f", güvenlik payı {margin:g} m{note}"
    df = df.assign(planning_time_s=df.planning_time_ms / 1000.0)
    return sweep_figure(
        df, "aisle_width_m", "Koridor genişliği [m]", title,
        [("gear_changes", "Vites değişimi"), ("planning_time_s", "Planlama süresi [s]"),
         ("min_clearance_m", "Min. engel mesafesi [m]")], None, margin,
    )


def planner_compare_figure(df: pd.DataFrame, x: str, xlabel: str,
                           vline: tuple[float, str] | None = None):
    """Closed-loop comparison of planners on one sweep: % of seeds with a path (top)
    and % that actually parked with Pure Pursuit (bottom). One colour per planner."""
    with plt.rc_context(STYLE):
        fig, axes = plt.subplots(2, 1, figsize=(8, 5.6), sharex=True, gridspec_kw={"hspace": 0.12})
        handles = {}
        for planner in [p for p in PLANNER_DRAW if p in set(df.planner)]:
            g = df[df.planner == planner].groupby(x, sort=True)
            n = int(df[df.planner == planner].seed.nunique()) if "seed" in df.columns else 1
            label = f"{pretty(planner)} ({n} seed)" if n > 1 else pretty(planner)
            ms, lw = PLANNER_DRAW[planner]
            style = dict(color=PLANNER_COLORS[planner], marker=PLANNER_MARKERS[planner], lw=lw, ms=ms)
            (handles[planner],) = axes[0].plot(g.success.mean().index, 100.0 * g.success.mean().values,
                                               label=label, **style)
            parked = g.parked.apply(lambda s: (s == True).mean())  # noqa: E712
            axes[1].plot(parked.index, 100.0 * parked.values, label=label, **style)
        for ax, ylabel in zip(axes, ("Yol bulundu [%]", "Park etti (kapalı döngü) [%]")):
            ax.set_ylim(-5, 105)
            ax.set_ylabel(ylabel)
            if vline is not None:
                ax.axvline(vline[0], color=INK_2, lw=1, ls="--", zorder=1)
        if vline is not None:
            axes[0].annotate(vline[1], xy=(vline[0], 0.02), xycoords=("data", "axes fraction"),
                             xytext=(-5, 2), textcoords="offset points", ha="right", va="bottom",
                             fontsize=9, color=INK_2)
        kind = "Paralel park" if x == "gap_ratio" else "Dik park"
        axes[0].set_title(f"{kind}: planlayıcı karşılaştırması (güvenlik payı 0.1 m)", loc="left")
        order = [p for p in PLANNER_COLORS if p in handles]  # legend in the fixed slot order
        axes[0].legend([handles[p] for p in order], [handles[p].get_label() for p in order],
                       loc="lower right")
        axes[-1].set_xlabel(xlabel)
        return fig


def obstacle_map_figure(df: pd.DataFrame, env, initial_path, draw_env):
    planner = pretty(df.planner.iloc[0])
    size, t = df.size_m.iloc[0], df.event_time_s.iloc[0]
    track = ", Pure Pursuit" if str(df.get("tracking", pd.Series([""])).iloc[0]) == "Pure Pursuit" else ""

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
                     f"engelin merkezine göre sonuç ({planner}{track})", loc="left")
        ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0))
        return fig
