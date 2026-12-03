"""Matplotlib drawing of the parking environment and path animation."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path as FsPath

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.axes import Axes
from matplotlib.patches import Polygon as MplPolygon
from shapely.geometry import Polygon

from src.common.types import Path, State
from src.environment.parking_env import ParkingEnv
from src.vehicle.footprint import vehicle_polygon

FORWARD_COLOR = "tab:blue"
REVERSE_COLOR = "tab:orange"
COLLISION_COLOR = "tab:red"


def _patch(poly: Polygon, **kwargs) -> MplPolygon:
    return MplPolygon(list(poly.exterior.coords), closed=True, **kwargs)


@dataclass
class DynamicOverlay:
    """Things that change during an animation (e.g. from ``ReplanningExecutor``).

    Each entry is ``(frame, item)``; the item becomes visible / active from that frame on.
    Obstacles listed here are NOT drawn statically even if they are in ``env.obstacles``.
    """

    obstacles: list[tuple[int, Polygon]] = field(default_factory=list)
    goals: list[tuple[int, State]] = field(default_factory=list)  # first entry = initial goal
    references: list[tuple[int, Path]] = field(default_factory=list)


def _active(items: list, frame: int):
    current = None
    for f, item in items:
        if f <= frame:
            current = item
    return current


def draw_env(
    ax: Axes,
    env: ParkingEnv,
    show_start_goal: bool = True,
    skip_obstacles: set[int] | None = None,
    goal: State | None = None,
) -> None:
    """Draw bounds, slot, obstacles (except ids in ``skip_obstacles``), start and goal."""
    skip_obstacles = skip_obstacles or set()
    goal = env.goal if goal is None else goal
    x_min, y_min, x_max, y_max = env.bounds
    ax.add_patch(
        MplPolygon(
            [(x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max)],
            closed=True, fill=False, edgecolor="black", linewidth=2.0,
        )
    )
    if env.spot is not None:
        ax.add_patch(_patch(env.spot.polygon, fill=True, facecolor="#d8f5d0",
                            edgecolor="green", linestyle="--", linewidth=1.2))
    for obs in env.obstacles:
        if id(obs) not in skip_obstacles:
            ax.add_patch(_patch(obs, facecolor="0.55", edgecolor="0.2"))
    if show_start_goal:
        ax.add_patch(_patch(vehicle_polygon(env.start, env.params), fill=False,
                            edgecolor="0.4", linestyle=":", linewidth=1.2))
        ax.add_patch(_patch(vehicle_polygon(goal, env.params), fill=False,
                            edgecolor="green", linestyle="--", linewidth=1.5))
        ax.plot(*goal[:2], marker="x", color="green")
    ax.set_xlim(x_min - 1.0, x_max + 1.0)
    ax.set_ylim(y_min - 1.0, y_max + 1.0)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.3)


def draw_vehicle(ax: Axes, state: State, env: ParkingEnv, color: str = FORWARD_COLOR) -> MplPolygon:
    patch = _patch(vehicle_polygon(state, env.params), facecolor=color, alpha=0.6, edgecolor="black")
    ax.add_patch(patch)
    return patch


def animate_path(
    env: ParkingEnv,
    path: Path,
    reference: Path | None = None,
    dt: float = 0.1,
    title: str = "",
    save_path: str | FsPath | None = None,
    show: bool = True,
    overlay: DynamicOverlay | None = None,
    frame_stride: int = 1,
    figsize: tuple[float, float] = (10, 6),
    dpi: int = 100,
    view: tuple[float, float, float, float] | None = None,
) -> FuncAnimation:
    """Animate the vehicle following ``path`` (each PathPoint is one frame).

    ``reference`` (e.g. the planner output) is drawn as a dashed line under the
    driven trajectory. The vehicle turns red on a REAL collision (non-inflated
    footprint; the safety margin is a planning device).

    ``frame_stride`` > 1 draws every n-th pose (plus the last one) and plays faster by
    the same factor; with ``figsize`` / ``dpi`` it keeps README GIFs small. ``view``
    = (x_min, x_max, y_min, y_max) zooms the axes (default: the whole workspace).
    """
    fig, ax = plt.subplots(figsize=figsize)
    overlay = overlay or DynamicOverlay()
    dyn_ids = {id(poly) for _, poly in overlay.obstacles}
    initial_goal = overlay.goals[0][1] if overlay.goals else None
    draw_env(ax, env, show_start_goal=not overlay.goals, skip_obstacles=dyn_ids, goal=initial_goal)

    dyn_patches = []
    for frame, poly in overlay.obstacles:
        patch = _patch(poly, facecolor="tab:red", edgecolor="darkred", alpha=0.8, visible=False)
        ax.add_patch(patch)
        dyn_patches.append((frame, patch))
    goal_patch = None
    if overlay.goals:
        ax.add_patch(_patch(vehicle_polygon(env.start, env.params), fill=False,
                            edgecolor="0.4", linestyle=":", linewidth=1.2))
        goal_patch = _patch(vehicle_polygon(initial_goal, env.params), fill=False,
                            edgecolor="green", linestyle="--", linewidth=1.5)
        ax.add_patch(goal_patch)

    ref_line = None
    if reference and not overlay.references:
        ax.plot([p[0] for p in reference], [p[1] for p in reference], "k--", lw=1.0,
                alpha=0.6, label="reference")
    if overlay.references:
        ref_line, = ax.plot([], [], "k--", lw=1.0, alpha=0.6, label="reference (active)")

    trail, = ax.plot([], [], "-", color=FORWARD_COLOR, lw=1.5, label="driven (rear axle)")
    body = _patch(vehicle_polygon(env.start, env.params), facecolor=FORWARD_COLOR,
                  alpha=0.6, edgecolor="black")
    ax.add_patch(body)
    heading = ax.annotate("", xy=(0, 0), xytext=(0, 0),
                          arrowprops=dict(arrowstyle="->", color="black"))
    info = ax.text(0.01, 0.98, "", transform=ax.transAxes, va="top", family="monospace",
                   bbox=dict(boxstyle="round", facecolor="white", alpha=0.8))
    ax.legend(loc="upper right")
    ax.set_title(title or f"Scenario: {env.name}")
    if view is not None:
        ax.set_xlim(view[0], view[1])
        ax.set_ylim(view[2], view[3])
    fig.tight_layout()

    def update(i: int):
        for frame, patch in dyn_patches:
            patch.set_visible(i >= frame)
        if goal_patch is not None:
            g = _active(overlay.goals, i)
            goal_patch.set_xy(list(vehicle_polygon(g, env.params).exterior.coords))
        if ref_line is not None:
            ref = _active(overlay.references, i)
            if ref:
                ref_line.set_data([p[0] for p in ref], [p[1] for p in ref])
        x, y, yaw, direction = path[i]
        state = (x, y, yaw)
        trail.set_data([p[0] for p in path[: i + 1]], [p[1] for p in path[: i + 1]])
        collided = env.is_collision(state, margin=0.0)
        color = COLLISION_COLOR if collided else (FORWARD_COLOR if direction >= 0 else REVERSE_COLOR)
        body.set_xy(list(vehicle_polygon(state, env.params).exterior.coords))
        body.set_facecolor(color)
        heading.xy = (x + 1.5 * math.cos(yaw), y + 1.5 * math.sin(yaw))
        heading.set_position((x, y))
        info.set_text(
            f"t = {i * dt:5.1f} s   dir = {'FWD' if direction >= 0 else 'REV'}\n"
            f"x = {x:6.2f}  y = {y:6.2f}  yaw = {math.degrees(yaw):7.1f} deg\n"
            f"clearance = {env.min_clearance(state):5.2f} m"
            + ("   COLLISION!" if collided else "")
        )
        return body, trail, heading, info

    stride = max(1, int(frame_stride))
    frames = list(range(0, len(path), stride))
    if frames[-1] != len(path) - 1:
        frames.append(len(path) - 1)
    anim = FuncAnimation(fig, update, frames=frames, interval=max(1, int(dt * 1000)),
                         blit=False, repeat=False)

    if save_path is not None:
        save_path = FsPath(save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        anim.save(save_path, writer=PillowWriter(fps=max(1, int(round(1.0 / dt)))), dpi=dpi)
        print(f"Animation saved to {save_path}")
    if show:
        plt.show()
    else:
        plt.close(fig)
    return anim
