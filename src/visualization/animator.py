"""Matplotlib drawing of the parking environment and path animation."""

from __future__ import annotations

import math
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


def draw_env(ax: Axes, env: ParkingEnv, show_start_goal: bool = True) -> None:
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
        ax.add_patch(_patch(obs, facecolor="0.55", edgecolor="0.2"))
    if show_start_goal:
        ax.add_patch(_patch(vehicle_polygon(env.start, env.params), fill=False,
                            edgecolor="0.4", linestyle=":", linewidth=1.2))
        ax.add_patch(_patch(vehicle_polygon(env.goal, env.params), fill=False,
                            edgecolor="green", linestyle="--", linewidth=1.5))
        ax.plot(*env.goal[:2], marker="x", color="green")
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
) -> FuncAnimation:
    """Animate the vehicle following ``path`` (each PathPoint is one frame).

    ``reference`` (e.g. the planner output) is drawn as a dashed line under the
    driven trajectory. The vehicle turns red on collision.
    """
    fig, ax = plt.subplots(figsize=(10, 6))
    draw_env(ax, env)
    if reference:
        ax.plot([p[0] for p in reference], [p[1] for p in reference], "k--", lw=1.0,
                alpha=0.6, label="reference")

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

    xs: list[float] = []
    ys: list[float] = []

    def update(i: int):
        x, y, yaw, direction = path[i]
        state = (x, y, yaw)
        xs.append(x)
        ys.append(y)
        trail.set_data(xs, ys)
        collided = env.is_collision(state)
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

    def init():
        xs.clear()
        ys.clear()
        return body, trail, heading, info

    anim = FuncAnimation(fig, update, frames=len(path), init_func=init,
                         interval=max(1, int(dt * 1000)), blit=False, repeat=False)

    if save_path is not None:
        save_path = FsPath(save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        anim.save(save_path, writer=PillowWriter(fps=max(1, int(round(1.0 / dt)))))
        print(f"Animation saved to {save_path}")
    if show:
        plt.show()
    else:
        plt.close(fig)
    return anim
