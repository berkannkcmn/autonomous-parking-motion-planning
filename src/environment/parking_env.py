"""2D parking environment loaded from a YAML scenario file.

YAML schema (yaw values are in DEGREES in the file, radians everywhere in code)::

    name: parallel_easy
    type: parallel | perpendicular
    difficulty: easy | medium | hard
    bounds: [x_min, y_min, x_max, y_max]   # outside of bounds counts as obstacle (walls/curb)
    spot: {center: [x, y], yaw: deg, length: m, width: m}   # target slot (drawing/metrics)
    obstacles:
      - {type: car, center: [x, y, yaw_deg]}               # optional: length, width
      - {type: polygon, points: [[x, y], ...]}
    start: [x, y, yaw_deg]                                  # rear axle pose
    goal:  [x, y, yaw_deg]                                  # rear axle pose
    safety_margin: 0.0                                      # footprint inflation [m]
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path as FsPath

import numpy as np
import shapely
import yaml
from shapely.geometry import Polygon, box
from shapely.ops import unary_union
from shapely.prepared import prep

from src.common.types import Path, State
from src.common.utils import SCENARIO_DIR
from src.vehicle.footprint import rectangle, vehicle_polygon
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class ParkingSpot:
    center: tuple[float, float]
    yaw: float  # [rad]
    length: float  # along yaw [m]
    width: float  # [m]

    @property
    def polygon(self) -> Polygon:
        return rectangle(self.center[0], self.center[1], self.yaw, self.length, self.width)


def _pose_from_yaml(values: list[float]) -> State:
    x, y, yaw_deg = values
    return (float(x), float(y), math.radians(float(yaw_deg)))


class ParkingEnv:
    """Static obstacles + workspace bounds with footprint-based collision checking."""

    def __init__(
        self,
        bounds: tuple[float, float, float, float],
        obstacles: list[Polygon],
        start: State,
        goal: State,
        spot: ParkingSpot | None = None,
        name: str = "unnamed",
        scenario_type: str = "",
        difficulty: str = "",
        safety_margin: float = 0.0,
        params: VehicleParams = DEFAULT_PARAMS,
    ) -> None:
        self.bounds = bounds
        self.obstacles: list[Polygon] = list(obstacles)
        self.start = start
        self.goal = goal
        self.spot = spot
        self.name = name
        self.scenario_type = scenario_type
        self.difficulty = difficulty
        self.safety_margin = safety_margin
        self.params = params
        self._workspace = box(*bounds)
        self._rebuild()

    # ------------------------------------------------------------------ loading
    @classmethod
    def from_yaml(cls, path: str | FsPath, params: VehicleParams = DEFAULT_PARAMS) -> "ParkingEnv":
        path = FsPath(path)
        with path.open("r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        obstacles: list[Polygon] = []
        for obs in cfg.get("obstacles", []):
            kind = obs.get("type", "car")
            if kind == "car":
                cx, cy, yaw = _pose_from_yaml(obs["center"])
                length = float(obs.get("length", params.length))
                width = float(obs.get("width", params.width))
                obstacles.append(rectangle(cx, cy, yaw, length, width))
            elif kind == "polygon":
                obstacles.append(Polygon([tuple(p) for p in obs["points"]]))
            else:
                raise ValueError(f"Unknown obstacle type '{kind}' in {path.name}")

        spot = None
        if "spot" in cfg:
            s = cfg["spot"]
            spot = ParkingSpot(
                center=(float(s["center"][0]), float(s["center"][1])),
                yaw=math.radians(float(s.get("yaw", 0.0))),
                length=float(s["length"]),
                width=float(s["width"]),
            )

        return cls(
            bounds=tuple(float(b) for b in cfg["bounds"]),  # type: ignore[arg-type]
            obstacles=obstacles,
            start=_pose_from_yaml(cfg["start"]),
            goal=_pose_from_yaml(cfg["goal"]),
            spot=spot,
            name=cfg.get("name", path.stem),
            scenario_type=cfg.get("type", ""),
            difficulty=cfg.get("difficulty", ""),
            safety_margin=float(cfg.get("safety_margin", 0.0)),
            params=params,
        )

    @classmethod
    def from_scenario(cls, name: str, params: VehicleParams = DEFAULT_PARAMS) -> "ParkingEnv":
        """Load ``simulation/scenarios/<name>.yaml`` (or an explicit path to a .yaml file)."""
        candidate = FsPath(name)
        if candidate.suffix.lower() in {".yaml", ".yml"} and candidate.exists():
            return cls.from_yaml(candidate, params)
        path = SCENARIO_DIR / f"{name}.yaml"
        if not path.exists():
            available = ", ".join(sorted(p.stem for p in SCENARIO_DIR.glob("*.yaml")))
            raise FileNotFoundError(f"Scenario '{name}' not found. Available: {available}")
        return cls.from_yaml(path, params)

    # -------------------------------------------------------------- dynamics
    def add_obstacle(self, polygon: Polygon) -> None:
        """Add an obstacle at runtime (used for dynamic re-planning experiments)."""
        self.obstacles.append(polygon)
        self._rebuild()

    def set_goal(self, goal: State) -> None:
        """Move the goal at runtime (goal-shift experiments)."""
        self.goal = goal

    def _rebuild(self) -> None:
        self._obstacle_union = unary_union(self.obstacles) if self.obstacles else Polygon()
        self._prepared_obstacles = prep(self._obstacle_union)
        self._prepared_workspace = prep(self._workspace)
        self._walls = self._workspace.exterior
        self._clearance_grid: np.ndarray | None = None  # built lazily (see _fast_free)

    # ------------------------------------------------- fast collision pre-check
    # The footprint is covered by N circles. A precomputed clearance grid gives a lower
    # bound of the distance from any point to the nearest obstacle/wall. If every circle
    # is clear, the footprint is certainly collision free; otherwise the exact shapely
    # test decides. Results are therefore identical to the exact test, only faster.
    CLEARANCE_GRID_RES = 0.05  # [m]
    N_CIRCLES = 4

    def _build_clearance_grid(self) -> None:
        res = self.CLEARANCE_GRID_RES
        x_min, y_min, x_max, y_max = self.bounds
        nx = int(math.ceil((x_max - x_min) / res)) + 1
        ny = int(math.ceil((y_max - y_min) / res)) + 1
        gx, gy = np.meshgrid(x_min + np.arange(nx) * res, y_min + np.arange(ny) * res, indexing="ij")
        d = self.point_clearance(gx.ravel(), gy.ravel()).reshape(nx, ny)
        # nearest-cell lookup is off by at most res/sqrt(2); distance is 1-Lipschitz
        self._clearance_grid = d - res / math.sqrt(2.0)

    def _fast_free(self, state: State, margin: float) -> bool:
        if self._clearance_grid is None:
            self._build_clearance_grid()
        grid = self._clearance_grid
        p = self.params
        m = margin
        length = p.length + 2.0 * m  # circles must cover the INFLATED (square-cornered) footprint
        seg = length / self.N_CIRCLES
        radius = math.hypot(p.width / 2.0 + m, seg / 2.0)
        x, y, yaw = state
        c, s = math.cos(yaw), math.sin(yaw)
        res = self.CLEARANCE_GRID_RES
        x_min, y_min = self.bounds[0], self.bounds[1]
        nx, ny = grid.shape
        for k in range(self.N_CIRCLES):
            off = p.center_offset - length / 2.0 + seg * (k + 0.5)
            i = int(round((x + off * c - x_min) / res))
            j = int(round((y + off * s - y_min) / res))
            if not (0 <= i < nx and 0 <= j < ny) or grid[i, j] <= radius:
                return False
        return True

    # ------------------------------------------------------------- queries
    def footprint(self, state: State) -> Polygon:
        return vehicle_polygon(state, self.params, self.safety_margin)

    def is_collision(self, state: State, margin: float | None = None) -> bool:
        """True if the (inflated) footprint hits an obstacle or leaves the workspace.

        ``margin`` overrides ``safety_margin`` for this call. Planners use the default
        (inflated footprint); execution checks a real crash with ``margin=0.0`` -- the
        safety margin exists to absorb tracking errors.
        """
        m = self.safety_margin if margin is None else margin
        if self._fast_free(state, m):
            return False
        fp = vehicle_polygon(state, self.params, m)
        if not self._prepared_workspace.contains(fp):
            return True
        return bool(self._prepared_obstacles.intersects(fp))

    def min_clearance(self, state: State) -> float:
        """Distance [m] from the (non-inflated) footprint to the nearest obstacle or wall.

        Returns 0.0 if the footprint overlaps an obstacle or leaves the workspace.
        """
        fp = vehicle_polygon(state, self.params)
        if not self._prepared_workspace.contains(fp) or self._prepared_obstacles.intersects(fp):
            return 0.0
        d_wall = fp.distance(self._walls)
        d_obs = fp.distance(self._obstacle_union) if self.obstacles else math.inf
        return float(min(d_wall, d_obs))

    def point_clearance(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        """Vectorised distance [m] from points to the nearest obstacle or wall.

        Points inside an obstacle or outside the workspace get 0. Used e.g. to build
        grid-based heuristics.
        """
        pts = shapely.points(np.asarray(xs, dtype=float), np.asarray(ys, dtype=float))
        d = shapely.distance(pts, self._walls)
        if self.obstacles:
            d = np.minimum(d, shapely.distance(pts, self._obstacle_union))
        inside_ws = shapely.contains_xy(self._workspace, xs, ys)
        d = np.where(inside_ws, d, 0.0)
        return d

    def is_path_collision_free(self, path: Path) -> bool:
        """Check every pose of a discretised path (planners should sample densely, e.g. 0.1 m)."""
        return not any(self.is_collision((p[0], p[1], p[2])) for p in path)
