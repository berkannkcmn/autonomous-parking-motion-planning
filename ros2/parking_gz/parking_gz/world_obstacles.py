"""Obstacles read from the running Gazebo world ("level 1": ground truth, no sensing).

Where the information comes from (verified on gz-sim 8):
    * shapes of models defined in the world file -> their <collision> elements (SDF parse)
    * shapes of models spawned at runtime (e.g. GUI "Shapes" tool) -> primitive visuals from
      the scene (box / cylinder / sphere; for those visual == collision)
    * live model poses -> ``/world/<w>/pose/info`` (the scene only reports the poses the
      models were created with, ``set_pose`` / GUI moves are not reflected there)

gz-transport (Python) must not mix subscriptions and service requests in one process: with
both active, requests regularly stall for their full timeout and the process can hang. So
``scene/info`` is requested ONCE, before subscribing; afterwards everything comes from topics:
``scene/info`` (new models), ``scene/deletion`` (removed ids) and ``pose/info``.

Every collision whose height range overlaps the vehicle body band (default 0.05-2.0 m) is
projected to the ground plane (convex hull; polylines keep their outline) -> shapely
polygons in the world frame, which equals the scenario frame.
"""

from __future__ import annotations

import math
import threading
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from shapely.geometry import MultiPoint, Polygon, box

from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.geometry_pb2 import Geometry
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.uint32_v_pb2 import UInt32_V
from gz.transport13 import Node as GzNode

IGNORE_EXACT = {"ego", "ground", "goal_marker"}
IGNORE_PREFIX = ("cam_",)


# ----------------------------------------------------------------------------- math
def _rot_rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _rot_quat(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@dataclass(frozen=True)
class Tf:
    R: np.ndarray
    t: np.ndarray

    @staticmethod
    def identity() -> "Tf":
        return Tf(np.eye(3), np.zeros(3))

    @staticmethod
    def from_sdf(text: str | None) -> "Tf":
        v = [float(s) for s in (text or "").split()] + [0.0] * 6
        return Tf(_rot_rpy(*v[3:6]), np.array(v[:3]))

    @staticmethod
    def from_msg(pose) -> "Tf":
        o, p = pose.orientation, pose.position
        if o.x == o.y == o.z == o.w == 0.0:
            R = np.eye(3)
        else:
            R = _rot_quat(o.x, o.y, o.z, o.w)
        return Tf(R, np.array([p.x, p.y, p.z]))

    def __mul__(self, other: "Tf") -> "Tf":
        return Tf(self.R @ other.R, self.R @ other.t + self.t)

    def apply(self, pts: np.ndarray) -> np.ndarray:
        return pts @ self.R.T + self.t


# ----------------------------------------------------------------------------- shapes
@dataclass(frozen=True)
class Shape:
    """Points of one collision in the MODEL frame; ``outline`` keeps the point order
    (polyline, concave allowed) instead of taking the convex hull."""

    points: np.ndarray  # (N, 3)
    outline: bool = False


def _box_pts(sx: float, sy: float, sz: float) -> np.ndarray:
    return np.array([[x * sx / 2, y * sy / 2, z * sz / 2] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])


def _cyl_pts(r: float, length: float, n: int = 16) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
    return np.vstack([np.column_stack([ring, np.full(n, z)]) for z in (-length / 2, length / 2)])


def _sphere_pts(r: float, n: int = 16) -> np.ndarray:
    pts = _cyl_pts(r, 0.0, n)[:n]
    return np.vstack([pts, [[0, 0, r], [0, 0, -r]]])


def shapes_from_sdf(path: str | Path) -> dict[str, list[Shape]]:
    """Collision shapes of the top-level models of a world file (``<include>`` is skipped)."""
    root = ET.parse(path).getroot()
    world = root.find("world")
    out: dict[str, list[Shape]] = {}
    for model in world.findall("model") if world is not None else []:
        shapes: list[Shape] = []
        for link in model.findall("link"):
            t_link = Tf.from_sdf(link.findtext("pose"))
            for col in link.findall("collision"):
                tf = t_link * Tf.from_sdf(col.findtext("pose"))
                g = col.find("geometry")
                if g is None:
                    continue
                if (b := g.find("box")) is not None:
                    shapes.append(Shape(tf.apply(_box_pts(*map(float, b.findtext("size").split())))))
                elif (c := g.find("cylinder")) is not None:
                    shapes.append(Shape(tf.apply(_cyl_pts(float(c.findtext("radius")), float(c.findtext("length"))))))
                elif (s := g.find("sphere")) is not None:
                    shapes.append(Shape(tf.apply(_sphere_pts(float(s.findtext("radius"))))))
                elif (pl := g.find("polyline")) is not None:
                    h = float(pl.findtext("height", "1"))
                    xy = [tuple(map(float, p.text.split())) for p in pl.findall("point")]
                    pts = np.array([[x, y, z] for z in (0.0, h) for x, y in xy])
                    shapes.append(Shape(tf.apply(pts), outline=True))
                # plane / mesh / heightmap: not an obstacle source here
        out[model.get("name")] = shapes
    return out


def static_truth_polygons(path: str | Path, band: tuple[float, float] = (0.05, 2.0)) -> list[tuple[str, Polygon]]:
    """Ground projections of every collision in a world file at the pose written in the file
    (parked cars, curbs, walls, hedges, bollards, decor vehicles; the ego car and the ground are
    skipped). Offline ground truth for evaluating sensor-built maps -- no running Gazebo needed."""
    root = ET.parse(path).getroot()
    world = root.find("world")
    shapes = shapes_from_sdf(path)
    out: list[tuple[str, Polygon]] = []
    for model in world.findall("model") if world is not None else []:
        name = model.get("name")
        if name in IGNORE_EXACT or name.startswith(IGNORE_PREFIX):
            continue
        tf = Tf.from_sdf(model.findtext("pose"))
        for k, shape in enumerate(shapes.get(name, [])):
            poly = project(shape, tf, band)
            if poly is not None and not poly.is_empty:
                out.append((f"{name}#{k}", poly))
    return out


def shapes_from_scene_model(model) -> list[Shape]:
    """Primitive visuals of a model from scene/info (used for models spawned at runtime)."""
    shapes: list[Shape] = []
    for link in model.link:
        t_link = Tf.from_msg(link.pose)
        for vis in link.visual:
            g, tf = vis.geometry, t_link * Tf.from_msg(vis.pose)
            if g.type == Geometry.BOX:
                shapes.append(Shape(tf.apply(_box_pts(g.box.size.x, g.box.size.y, g.box.size.z))))
            elif g.type == Geometry.CYLINDER:
                shapes.append(Shape(tf.apply(_cyl_pts(g.cylinder.radius, g.cylinder.length))))
            elif g.type == Geometry.SPHERE:
                shapes.append(Shape(tf.apply(_sphere_pts(g.sphere.radius))))
    return shapes


def project(shape: Shape, tf: Tf, band: tuple[float, float]) -> Polygon | None:
    """World-frame ground projection of a shape, or None if it misses the height band."""
    pts = tf.apply(shape.points)
    if pts[:, 2].max() < band[0] or pts[:, 2].min() > band[1]:
        return None
    if shape.outline:
        n = len(pts) // 2
        poly = Polygon(pts[:n, :2])
        return poly if poly.is_valid and poly.area > 1e-6 else poly.buffer(0)
    hull = MultiPoint(pts[:, :2]).convex_hull
    return hull if isinstance(hull, Polygon) and hull.area > 1e-6 else hull.buffer(0.02)


# ----------------------------------------------------------------------------- tracker
class WorldObstacles:
    """Thread-safe view of the obstacles in a running Gazebo world."""

    def __init__(self, world_name: str, world_file: str | Path, bounds: tuple[float, float, float, float],
                 band: tuple[float, float] = (0.05, 2.0), region_margin: float = 1.0) -> None:
        self.world = f"/world/{world_name}"
        self.band = band
        self.region = box(*bounds).buffer(region_margin)
        self._sdf_shapes = shapes_from_sdf(world_file)
        self._lock = threading.Lock()
        self._models: dict[int, tuple[str, list[Shape], Tf]] = {}  # id -> (name, shapes, initial pose)
        self._poses: dict[int, Tf] = {}
        self._pose_msgs = 0
        self._node = GzNode()
        self._subscribed = False
        self.error = ""  # set by the polling thread if the world cannot be used

    # -- startup: one request, then topics only
    def connect(self, timeout_ms: int = 1000) -> bool:
        """Request the scene once and subscribe. False while Gazebo is not up (call again)."""
        if self._subscribed:
            return True
        ok, scene = self._node.request(self.world + "/scene/info", Empty(), Empty, Scene, timeout_ms)
        if not ok:
            return False
        # guard: another world with the same name in the same GZ_PARTITION answers too
        expected = {name for name, shapes in self._sdf_shapes.items() if shapes} - IGNORE_EXACT
        missing = expected - {m.name for m in scene.model}
        if missing:
            raise RuntimeError(
                f"{self.world}/scene/info does not contain {sorted(missing)} from the world file: another "
                f"Gazebo world with this name is running in the same GZ_PARTITION")
        self._on_scene(scene)
        for msg_type, topic, cb in ((Pose_V, "/pose/info", self._on_poses),
                                    (Scene, "/scene/info", self._on_scene),
                                    (UInt32_V, "/scene/deletion", self._on_deletion)):
            if not self._node.subscribe(msg_type, self.world + topic, cb):
                raise RuntimeError(f"cannot subscribe to {self.world}{topic}")
        self._subscribed = True
        return True

    # -- gz callbacks (gz-transport threads)
    def _on_poses(self, msg: Pose_V) -> None:
        with self._lock:
            self._pose_msgs += 1
            for p in msg.pose:
                if p.id in self._models:
                    self._poses[p.id] = Tf.from_msg(p)

    def _on_scene(self, scene: Scene) -> None:
        """Full scene (startup) or the models just added (topic)."""
        added: dict[int, tuple[str, list[Shape], Tf]] = {}
        for m in scene.model:
            if m.name in IGNORE_EXACT or m.name.startswith(IGNORE_PREFIX):
                continue
            shapes = self._sdf_shapes.get(m.name)
            if shapes is None:  # not in the world file -> spawned at runtime
                shapes = shapes_from_scene_model(m)
            if shapes:
                added[m.id] = (m.name, shapes, Tf.from_msg(m.pose))
        with self._lock:
            self._models.update(added)

    def _on_deletion(self, msg: UInt32_V) -> None:
        with self._lock:
            for eid in msg.data:
                self._models.pop(eid, None)
                self._poses.pop(eid, None)

    @property
    def ready(self) -> bool:
        with self._lock:
            return bool(self._models) and self._pose_msgs > 0

    # -- queries
    def obstacles(self) -> list[tuple[str, Polygon]]:
        with self._lock:
            items = [(name, shapes, self._poses.get(mid, init)) for mid, (name, shapes, init) in self._models.items()]
        out: list[tuple[str, Polygon]] = []
        for name, shapes, tf in items:
            for k, shape in enumerate(shapes):
                poly = project(shape, tf, self.band)
                if poly is not None and not poly.is_empty and poly.intersects(self.region):
                    out.append((f"{name}#{k}" if len(shapes) > 1 else name, poly))
        return sorted(out, key=lambda item: item[0])

    @staticmethod
    def signature(obstacles: list[tuple[str, Polygon]], pos_res: float = 0.03) -> tuple:
        """Coarse fingerprint: changes when an obstacle appears/disappears or moves > ~pos_res."""
        sig = []
        for name, poly in obstacles:
            c = poly.centroid
            x0, y0, x1, y1 = poly.bounds
            sig.append((name, round(c.x / pos_res), round(c.y / pos_res),
                        round((x1 - x0) / pos_res), round((y1 - y0) / pos_res)))
        return tuple(sig)

    # -- background polling (keeps blocking gz requests out of the control loop)
    def start(self, on_change, period: float = 0.5) -> None:
        """Poll in a daemon thread; call ``on_change(obstacles)`` (in that thread) whenever the
        obstacle signature changes. Connecting may block for a request timeout, so it never
        runs inside the control loop."""
        self._stop = threading.Event()

        def loop() -> None:
            last_sig = None
            while not self._stop.is_set():
                if not self._subscribed:
                    try:
                        self.connect()
                    except RuntimeError as exc:
                        self.error = str(exc)
                        return
                if self.ready:
                    obstacles = self.obstacles()
                    sig = self.signature(obstacles)
                    if sig != last_sig:
                        last_sig = sig
                        try:
                            on_change(obstacles)
                        except Exception as exc:  # noqa: BLE001 - keep polling
                            print(f"[WorldObstacles] on_change failed: {exc}", flush=True)
                self._stop.wait(period)

        self._thread = threading.Thread(target=loop, name="world_obstacles", daemon=True)
        self._thread.start()

    def close(self) -> None:
        if getattr(self, "_stop", None) is not None:
            self._stop.set()
        for topic in ("/pose/info", "/scene/info", "/scene/deletion"):
            try:
                self._node.unsubscribe(self.world + topic)
            except Exception:  # noqa: BLE001
                pass
