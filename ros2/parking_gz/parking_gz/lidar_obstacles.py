"""Planning obstacles from the lidar occupancy grid ("level 2": the car only knows what it saw).

The grid (/mapping/grid from lidar_mapper) is turned into shapely polygons for ParkingEnv:
    * occupied cells (p >= OCC_PERCENT) are always obstacles,
    * unknown cells depend on ``policy``:
        - "free"     : optimistic, the usual choice for navigation in unknown space -- plan as if
                       unseen space were free and re-plan when the lidar reveals something
        - "obstacle" : conservative -- unseen space blocks, except around the car itself
                       (NEAR_FREE m around the sensor: the lidar's near blind ring, see
                       lidar_mapper.NEAR_COVER; ``center_offset`` = sensor position ahead of the
                       rear axle)
Cells can be max-pooled to ``cell`` m (a block is blocked if any of its cells is); the default
keeps the map resolution (0.1 m): pooling to 0.2 m grew every car by up to 0.2 m per side and
closed the 1.3 x length slot of parallel_hard. Cells are merged row by row into boxes before the
union, so a whole map is a handful of polygons.
Conversion runs in a background thread; the control loop only swaps in the finished result.
"""

from __future__ import annotations

import math
import threading

import numpy as np
import shapely
from shapely.geometry import Polygon

OCC_PERCENT = 65
NEAR_FREE = 3.0  # [m] radius around the car body centre treated as free with policy "obstacle"


def grid_to_polygons(data: np.ndarray, origin: tuple[float, float], res: float, bounds, policy: str,
                     ego=None, center_offset: float = 0.0, cell: float = 0.1, margin: float = 0.6) -> list[Polygon]:
    """``data``: (ny, nx) int8 occupancy (-1 unknown, 0-100). Returns the blocked area as polygons,
    cropped to the workspace + ``margin`` (outside the workspace ParkingEnv blocks anyway)."""
    x0, y0, x1, y1 = bounds
    i0 = max(int((x0 - margin - origin[0]) / res), 0)
    i1 = min(int(math.ceil((x1 + margin - origin[0]) / res)), data.shape[1])
    j0 = max(int((y0 - margin - origin[1]) / res), 0)
    j1 = min(int(math.ceil((y1 + margin - origin[1]) / res)), data.shape[0])
    d = data[j0:j1, i0:i1]
    blocked = d >= OCC_PERCENT
    if policy == "obstacle":
        unknown = d < 0
        if ego is not None:  # the car stands here and its near ring is blind: do not block it
            ex = ego[0] + center_offset * math.cos(ego[2])
            ey = ego[1] + center_offset * math.sin(ego[2])
            xs = origin[0] + (np.arange(i0, i1) + 0.5) * res
            ys = origin[1] + (np.arange(j0, j1) + 0.5) * res
            near = (xs[None, :] - ex) ** 2 + (ys[:, None] - ey) ** 2 <= NEAR_FREE ** 2
            unknown &= ~near
        blocked |= unknown
    # max-pool to the planning cell size
    k = max(1, int(round(cell / res)))
    ny, nx = blocked.shape
    pad = np.zeros((int(math.ceil(ny / k)) * k, int(math.ceil(nx / k)) * k), bool)
    pad[:ny, :nx] = blocked
    pooled = pad.reshape(pad.shape[0] // k, k, pad.shape[1] // k, k).any(axis=(1, 3))
    c = res * k
    ox, oy = origin[0] + i0 * res, origin[1] + j0 * res
    # horizontal runs -> boxes
    boxes = []
    for r in range(pooled.shape[0]):
        row = pooled[r]
        if not row.any():
            continue
        edges = np.diff(np.concatenate([[0], row.view(np.int8), [0]]))
        starts, ends = np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0]
        for s, e in zip(starts, ends):
            boxes.append((ox + s * c, oy + r * c, ox + e * c, oy + (r + 1) * c))
    if not boxes:
        return []
    b = np.array(boxes)
    merged = shapely.union_all(shapely.box(b[:, 0], b[:, 1], b[:, 2], b[:, 3]))
    geoms = getattr(merged, "geoms", [merged])
    return [g for g in geoms if isinstance(g, Polygon) and g.area > 1e-6]


class LidarGridObstacles:
    """Keeps the newest grid message; a worker thread converts it and calls ``on_change``."""

    def __init__(self, bounds, policy: str, ego_getter, center_offset: float, period: float = 0.5) -> None:
        self.bounds, self.policy, self.ego_getter = bounds, policy, ego_getter
        self.center_offset, self.period = center_offset, period
        self._lock = threading.Lock()
        self._latest = None
        self._stop = threading.Event()

    def on_grid(self, msg) -> None:  # ROS callback: cheap, just keep the newest
        with self._lock:
            self._latest = msg

    def known_fraction(self, poly) -> float:
        """Share of the newest grid's cells inside ``poly`` that have been observed (not -1)."""
        import shapely
        with self._lock:
            msg = self._latest
        if msg is None:
            return 0.0
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution
        x0, y0, x1, y1 = poly.bounds
        i0, i1 = max(0, int((x0 - ox) / res)), min(info.width, int((x1 - ox) / res) + 1)
        j0, j1 = max(0, int((y0 - oy) / res)), min(info.height, int((y1 - oy) / res) + 1)
        if i1 <= i0 or j1 <= j0:
            return 0.0
        xs, ys = np.meshgrid(ox + (np.arange(i0, i1) + 0.5) * res, oy + (np.arange(j0, j1) + 0.5) * res)
        inside = shapely.contains_xy(poly, xs, ys)
        if not inside.any():
            return 0.0
        return float((data[j0:j1, i0:i1][inside] >= 0).mean())

    def start(self, on_change) -> None:
        def loop() -> None:
            seen_stamp = None
            while not self._stop.is_set():
                with self._lock:
                    msg = self._latest
                if msg is not None:
                    stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
                    if stamp != seen_stamp:
                        seen_stamp = stamp
                        info = msg.info
                        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
                        polys = grid_to_polygons(data, (info.origin.position.x, info.origin.position.y),
                                                 info.resolution, self.bounds, self.policy, self.ego_getter(),
                                                 self.center_offset)
                        try:
                            on_change(polys)
                        except Exception as exc:  # noqa: BLE001 -- keep converting
                            print(f"[LidarGridObstacles] on_change failed: {exc}", flush=True)
                self._stop.wait(self.period)

        threading.Thread(target=loop, name="lidar_obstacles", daemon=True).start()

    def close(self) -> None:
        self._stop.set()
