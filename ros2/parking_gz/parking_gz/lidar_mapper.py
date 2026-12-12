"""Accumulate the roof lidar into maps and show / save what the car has "seen".

Per scan (10 Hz):
    * drop points on the ego car itself (box around the body in the sensor frame)
    * sensor -> world with the ego pose closest in time (/ego/odom) and the fixed mount
      (``params.center_offset`` ahead of the rear axle, ``LIDAR.height`` above the ground)
    * full 3D ego pose (roll / pitch included); classify each point by its height above the
      LOCAL ground along its scan column (ground_seg: curbs, stops, low blocks are obstacles
      from ~8-10 cm up); obstacles above 2 m are "high" (not car-height)
    * 2D occupancy grid (log-odds): obstacle-band points -> hit cells; the rays to them and to
      ground points -> free cells (vectorised ray sampling, <= MAX_RAYS rays per scan), only
      where the beam is low (FREE_MAX_Z) and never in cells where car-height points were seen
      (STICKY_HITS: ground visible under a high car must not clear the car)
    * 3D map: all points, voxel-downsampled (VOXEL m), with their class

Publishes (map frame): /mapping/scan (live scan, by class), /mapping/grid (OccupancyGrid,
every ``grid_period`` = 0.2 s: the planner may plan on it), /mapping/cloud (accumulated voxels,
0.5 Hz). Every ``save_period`` s and at shutdown
it writes to ``~/parking_gz_results/maps/<scenario>_<time>/``: map.png (occupancy grid + top
view of the 3D map with the true obstacles overlaid), map3d.ply (open in MeshLab/CloudCompare)
and metrics.json (coverage, precision vs. ground truth, which obstacles were seen).

The ground truth (scenario obstacles) is used ONLY for this evaluation, never for mapping.
"""

from __future__ import annotations

import array
import json
import math
import os
import signal
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header

from parking_gz.common import CORNER_LIDARS, LIDAR, add_repo_to_path
from parking_gz.ground_seg import segment_ground
from parking_gz.sensor_model import ReturnModel, keep_mask

# Ground vs obstacle: height above the LOCAL ground per scan column (ground_seg); obstacles
# from ~8-10 cm up (curbs, parking stops). HIGH_Z: above it nothing is a car-height obstacle.
HIGH_Z = 2.0  # [m]
LOW_OBSTACLE_Z = 0.10  # [m] lowest obstacle the mapping is meant to see (blind ring below)
LOW_CONFIRM_Z, LOW_CONFIRM = 0.25, 2  # obstacle points below 0.25 m count after 2 scans (_confirm_low)
# A ray clears a cell only where the beam is this low: a beam passing 1.9 m above a 1.5 m car
# says nothing about the car, but one at <= 0.6 m would have hit anything car-sized.
FREE_MAX_Z = 0.6
# 2.5D rule: a cell in which car-height points were seen this many times is never cleared again.
# Lidar beams pass under high cars (SUV/pickup ground clearance 0.3-0.5 m) and hit the ground
# beneath/behind them; without this rule those many ground rays outvote the body hits.
STICKY_HITS = 2
# ... unless the cell is then seen free this many times in a row without a single new hit
# (virtual scan: the closest car-height return of its azimuth bin lies beyond it): something
# that was there has gone -- a pedestrian or a car that drove away. An occasional body hit (the
# beams under a high car) resets the count, so parked cars stay sticky.
STICKY_RELEASE = 10
# Virtual-scan free space (default): per azimuth bin, free only up to the closest car-height point.
N_BINS = 720
# Closer than this even the lowest beam (-30 deg from 1.9 m) passes above LOW_OBSTACLE_Z, so a
# low obstacle could be missed: that ring is never cleared from the current pose.
NEAR_COVER = (LIDAR.height - LOW_OBSTACLE_Z) / math.tan(math.radians(-LIDAR.v_min_deg))  # ~3.1 m
L_HIT, L_FREE, L_MIN, L_MAX = 0.85, -0.4, -2.0, 3.5  # log-odds
OCC_L = 0.6  # log-odds above which a cell counts as occupied (p ~ 0.65)
MAX_RAYS = 3000
VOXEL = 0.15  # [m]
# display load (RViz shares the GPU with Gazebo): ground points of the live scans are thinned,
# the accumulated 3D map (100k+ voxels) is re-sent every CLOUD_PERIOD s of sim time
LIVE_GROUND_STEP = 4
CLOUD_PERIOD = 5.0  # [s]
SNAPSHOT_PERIOD = 0.2  # [s] sim time between video snapshots (PARKING_MAPPER_SNAPSHOTS)
CLASS_GROUND, CLASS_OBST, CLASS_HIGH = 0, 1, 2


def _rot_quat(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class LidarMapper(Node):
    def __init__(self) -> None:
        super().__init__("lidar_mapper")
        for name, default in (("scenario", "parallel_hard"), ("repo", ""), ("resolution", 0.1),
                              ("margin", 8.0), ("save_period", 5.0), ("out_dir", ""), ("grid_period", 0.2),
                              ("free_max_z", FREE_MAX_Z), ("world_file", ""), ("tag", ""),
                              ("free_rule", "virtual_scan")):
            self.declare_parameter(name, default)
        gp = self.get_parameter
        add_repo_to_path(gp("repo").value or None)
        from src.environment.parking_env import ParkingEnv

        self.scenario = gp("scenario").value
        self.truth = ParkingEnv.from_scenario(self.scenario)  # evaluation only
        self.free_max_z = float(gp("free_max_z").value)
        self.free_rule = gp("free_rule").value  # virtual_scan | beam_height
        # evaluation truth: every collision in the world file (cars + walls/curbs/hedges/bollards);
        # without a world file only the scenario obstacles
        world_file = gp("world_file").value
        if world_file:
            from parking_gz.world_obstacles import static_truth_polygons
            self.truth_all = [poly for _, poly in static_truth_polygons(world_file)]
        else:
            self.truth_all = list(self.truth.obstacles)
        p = self.truth.params
        # the ego body in the VEHICLE frame (rear axle origin, +0.15 m): points inside are self hits
        self.self_box = (-p.rear_overhang - 0.15, p.rear_to_front + 0.15, p.width / 2 + 0.15)
        # return model: "realistic" drops the returns a real sensor would not get (dark, glancing,
        # distant surfaces; see sensor_model); "ideal" keeps every Gazebo return
        self.lidar_model = self.declare_parameter("lidar_model", "realistic").value
        self.rng = np.random.default_rng(int(self.declare_parameter("seed", 0).value))
        self.returns_kept = {"in": 0, "kept": 0}
        # sensors: (name, topic, mount x / y / z in the vehicle frame, yaw, blind ring radius,
        #           live-scan topic, return model)
        self.sensors = [("roof", LIDAR.topic + "/points", (LIDAR.x, 0.0, LIDAR.height), 0.0, NEAR_COVER,
                         "/mapping/scan", ReturnModel(LIDAR.r10))]
        if bool(self.declare_parameter("corner_lidars", True).value):
            from parking_gz.world_gen import corner_mounts  # the sensors sit on the body's bumper corners
            mounts = corner_mounts(p)
            for c in CORNER_LIDARS:
                near = (c.height - LOW_OBSTACLE_Z) / math.tan(math.radians(-c.v_min_deg))  # ~0.45 m
                self.sensors.append((c.name, c.topic + "/points", (*mounts[c.name], c.height), c.yaw, near,
                                     f"/mapping/scan_{c.name}", ReturnModel(c.r10)))
        self.res = float(gp("resolution").value)
        x0, y0, x1, y1 = self.truth.bounds
        m = float(gp("margin").value)
        self.origin = (x0 - m, y0 - m)
        self.nx, self.ny = int(math.ceil((x1 - x0 + 2 * m) / self.res)), int(math.ceil((y1 - y0 + 2 * m) / self.res))
        self.logodds = np.zeros((self.ny, self.nx), np.float32)
        # how often a car-height (obstacle band) point was seen in each cell, over all scans
        self.band_hits = np.zeros((self.ny, self.nx), np.uint16)
        self.low_hits = np.zeros((self.ny, self.nx), np.uint8)  # scans with low-obstacle points (_confirm_low)
        # diagnostics: PARKING_MAPPER_DEBUG_REGION="x0,x1,y0,y1" logs every scan that puts obstacle
        # points into that world region (-> debug_region.json next to the maps)
        reg = os.environ.get("PARKING_MAPPER_DEBUG_REGION", "")
        self.debug_region = tuple(map(float, reg.split(","))) if reg else None
        self.debug_hits: list[dict] = []
        # video: PARKING_MAPPER_SNAPSHOTS=<dir> writes the map, the latest scan of every sensor and
        # the ego pose every SNAPSHOT_PERIOD s of sim time (compose_video draws "the car's view")
        self.snap_dir = os.environ.get("PARKING_MAPPER_SNAPSHOTS", "")
        if self.snap_dir:
            Path(self.snap_dir).mkdir(parents=True, exist_ok=True)
        self.last_scan: dict[str, np.ndarray] = {}
        self.t_last_snap = -1e9
        self.sticky = int(self.declare_parameter("sticky_hits", STICKY_HITS).value)
        self.sticky_release = int(self.declare_parameter("sticky_release", STICKY_RELEASE).value)
        self.free_streak = np.zeros((self.ny, self.nx), np.uint16)  # free sightings since the last hit
        self.voxels: dict[int, tuple[int, int]] = {}  # key -> (class, hits)
        self.vox_keys = np.zeros(0, np.int64)
        self.vox_cls = np.zeros(0, np.int8)
        self.odom: deque = deque(maxlen=600)  # (t, x, y, yaw, z, quaternion xyzw)
        self.pending: list = []  # (t, args) of scans waiting for the odometry of their time
        self.trajectory: list[tuple[float, float]] = []
        self.n_scans = 0
        self.t_last_grid = self.t_last_cloud = self.t_last_save = -1e9
        self.proc_ms: deque = deque(maxlen=50)

        stem = Path(self.scenario).stem + (f"_{gp('tag').value}" if gp("tag").value else "")
        base = Path(gp("out_dir").value or Path.home() / "parking_gz_results" / "maps")
        self.out = base / f"{stem}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        self.out.mkdir(parents=True, exist_ok=True)
        self.save_period = float(gp("save_period").value)
        self.grid_period = float(gp("grid_period").value)  # [s] sim time between /mapping/grid messages

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_grid = self.create_publisher(OccupancyGrid, "/mapping/grid", latched)
        self.pub_cloud = self.create_publisher(PointCloud2, "/mapping/cloud", latched)
        self.create_subscription(Odometry, "/ego/odom", self._on_odom, 50)
        self.scans_per_sensor = {}
        for name, topic, mount, yaw, near, scan_topic, model in self.sensors:
            pub = self.create_publisher(PointCloud2, scan_topic, 5)
            self.scans_per_sensor[name] = 0
            self.create_subscription(
                PointCloud2, topic,
                lambda msg, n=name, m=mount, y=yaw, r=near, pb=pub, md=model: self._on_cloud(msg, n, m, y, r, pb, md),
                3)
        self.get_logger().info(f"mapping {self.nx}x{self.ny} cells @ {self.res} m -> {self.out} "
                               f"(lidar model: {self.lidar_model}, {len(self.sensors)} sensors)")

    # ------------------------------------------------------------------ inputs
    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        x, y = p.x, p.y
        # full 3D pose: body pitch / roll move far ground points up or down (0.5 deg at 10 m = 9 cm)
        self.odom.append((t, x, y, yaw, p.z, (q.x, q.y, q.z, q.w)))
        if not self.trajectory or math.hypot(x - self.trajectory[-1][0], y - self.trajectory[-1][1]) > 0.1:
            self.trajectory.append((x, y))
        # scans that arrived before the odometry of their own time: process them now
        if self.pending:
            ready = sorted((p for p in self.pending if p[0] <= t), key=lambda p: p[0])
            self.pending = [p for p in self.pending if p[0] > t]
            for _, args in ready:
                self._on_cloud(*args)

    def _pose_at(self, t: float):
        """Ego pose AT the scan time, interpolated between the odometry samples around it
        (position linear, orientation nlerp). None if t is not bracketed (within 0.2 s): taking
        the nearest sample instead put scans 0.06-0.16 s off when the odometry was still queued
        -- at 1.5 m/s that drew walls 10-20 cm too close."""
        if not self.odom or self.odom[-1][0] < t or self.odom[0][0] > t:
            return None
        k = len(self.odom) - 1
        while k > 0 and self.odom[k - 1][0] > t:
            k -= 1
        b = self.odom[k]
        a = self.odom[k - 1] if k > 0 else b
        if b[0] - a[0] > 0.2 or t - a[0] > 0.2:
            return None
        s = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        qa, qb = np.array(a[5]), np.array(b[5])
        if np.dot(qa, qb) < 0:
            qb = -qb
        q = (1 - s) * qa + s * qb
        q /= np.linalg.norm(q)
        yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
        lerp = lambda i: a[i] + s * (b[i] - a[i])  # noqa: E731
        return (t, lerp(1), lerp(2), yaw, lerp(4), _rot_quat(*q))

    def _on_cloud(self, msg: PointCloud2, name: str, mount, mount_yaw: float, near_cover: float, pub,
                  model: ReturnModel | None = None) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.odom and self.odom[-1][0] < t:
            # the odometry of this instant is still queued: wait for it (at most a few scans)
            if len(self.pending) < 20:
                self.pending.append((t, (msg, name, mount, mount_yaw, near_cover, pub, model)))
            return
        pose = self._pose_at(t)
        if pose is None:
            return
        t0 = time.perf_counter()
        fields = ("x", "y", "z", "intensity") if any(f.name == "intensity" for f in msg.fields) else ("x", "y", "z")
        raw = pc2.read_points_numpy(msg, field_names=fields, skip_nans=False).astype(np.float32)
        finite = np.isfinite(raw[:, :3]).all(axis=1)
        if self.lidar_model == "realistic" and model is not None:
            h, w = (msg.height, msg.width) if msg.height > 1 else (1, len(raw))
            inten = raw[:, 3] if raw.shape[1] > 3 else np.zeros(len(raw), np.float32)
            keep = keep_mask(raw[:, :3].reshape(h, w, 3), inten.reshape(h, w), model, self.rng).ravel()
            self.returns_kept["in"] += int(finite.sum())
            self.returns_kept["kept"] += int(keep.sum())
            finite &= keep
        # organized scan (rings x azimuths) is kept until the ground is segmented
        h, w = (msg.height, msg.width) if msg.height > 1 else (1, len(raw))
        s3 = raw[:, :3]
        # sensor -> vehicle frame (rear axle on the ground = origin)
        mx, my, mz = mount
        cm, sm = math.cos(mount_yaw), math.sin(mount_yaw)
        vx = mx + cm * s3[:, 0] - sm * s3[:, 1]
        vy = my + sm * s3[:, 0] + cm * s3[:, 1]
        vz = mz + s3[:, 2]
        bx0, bx1, hy = self.self_box
        with np.errstate(invalid="ignore"):
            finite &= ~((vx > bx0) & (vx < bx1) & (np.abs(vy) < hy))  # the ego car itself
        if not finite.any():
            return
        # vehicle -> world with the full 3D ego pose closest in time
        _, x, y, yaw, oz, R = pose
        v = np.stack([vx, vy, vz])
        wx, wy, wz = (R @ v) + np.array([[x], [y], [oz]])
        sx, sy, _ = R @ np.array([mx, my, mz]) + np.array([x, y, oz])  # sensor position in the world
        # ground = height above the LOCAL ground along each scan column (curbs, blocks, stops);
        # ring order from the beam elevation in the sensor frame
        with np.errstate(invalid="ignore"):
            elev = np.nanmedian(np.arctan2(s3[:, 2], np.hypot(s3[:, 0], s3[:, 1])).reshape(h, w), axis=1)
        elev = np.nan_to_num(elev, nan=0.0)
        ground, _ = segment_ground(wx.reshape(h, w), wy.reshape(h, w), wz.reshape(h, w), finite.reshape(h, w),
                                   (sx, sy), oz, elev)
        ground = ground.ravel()[finite]
        wx, wy, wz = wx[finite], wy[finite], wz[finite]
        cls = np.where(ground, CLASS_GROUND, np.where(wz <= HIGH_Z, CLASS_OBST, CLASS_HIGH)).astype(np.int8)
        cls = self._confirm_low(wx, wy, wz, cls)
        if self.debug_region is not None:  # diagnostics: who puts obstacle points into a region?
            dx0, dx1, dy0, dy1 = self.debug_region
            sel = (cls == CLASS_OBST) & (wx > dx0) & (wx < dx1) & (wy > dy0) & (wy < dy1)
            if sel.any():
                prev = self.odom[-2] if len(self.odom) > 1 else pose
                v = math.hypot(self.odom[-1][1] - prev[1], self.odom[-1][2] - prev[2]) / max(
                    self.odom[-1][0] - prev[0], 1e-3)
                self.debug_hits.append({
                    "t": round(t, 3), "sensor": name, "n": int(sel.sum()), "dt_pose": round(t - pose[0], 4),
                    "y_min": round(float(wy[sel].min()), 3), "y_max": round(float(wy[sel].max()), 3),
                    "z_min": round(float(wz[sel].min()), 3), "z_max": round(float(wz[sel].max()), 3),
                    "ego": [round(pose[1], 2), round(pose[2], 2), round(math.degrees(pose[3]), 1)],
                    "speed": round(v, 2)})
        self._update_grid(sx, sy, wx, wy, wz, cls, near_cover)
        self._update_voxels(wx, wy, wz, cls)
        if self.snap_dir:
            keep = (cls != CLASS_GROUND) | (np.arange(len(cls)) % 3 == 0)  # every obstacle, 1/3 of the ground
            self.last_scan[name] = np.column_stack([wx[keep], wy[keep], cls[keep]]).astype(np.float32)
            if t - self.t_last_snap >= SNAPSHOT_PERIOD - 1e-3:
                self.t_last_snap = t
                self._snapshot(t, pose)
        self.n_scans += 1
        self.scans_per_sensor[name] += 1
        self.proc_ms.append((time.perf_counter() - t0) * 1000)

        stamp = msg.header.stamp
        # live scan (RViz + the node's emergency stop, which uses the obstacle points only):
        # every obstacle / high point, every LIVE_GROUND_STEP-th ground point (the bulk of a
        # scan, shown only) -- large clouds at 5 x 10 Hz made RViz stall the simulation
        keep = (cls != CLASS_GROUND) | (np.arange(len(cls)) % LIVE_GROUND_STEP == 0)
        pub.publish(self._cloud_msg(stamp, wx[keep], wy[keep], wz[keep], cls[keep]))
        if t - self.t_last_grid >= self.grid_period - 1e-3:  # planning on the map needs it fresh
            self.t_last_grid = t
            self.pub_grid.publish(self._grid_msg(stamp))
        if t - self.t_last_cloud >= CLOUD_PERIOD:
            self.t_last_cloud = t
            pc = self._voxel_points()
            self.pub_cloud.publish(self._cloud_msg(stamp, *pc))
        if t - self.t_last_save >= self.save_period:
            self.t_last_save = t
            self.save()

    def _snapshot(self, t: float, pose) -> None:
        """Map (workspace + 3 m), latest scan per sensor and ego pose at sim time t -> npz."""
        x0, y0, x1, y1 = self.truth.bounds
        i0, j0 = self._cells(np.array([x0 - 3.0]), np.array([y0 - 3.0]))
        i1, j1 = self._cells(np.array([x1 + 3.0]), np.array([y1 + 3.0]))
        if not (len(i0) and len(i1)):
            return
        lo = self.logodds[j0[0]:j1[0] + 1, i0[0]:i1[0] + 1]
        occ = np.where(lo == 0, -1, np.round(100.0 / (1.0 + np.exp(-lo)))).astype(np.int8)
        names = sorted(self.last_scan)
        pts = np.vstack([np.column_stack([s, np.full(len(s), k, np.float32)])
                         for k, s in ((names.index(n), self.last_scan[n]) for n in names)]) if names else np.zeros((0, 4))
        np.savez_compressed(
            Path(self.snap_dir) / f"snap_{t:09.3f}.npz", t=t, occ=occ, res=self.res,
            origin=np.array([self.origin[0] + i0[0] * self.res, self.origin[1] + j0[0] * self.res]),
            pts=pts.astype(np.float32), sensors=np.array(names), pose=np.array([pose[1], pose[2], pose[3]]),
            bounds=np.array(self.truth.bounds))

    # ------------------------------------------------------------------ mapping
    def _confirm_low(self, wx, wy, wz, cls) -> np.ndarray:
        """Low obstacle points (below LOW_CONFIRM_Z: curbs, stops -- only visible since the
        local-ground segmentation) count only once their cell has had low points in
        LOW_CONFIRM scans (any sensor) since it was last seen free. A real curb is confirmed
        within 0.1-0.2 s; a stray ground point (range noise) almost never repeats in the same
        cell, and would otherwise mark it occupied at once and block the path (stop, re-plan)."""
        low = np.nonzero((cls == CLASS_OBST) & (wz < LOW_CONFIRM_Z))[0]
        if len(low) == 0:
            return cls
        ix = ((wx[low] - self.origin[0]) / self.res).astype(np.int64)
        iy = ((wy[low] - self.origin[1]) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        low, flat = low[ok], iy[ok] * self.nx + ix[ok]
        lh = self.low_hits.reshape(-1)
        cells = np.unique(flat)
        lh[cells] = np.minimum(lh[cells].astype(np.int32) + 1, 255).astype(np.uint8)
        cls = cls.copy()
        cls[low[lh[flat] < LOW_CONFIRM]] = CLASS_GROUND
        return cls

    def _cells(self, wx, wy):
        ix = ((wx - self.origin[0]) / self.res).astype(np.int64)
        iy = ((wy - self.origin[1]) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return ix[ok], iy[ok]

    def _free_cells_virtual_scan(self, sx, sy, wx, wy, cls, near_cover: float = NEAR_COVER) -> np.ndarray:
        """Free space from a virtual 2D scan of the car-height band.

        Per azimuth bin: free from the near-coverage radius up to (closest car-height point - one
        cell), and no further than the farthest ground point seen in that bin (beyond it nothing is
        known). Ground seen BEYOND / UNDER an obstacle is never evidence of free space, and the
        ring closer than NEAR_COVER (where even the lowest beam passes above 0.25 m) is not
        cleared: a low obstacle there could be invisible."""
        dx, dy = wx - sx, wy - sy
        r = np.hypot(dx, dy)
        b = ((np.arctan2(dy, dx) + math.pi) / (2 * math.pi) * N_BINS).astype(np.int64) % N_BINS
        band, ground = cls == CLASS_OBST, cls == CLASS_GROUND
        d_obs = np.full(N_BINS, np.inf, np.float32)
        np.minimum.at(d_obs, b[band], r[band])
        d_gnd = np.zeros(N_BINS, np.float32)
        np.maximum.at(d_gnd, b[ground], r[ground])
        length = np.minimum(d_obs - self.res, d_gnd)
        ok = length > near_cover
        if not ok.any():
            return np.zeros(0, np.int64)
        ang = (np.nonzero(ok)[0] + 0.5) / N_BINS * 2 * math.pi - math.pi
        length = length[ok]
        steps = np.arange(near_cover, LIDAR.range_max, self.res * 0.7, dtype=np.float32)
        valid = steps[None, :] < length[:, None]
        fx = sx + np.cos(ang)[:, None] * steps[None, :]
        fy = sy + np.sin(ang)[:, None] * steps[None, :]
        fxi, fyi = self._cells(fx[valid], fy[valid])
        return np.unique(fyi * self.nx + fxi)

    def _update_grid(self, sx, sy, wx, wy, wz, cls, near_cover: float = NEAR_COVER) -> None:
        hit = cls == CLASS_OBST
        hx, hy = self._cells(wx[hit], wy[hit])
        hit_flat = np.unique(hy * self.nx + hx)
        if self.free_rule == "virtual_scan":
            free_flat = np.setdiff1d(self._free_cells_virtual_scan(sx, sy, wx, wy, cls, near_cover), hit_flat,
                                     assume_unique=True)
            self._apply(hit_flat, free_flat)
            return
        # "beam_height" (first version): rays from the sensor to obstacle hits (stop one cell short)
        # and to ground points, only where the beam is low enough (FREE_MAX_Z)
        use = hit | (cls == CLASS_GROUND)
        ends = np.column_stack([wx[use], wy[use], wz[use]])
        if len(ends) > MAX_RAYS:
            ends = ends[np.random.default_rng(self.n_scans).choice(len(ends), MAX_RAYS, replace=False)]
        dx, dy = ends[:, 0] - sx, ends[:, 1] - sy
        dist = np.hypot(dx, dy)
        k = int(math.ceil(LIDAR.range_max / self.res))
        steps = np.arange(k, dtype=np.float32) * self.res  # [k]
        beam_z = LIDAR.height + (ends[:, 2:3] - LIDAR.height) * steps[None, :] / np.maximum(dist[:, None], 1e-6)
        valid = (steps[None, :] < (dist[:, None] - self.res)) & (beam_z <= self.free_max_z)  # [n, k]
        with np.errstate(invalid="ignore", divide="ignore"):
            ux, uy = dx / np.maximum(dist, 1e-6), dy / np.maximum(dist, 1e-6)
        fx = sx + ux[:, None] * steps[None, :]
        fy = sy + uy[:, None] * steps[None, :]
        fxi, fyi = self._cells(fx[valid], fy[valid])
        free_flat = np.setdiff1d(np.unique(fyi * self.nx + fxi), hit_flat, assume_unique=True)
        self._apply(hit_flat, free_flat)

    def _apply(self, hit_flat: np.ndarray, free_flat: np.ndarray) -> None:
        bh = self.band_hits.reshape(-1)
        bh[hit_flat] = np.minimum(bh[hit_flat].astype(np.uint32) + 1, 65535).astype(np.uint16)
        fs = self.free_streak.reshape(-1)
        fs[hit_flat] = 0
        if self.sticky > 0:  # something car-high was seen here: ground seen UNDER it does not clear it
            stuck = free_flat[bh[free_flat] >= self.sticky]
            if self.sticky_release > 0 and len(stuck):
                fs[stuck] = np.minimum(fs[stuck].astype(np.uint32) + 1, 65535).astype(np.uint16)
                gone = stuck[fs[stuck] >= self.sticky_release]
                bh[gone] = 0  # it has left: clear normally from now on
            free_flat = free_flat[bh[free_flat] < self.sticky]
        self.low_hits.reshape(-1)[free_flat] = 0  # seen free: a low obstacle must be confirmed anew
        g = self.logodds.reshape(-1)
        g[free_flat] = np.maximum(g[free_flat] + L_FREE, L_MIN)
        g[hit_flat] = np.minimum(g[hit_flat] + L_HIT, L_MAX)

    def _update_voxels(self, wx, wy, wz, cls) -> None:
        ix = np.floor(wx / VOXEL).astype(np.int64) + 2**20
        iy = np.floor(wy / VOXEL).astype(np.int64) + 2**20
        iz = np.floor(wz / VOXEL).astype(np.int64) + 2**10
        keys = (ix << 32) | (iy << 11) | iz
        keys, first = np.unique(keys, return_index=True)
        allk = np.concatenate([self.vox_keys, keys])
        allc = np.concatenate([self.vox_cls, cls[first]])
        self.vox_keys, idx = np.unique(allk, return_index=True)
        self.vox_cls = allc[idx]

    def _voxel_points(self):
        k = self.vox_keys
        iz = (k & (2**11 - 1)) - 2**10
        iy = ((k >> 11) & (2**21 - 1)) - 2**20
        ix = (k >> 32) - 2**20
        return ((ix + 0.5) * VOXEL).astype(np.float32), ((iy + 0.5) * VOXEL).astype(np.float32), \
               ((iz + 0.5) * VOXEL).astype(np.float32), self.vox_cls

    # ------------------------------------------------------------------ messages
    @staticmethod
    def _cloud_msg(stamp, x, y, z, cls) -> PointCloud2:
        """x, y, z + intensity (= class: 0 ground, 1 obstacle band, 2 high), built from raw bytes."""
        data = np.column_stack([x, y, z, cls.astype(np.float32)]).astype(np.float32)
        msg = PointCloud2()
        msg.header = Header(stamp=stamp, frame_id="map")
        msg.height, msg.width = 1, len(data)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(("x", "y", "z", "intensity"))]
        msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 16, 16 * len(data), True
        msg.data = data.tobytes()
        return msg

    def _grid_msg(self, stamp) -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header = Header(stamp=stamp, frame_id="map")
        msg.info.resolution = self.res
        msg.info.width, msg.info.height = self.nx, self.ny
        msg.info.origin.position.x, msg.info.origin.position.y = self.origin
        msg.info.origin.orientation.w = 1.0
        prob = 1.0 / (1.0 + np.exp(-self.logodds))
        data = np.where(np.abs(self.logodds) < 0.05, -1, np.round(prob * 100)).astype(np.int8)
        buf = array.array("b")
        buf.frombytes(data.reshape(-1).tobytes())  # much faster than a Python list at 5 Hz
        msg.data = buf
        return msg

    # ------------------------------------------------------------------ evaluation / saving
    def evaluate(self) -> dict:
        import shapely
        from shapely.geometry import box

        x0, y0, x1, y1 = self.truth.bounds
        xs = self.origin[0] + (np.arange(self.nx) + 0.5) * self.res
        ys = self.origin[1] + (np.arange(self.ny) + 0.5) * self.res
        gx, gy = np.meshgrid(xs, ys)
        inside = (gx > x0) & (gx < x1) & (gy > y0) & (gy < y1)
        observed = np.abs(self.logodds) >= 0.05
        occ = self.logodds > OCC_L
        free = observed & (self.logodds < -0.05)
        # per scenario obstacle (the parked cars): was it seen?
        per_obstacle = []
        for i, poly in enumerate(self.truth.obstacles):
            zone = shapely.contains_xy(poly.buffer(0.2), gx, gy)
            hits = int((occ & zone).sum())
            edge = shapely.contains_xy(poly.buffer(0.15), gx, gy) & ~shapely.contains_xy(poly.buffer(-0.15), gx, gy)
            per_obstacle.append({"index": i, "occupied_cells": hits, "detected": hits >= 5,
                                 "edge_seen": round(float((edge & occ).sum() / max(edge.sum(), 1)), 3)})
        # cell-level truth: everything that physically collides (cars, walls, hedges, curbs, bollards)
        near = np.zeros_like(inside)
        truth_cells = np.zeros_like(inside)
        for poly in self.truth_all:
            near |= shapely.contains_xy(poly.buffer(0.2), gx, gy)
            truth_cells |= shapely.contains_xy(poly, gx, gy)
        occ_in = occ & inside
        n_occ = int(occ_in.sum())
        truly_free = inside & ~near
        return {
            "scenario": self.scenario, "scans": self.n_scans, "free_max_z": self.free_max_z,
            "sticky_hits": self.sticky, "sticky_release": self.sticky_release,"free_rule": self.free_rule, "scans_per_sensor": dict(self.scans_per_sensor),
            "lidar_model": self.lidar_model,
            "returns_kept": round(self.returns_kept["kept"] / max(self.returns_kept["in"], 1), 4)
            if self.lidar_model == "realistic" else 1.0,
            "coverage_workspace": round(float((observed & inside).sum() / inside.sum()), 3),
            # share of the truly free workspace that the map marks free (what a planner could use)
            "free_found": round(float((free & truly_free).sum() / max(truly_free.sum(), 1)), 3),
            "occupied_cells_workspace": n_occ,
            "precision_occupied": round(float((occ_in & near).sum() / n_occ), 3) if n_occ else None,
            # free cells on top of a real obstacle: dangerous for planning on this map
            "free_cells_wrongly_on_obstacles": int((free & truth_cells & inside).sum()),
            "obstacles_detected": f"{sum(o['detected'] for o in per_obstacle)}/{len(per_obstacle)}",
            "per_obstacle": per_obstacle,
            "voxels": int(len(self.vox_keys)),
            "mapping_ms_per_scan_median": round(float(np.median(self.proc_ms)), 1) if self.proc_ms else None,
        }

    def _wrong_free_mask(self) -> np.ndarray:
        """Cells the map calls free although a real obstacle is there (inside the workspace)."""
        import shapely
        x0, y0, x1, y1 = self.truth.bounds
        xs = self.origin[0] + (np.arange(self.nx) + 0.5) * self.res
        ys = self.origin[1] + (np.arange(self.ny) + 0.5) * self.res
        gx, gy = np.meshgrid(xs, ys)
        inside = (gx > x0) & (gx < x1) & (gy > y0) & (gy < y1)
        truth = np.zeros_like(inside)
        for poly in self.truth_all:
            truth |= shapely.contains_xy(poly, gx, gy)
        return (self.logodds < -0.05) & truth & inside

    def save(self) -> None:
        try:
            metrics = self.evaluate()
            (self.out / "metrics.json").write_text(json.dumps(metrics, indent=1))
            np.savez_compressed(self.out / "grid.npz", logodds=self.logodds, origin=np.array(self.origin),
                                resolution=self.res)
            self._save_png(metrics)
            self._save_ply()
            if self.debug_region is not None:
                (self.out / "debug_region.json").write_text(json.dumps(self.debug_hits, indent=0))
        except Exception as exc:  # noqa: BLE001 -- never kill the mapper because of a plot
            self.get_logger().warn(f"saving failed: {exc}")

    def _save_png(self, metrics: dict) -> None:
        os.environ.setdefault("MPLBACKEND", "Agg")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        x0, y0 = self.origin
        ext = (x0, x0 + self.nx * self.res, y0, y0 + self.ny * self.res)
        fig, axes = plt.subplots(2, 1, figsize=(12, 9), constrained_layout=True)
        prob = 1.0 / (1.0 + np.exp(-self.logodds))
        img = np.where(np.abs(self.logodds) < 0.05, 0.5, 1.0 - prob)  # unknown grey, free white, occupied black
        axes[0].imshow(img, origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1, interpolation="nearest")
        wrong = self._wrong_free_mask()
        if wrong.any():  # free on top of a real obstacle -> magenta
            overlay = np.zeros((*wrong.shape, 4))
            overlay[wrong] = (1.0, 0.0, 1.0, 0.9)
            axes[0].imshow(overlay, origin="lower", extent=ext, interpolation="nearest")
        for poly in self.truth_all:  # every collision (walls, curbs, bollards), thin orange
            axes[0].plot(*poly.exterior.xy, color="orange", lw=0.5)
        axes[0].set_title(f"occupancy grid ({self.n_scans} scans) | coverage {metrics['coverage_workspace']:.0%} | "
                          f"precision {metrics['precision_occupied']} | obstacles seen {metrics['obstacles_detected']}")
        vx, vy, vz, vc = self._voxel_points()
        sel = vc != CLASS_GROUND
        axes[1].set_facecolor("#202020")
        sc = axes[1].scatter(vx[sel], vy[sel], c=vz[sel], s=1.2, cmap="turbo", vmin=0.0, vmax=6.0, linewidths=0)
        g = vc == CLASS_GROUND
        axes[1].scatter(vx[g], vy[g], c="#555555", s=0.4, linewidths=0)
        fig.colorbar(sc, ax=axes[1], label="height [m]", shrink=0.8)
        axes[1].set_title(f"3D map, top view ({len(vx)} voxels of {VOXEL} m; grey = ground)")
        for ax in axes:
            for poly in self.truth.obstacles:
                ax.plot(*poly.exterior.xy, color="red", lw=0.9)
            bx0, by0, bx1, by1 = self.truth.bounds
            ax.plot([bx0, bx1, bx1, bx0, bx0], [by0, by0, by1, by1, by0], "--", color="deepskyblue", lw=0.9)
            if len(self.trajectory) > 1:
                ax.plot(*zip(*self.trajectory), color="lime", lw=1.5)
            ax.set_xlim(ext[0], ext[1]); ax.set_ylim(ext[2], ext[3]); ax.set_aspect("equal")
        fig.suptitle("red = true obstacles (evaluation only), blue = workspace, green = driven path", fontsize=9)
        fig.savefig(self.out / "map.png", dpi=110)
        plt.close(fig)

    def _save_ply(self) -> None:
        vx, vy, vz, vc = self._voxel_points()
        colors = np.array([[110, 110, 110], [255, 90, 40], [70, 160, 255]], np.uint8)[vc]
        with (self.out / "map3d.ply").open("w") as f:
            f.write(f"ply\nformat ascii 1.0\nelement vertex {len(vx)}\nproperty float x\nproperty float y\n"
                    "property float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
            np.savetxt(f, np.column_stack([vx, vy, vz, colors]), fmt="%.3f %.3f %.3f %d %d %d")


def main(args=None) -> None:
    stop = {"flag": False}
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    node = LidarMapper()
    try:
        while rclpy.ok() and not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.save()
        node.get_logger().info(f"maps saved to {node.out}")
        node.destroy_node()
        rclpy.try_shutdown()
        sys.stdout.flush()
        sys.stderr.flush()


if __name__ == "__main__":
    main()
