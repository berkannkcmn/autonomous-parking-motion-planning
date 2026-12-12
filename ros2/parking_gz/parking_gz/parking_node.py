"""Plan with the repo's planner, track with its Pure Pursuit, drive the Gazebo car.

Loop (sim time, ``dt`` = 0.1 s like the 2D simulator):
    /ego/odom (rear-axle pose from Gazebo) -> PurePursuitController.step -> (v, steer)
    -> Ackermann split -> /ego/steer_fl, /ego/steer_fr (rad), /ego/wheel_rl, /ego/wheel_rr (rad/s)

Obstacles (parameter ``obstacle_source``):
    * ``gazebo`` (default): read live from the running world (``WorldObstacles``). Moving a car
      or dropping a box in the Gazebo GUI changes the planning environment; if the remaining
      path becomes blocked the car stops and re-plans from where it stands. If no path exists
      it waits until the world changes again.
    * ``yaml``: the scenario file's obstacles (static), as in the 2D simulator.
    * ``lidar``: what the car has SEEN -- the lidar_mapper occupancy grid (``LidarGridObstacles``);
      unknown space is free or blocked per ``unknown_policy``. The map grows while driving and
      the car re-plans when the remaining path runs into newly seen obstacles. Collisions and
      the result are still judged against the real world (WorldObstacles), never the map.
The task (workspace bounds, goal, slot, safety margin) always comes from the scenario file.

Collisions are checked with the repo's real footprint (``env.is_collision(state, margin=0)``),
the same success criterion as ``run_experiments.py``.
"""

from __future__ import annotations

import math
import os
import signal
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import ColorRGBA, Float64
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from parking_gz.common import ackermann_commands, add_repo_to_path

FRAME = "map"


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _quat_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _color(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
    return ColorRGBA(r=r, g=g, b=b, a=a)


class ParkingNode(Node):
    WORLD_CHECK_PERIOD = 0.5  # [s] how often the obstacle set is compared (wall time, polling thread)
    RETRY_PERIOD = 2.0  # [s] re-plan attempts while no path exists
    ESTOP_LOOKAHEAD = 1.2  # [m] of planned path checked against the live lidar scan (lidar mode)
    MAP_WARMUP = 1.5  # [s] (wall) of lidar mapping before the first plan (lidar mode)
    LIDAR_COARSE_MIN_CLEARANCE = 0.10  # [m] coarse-to-fine clearance gate on lidar maps (see __init__)
    MAX_TIME = 600.0  # [s] give up (sim time)
    # Goal refinement (lidar mode): the goal handed to the car is the painted spot; if the measured gap puts an
    # obstacle closer than GOAL_CLEAR_MIN to the goal footprint (a neighbour over the line), the
    # goal moves to the middle of the measured gap -- along the street for parallel spots, sideways
    # for perpendicular / angled ones -- by at most GOAL_SHIFT_MAX, until the car is GOAL_FREEZE m away.
    GOAL_CLEAR_MIN = 0.30  # [m]
    GOAL_SHIFT_MAX = 1.0  # [m]
    GOAL_IMBALANCE = 0.20  # [m] ahead/behind gaps must differ by more (a neighbour over the line)
    GOAL_FREEZE = 2.5  # [m]
    GOAL_REACH = 3.0  # [m] how far beyond the footprint neighbours are looked for
    GOAL_KNOWN = 0.9  # share of the goal footprint + free room to the nearest obstacles that must have been seen
    GOAL_STABLE = 2.0  # [s] sim time the same shift must be measured (a moving car / person is not a neighbour)
    # Yielding: after an emergency stop the car waits for the path to clear (a pedestrian crossing,
    # a car pulling out) and drives on with the SAME plan once it has been clear for YIELD_CLEAR s;
    # only if it stays blocked for YIELD_MAX s (something that does not move) does it re-plan.
    # Re-planning at once put the moving obstacle into the search: 20 s without a path.
    YIELD_CLEAR = 2.0  # [s] (1 s: a walking pedestrian briefly outside the path zone -> start, stop again)
    YIELD_MAX = 8.0  # [s]
    # Off-path re-plan: if the car is more than OFF_PATH_LAT from the closest point of the active
    # segment, or its heading differs from the path's by more than OFF_PATH_YAW, it stops and
    # re-plans from where it is. Seen (random parallel layout, seed 7): reversing into the slot at
    # full lock the heading lagged the plan by 15-20 deg, the car entered at ~33 deg and touched
    # the curb. Checked only after OFF_PATH_GRACE m driven on a plan (the controller converges).
    OFF_PATH_LAT = 0.30  # [m]
    OFF_PATH_YAW = math.radians(10.0)
    OFF_PATH_GRACE = 1.0  # [m]
    # Tighter check at a gear change (the car stands still anyway, a re-plan costs nothing): the
    # collided run above stopped 0.30 m from the plan's gear-change pose. Its old plan, driven from
    # there in the 2D simulator, hits the curb at the same spot (heading lag 20 deg); planned anew
    # from there it parks (0.4 cm); a heading term in the controller needs gain 2 to save it.
    # Nose-in and tail-in are planned at the same time in two processes (goal_select._plan_parallel):
    # one after the other, a hard option's 10 s time-out came on top of the easy one's time.
    PARALLEL_OPTIONS = True
    GEAR_LAT = 0.15  # [m]
    GEAR_YAW = math.radians(5.0)

    def __init__(self) -> None:
        super().__init__("parking_node")
        for name, default in (("scenario", "parallel_hard"), ("planner", "hybrid_astar_c2f"), ("seed", 0),
                              ("smooth", True), ("dt", 0.1), ("repo", ""), ("obstacle_source", "gazebo"),
                              ("world_file", ""), ("world_name", "parking"), ("give_up", 0.0),
                              ("start_delay", 0.0), ("goal_mode", "yaml"), ("unknown_policy", "free")):
            self.declare_parameter(name, default)
        gp = self.get_parameter

        add_repo_to_path(gp("repo").value or None)
        from src.common.utils import set_seed
        from src.control.pure_pursuit import PurePursuitController
        from src.environment.parking_env import ParkingEnv
        from src.metrics import metrics as M
        from src.optimization.smoothing import smooth_path
        from src.planners import PLANNERS
        from src.vehicle.footprint import vehicle_polygon

        self.M, self.ParkingEnv, self.smooth_path = M, ParkingEnv, smooth_path
        self.vehicle_polygon = vehicle_polygon
        self.dt = float(gp("dt").value)
        self.give_up = float(gp("give_up").value)  # [s] sim time without a path -> FAIL (0 = wait forever)
        # [s] sim time to stand still after the first odometry, so the GUI has loaded the scene
        # before the car starts to move (WSL needs a few seconds to show the Gazebo window)
        self.start_delay = float(gp("start_delay").value)
        self.t_first_odom: float | None = None
        self.t_waiting: float | None = None
        self.fail_reason = ""
        self.smooth = bool(gp("smooth").value)
        self.planner_name = gp("planner").value
        seed = int(gp("seed").value)
        set_seed(seed)
        self.task = ParkingEnv.from_scenario(gp("scenario").value)  # bounds, goal, slot, margin, params
        self.env = self.task
        # nose-in / tail-in: "yaml" = what the scenario says (goal_mode: auto|fixed, default fixed)
        cfg = self._scenario_cfg(gp("scenario").value)
        mode = gp("goal_mode").value
        self.goal_auto = mode == "auto" or (mode == "yaml" and cfg.get("goal_mode") == "auto")
        kind = cfg.get("goal_kind")
        self.goal_labels = {"nose_in": ("nose-in", "tail-in"), "tail_in": ("tail-in", "nose-in")}.get(
            kind, ("scenario goal", "flipped goal"))
        self.goal = self.task.goal  # the goal in use (may become the flipped one)
        self.base_goal = self.task.goal  # the scenario goal, possibly refined (_refine_goal)
        self.goal_shift = 0.0
        self.goal_log: list = []  # (sim time, goal) whenever the goal in use changes (video)
        self._shift_candidate = (0.0, 0.0)  # (shift, sim time since which it has been measured)
        self.t_yield: float | None = None  # sim time of the emergency stop being waited out
        self.t_clear: float | None = None  # since when the path has been clear while yielding
        self.params = self.task.params
        self.planner = PLANNERS[self.planner_name](seed=seed)
        self.source = gp("obstacle_source").value
        if self.source == "lidar" and hasattr(getattr(self.planner, "config", None), "coarse_min_clearance"):
            # The lidar map draws every obstacle 0-0.1 m too large (0.1 m cells), so coarse paths
            # that keep 0.2-0.25 m in reality measure ~0.149 m on the map and the default 0.15 m
            # gate rejected them: a fine search from scratch (median 2.7 s, up to 9 s, the car
            # standing still). Gate = the safety margin (0.10 m): median 0.42 s, max 0.8 s, same
            # true clearance (0.25 m) on four approach runs.
            self.planner.config.coarse_min_clearance = self.LIDAR_COARSE_MIN_CLEARANCE
        self.controller = PurePursuitController(params=self.params)

        self.world = None
        self.lidar = None
        self.truth_env = None  # lidar mode: the real world, for collisions and the result only
        self._pending_truth = None
        if self.source in ("gazebo", "lidar"):
            from parking_gz.world_obstacles import WorldObstacles
            world_file = gp("world_file").value
            if not world_file:
                raise ValueError(f"obstacle_source={self.source} needs the world_file parameter")
            self.world = WorldObstacles(gp("world_name").value, world_file, self.task.bounds)
            self.env = None  # built from the first world snapshot, never from the YAML obstacles
            self._pending = None  # (env, description) prepared by a worker thread
            self._pending_lock = threading.Lock()
            self._n_world_versions = 0
            if self.source == "gazebo":
                self.world.start(self._on_world_change, period=self.WORLD_CHECK_PERIOD)
            else:
                from parking_gz.lidar_obstacles import LidarGridObstacles
                from nav_msgs.msg import OccupancyGrid
                self.unknown_policy = gp("unknown_policy").value
                self.world.start(self._on_truth_change, period=self.WORLD_CHECK_PERIOD)
                from parking_gz.common import LIDAR
                # the blind ring is centred on the sensor (LIDAR.x ahead of the rear axle)
                self.lidar = LidarGridObstacles(self.task.bounds, self.unknown_policy, lambda: self.state,
                                                LIDAR.x, period=0.1)
                self.create_subscription(OccupancyGrid, "/mapping/grid", self.lidar.on_grid,
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.lidar.start(self._on_lidar_change)
                # reactive safety layer on the LIVE scan (no map latency), see _imminent_obstacle
                from sensor_msgs.msg import PointCloud2
                self.t_lidar_first = None  # wall time of the first lidar map
                self.scan_xy = {}  # newest car-height points per sensor (roof + bumper lidars)
                from parking_gz.common import CORNER_LIDARS
                for topic in ("/mapping/scan", *(f"/mapping/scan_{c.name}" for c in CORNER_LIDARS)):
                    self.create_subscription(PointCloud2, topic, lambda m, k=topic: self._on_scan(m, k), 5)
                self.estops = 0
        elif self.source != "yaml":
            raise ValueError(f"unknown obstacle_source '{self.source}' (gazebo | yaml | lidar)")

        # ---- ROS I/O
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = {k: self.create_publisher(Float64, f"/ego/{k}", 10)
                        for k in ("steer_fl", "steer_fr", "wheel_rl", "wheel_rr")}
        self.pub_plan = self.create_publisher(PathMsg, "/parking/planned_path", latched)
        self.pub_driven = self.create_publisher(PathMsg, "/parking/driven_path", 10)
        self.pub_scene = self.create_publisher(MarkerArray, "/parking/scene", latched)
        self.pub_ego = self.create_publisher(MarkerArray, "/parking/ego", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/ego/odom", self._on_odom, 20)

        # ---- run state
        self.mode = "wait_world"  # wait_world -> driving <-> waiting_path -> done
        self.state: tuple[float, float, float] | None = None
        self.ref = None
        self.plan_dist = 0.0
        self.seg_seen = 0
        self.last_choice = None  # nose-in / tail-in label chosen by the last successful plan
        self.ref_idx = 0
        self.driven: list[tuple[float, float, float, int]] = []
        self.driven_msg = PathMsg()
        self.driven_msg.header.frame_id = FRAME
        self.collided = False
        self.t_start: float | None = None
        self.t_retry = -1e9
        self.last_cmd = (0.0, 0.0)
        self.replans: list[tuple[str, float, bool]] = []  # (reason, planning ms, success)
        self.plan_margin = self.task.safety_margin
        self.plan_log: list = []  # (reason, start pose, margin, path, sim time) of every plan, for the trace
        self.events: list = []  # (sim time, kind) -- emergency stops, blocked paths, failed plans (video)
        self.get_logger().info(f"obstacles from: {self.source}")
        self.create_timer(self.dt, self._tick)

    # ================================================================== callbacks
    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose
        self.state = (p.position.x, p.position.y, _yaw_from_quat(p.orientation))
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = FRAME
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y = self.state[0], self.state[1]
        tf.transform.rotation = p.orientation
        self.tf.sendTransform(tf)

    def _on_scan(self, msg, key: str) -> None:
        """Live lidar scan in the map frame (lidar_mapper): keep the car-height points."""
        import numpy as np
        pts = np.frombuffer(msg.data, dtype=np.float32).reshape(-1, 4)
        self.scan_xy[key] = pts[pts[:, 3] == 1.0][:, :2].copy()  # class 1 = obstacle band

    def _imminent_obstacle(self, state) -> bool:
        """Safety layer: is a live car-height lidar point on the next ESTOP_LOOKAHEAD m of the
        planned path? Independent of the map (which lags by a few hundred ms); only the path
        ahead is checked, so known obstacles beside a collision-free path never trigger it."""
        import numpy as np
        import shapely
        if not self.scan_xy or self.ref is None:
            return False
        pts = np.concatenate(list(self.scan_xy.values()))
        pts = pts[np.hypot(pts[:, 0] - state[0], pts[:, 1] - state[1]) < 8.0]
        if len(pts) == 0:
            return False
        # at least ESTOP_LOOKAHEAD, more at speed: braking distance (max_accel) + 0.4 s of reaction
        # (map / scan latency) + 0.5 m (1.5 m/s on the straight approach -> 2.2 m)
        v = abs(self.controller.current_speed)
        look = max(self.ESTOP_LOOKAHEAD, v * v / (2 * self.params.max_accel) + 0.4 * v + 0.5)
        ahead, s, i = [], 0.0, self.ref_idx
        while i + 1 < len(self.ref) and s < look:
            s += math.hypot(self.ref[i + 1][0] - self.ref[i][0], self.ref[i + 1][1] - self.ref[i][1])
            i += 1
            if i % 2 == 0:
                ahead.append(self.ref[i])
        if not ahead:
            return False
        zone = shapely.union_all([self.vehicle_polygon(p[:3], self.params, 0.05) for p in ahead])
        return bool(shapely.contains_xy(zone, pts[:, 0], pts[:, 1]).any())

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self) -> None:
        if self.state is None:
            return
        now, state = self._now(), self.state
        self._publish_ego(state)

        if self.mode == "done":
            self._send(0.0, self.last_cmd[1])
            return

        if self.world is not None and self.world.error:
            self.get_logger().error(self.world.error)
            self.fail_reason = "wrong world"
            self._finish(now)
            return
        changed = self._update_world(now)
        if self.mode == "wait_world":
            if self.t_first_odom is None:
                self.t_first_odom = now
                if self.start_delay > 0:
                    self.get_logger().info(f"waiting {self.start_delay:.0f} s before starting (start_delay)")
            # lidar mode: let the map accumulate first (the first grid may hold one bumper scan only)
            map_young = self.source == "lidar" and (self.t_lidar_first is None
                                                    or time.monotonic() - self.t_lidar_first < self.MAP_WARMUP)
            if (self.env is None or (self.source == "lidar" and self.truth_env is None) or map_young
                    or now - self.t_first_odom < self.start_delay):
                self._send(0.0, 0.0)
                return
            self._publish_scene()
            self.t_start = now
            self._refine_goal(now, state, replan=False)
            self._replan("initial", state)
            return
        if now - (self.t_start or now) > self.MAX_TIME:
            self.get_logger().error("time limit reached")
            self.fail_reason = "time limit"
            self._finish(now)
            return

        # also while waiting for a path: the car stands still, so the map may never change again
        # and a measured shift would never get past GOAL_STABLE
        if (changed or self.mode == "waiting_path") and self._refine_goal(now, state):
            return
        if self.mode == "yielding":
            self._send(0.0, self.last_cmd[1])
            if self._imminent_obstacle(state) or self._remaining_blocked(state):
                self.t_clear = None
            elif self.t_clear is None:
                self.t_clear = now
            if self.t_clear is not None and now - self.t_clear >= self.YIELD_CLEAR:
                self.get_logger().info(f"path clear again after {now - self.t_yield:.1f} s -> driving on")
                self.events.append((round(now, 3), "resume"))
                self.controller.reset()
                self.mode = "driving"
            elif now - self.t_yield > self.YIELD_MAX:
                self.get_logger().warn(f"still blocked after {self.YIELD_MAX:.0f} s -> re-plan")
                self._replan("blocked_yield", state)
            return
        if self.mode == "waiting_path":
            self._send(0.0, self.last_cmd[1])
            if self.t_waiting is None:
                self.t_waiting = now
            if self.give_up > 0 and now - self.t_waiting > self.give_up:
                self.fail_reason = "no path"
                self._finish(now)
                return
            if changed or now - self.t_retry > self.RETRY_PERIOD:
                self.t_retry = now
                self._replan("retry", state, quiet=not changed)
            return

        # ---- driving
        if self.lidar is not None and self._imminent_obstacle(state):
            self.estops += 1
            self.events.append((round(now, 3), "estop"))
            self.get_logger().warn("EMERGENCY STOP: live lidar points on the next "
                                   f"{self.ESTOP_LOOKAHEAD} m of the path -> yield (wait for it to clear)")
            self._send(0.0, self.last_cmd[1])
            self.controller.reset()
            self.mode, self.t_yield, self.t_clear = "yielding", now, None
            return
        if changed and self._remaining_blocked(state):
            self.events.append((round(now, 3), "blocked"))
            self.get_logger().warn("path blocked by a changed obstacle -> stop and re-plan")
            self._send(0.0, self.last_cmd[1])
            self._replan("path_blocked", state)
            return

        v, steer = self.controller.step(state, self.ref, self.dt)
        self._send(v, steer)
        # standing still (v == 0, e.g. while switching gear) keeps the previous direction,
        # otherwise every stop in reverse would count as two extra gear changes
        direction = (1 if v > 0 else -1) if v != 0 else (self.driven[-1][3] if self.driven else self.ref[0][3])
        if self.driven:
            self.plan_dist += math.hypot(state[0] - self.driven[-1][0], state[1] - self.driven[-1][1])
        self.driven.append((*state, direction))
        self._append_driven(state)
        self._advance_ref_idx(state)
        off = self._off_path(state)
        seg_now = getattr(self.controller, "_seg", 0)
        if off is None and seg_now != self.seg_seen:  # gear change: the next leg starts where the plan says?
            self.seg_seen = seg_now
            segs = getattr(self.controller, "_segments", [])
            if 0 < seg_now < len(segs) and len(segs[seg_now]):
                x, y, yaw = segs[seg_now][0]
                lat = math.hypot(state[0] - x, state[1] - y)
                dyaw = abs(math.atan2(math.sin(state[2] - yaw), math.cos(state[2] - yaw)))
                if lat > self.GEAR_LAT or dyaw > self.GEAR_YAW:
                    off = (lat, dyaw)
        if off is not None and not self._eval_env().is_collision(state, margin=0.0):
            lat, dyaw = off
            self.events.append((round(now, 3), "off_path"))
            self.get_logger().warn(f"OFF PATH: {lat:.2f} m / {math.degrees(dyaw):.1f} deg from the plan "
                                   f"(limits {self.OFF_PATH_LAT} m / {math.degrees(self.OFF_PATH_YAW):.0f} deg) "
                                   "-> stop and re-plan from here")
            self._send(0.0, self.last_cmd[1])
            self._replan("off_path", state)
            return

        if self._eval_env().is_collision(state, margin=0.0):
            self.collided = True
            fp = self.vehicle_polygon(state, self.params, 0.0)
            hit = [f"{n} {tuple(round(v, 2) for v in p.bounds)}" for n, p in
                   getattr(self._eval_env(), "truth_named", []) if p.intersects(fp)]
            self.get_logger().warn(f"COLLISION at x={state[0]:.2f} y={state[1]:.2f} with {hit or 'workspace bounds'}")
            self._finish(now)
        elif self.controller.is_finished(state, self.ref):
            self._finish(now)

    # ================================================================== world / planning
    @staticmethod
    def _scenario_cfg(scenario: str) -> dict:
        import yaml
        from pathlib import Path
        from src.common.utils import SCENARIO_DIR
        p = Path(scenario) if scenario.endswith((".yaml", ".yml")) else SCENARIO_DIR / f"{scenario}.yaml"
        return yaml.safe_load(p.read_text(encoding="utf-8")) or {}

    def _make_env(self, polygons):
        t = self.task
        env = self.ParkingEnv(
            bounds=t.bounds, obstacles=list(polygons), start=t.start, goal=self.goal,
            spot=t.spot, name=t.name, scenario_type=t.scenario_type, difficulty=t.difficulty,
            safety_margin=t.safety_margin, params=t.params)
        env.is_collision(t.goal)  # builds the clearance grid now (~0.1 s), not in the next tick
        return env

    def _on_world_change(self, obstacles) -> None:
        """Polling thread: build the new planning environment off the control loop."""
        env = self._make_env(poly for _, poly in obstacles)
        with self._pending_lock:
            self._pending = (env, ", ".join(name for name, _ in obstacles))

    def _on_truth_change(self, obstacles) -> None:
        """Lidar mode: the real world, used only to judge collisions and the result."""
        env = self._make_env(poly for _, poly in obstacles)
        env.truth_named = list(obstacles)  # (name, polygon): which model a collision was with
        with self._pending_lock:
            self._pending_truth = env

    def _on_lidar_change(self, polygons) -> None:
        """Lidar mode: planning environment from the occupancy grid. The car's own footprint is
        removed from the obstacles: it physically stands there, so anything the map shows inside
        it is a quantisation artefact (0.1 m cells) -- without this, stopping close to a parked
        car could make the planner see the start in collision and refuse to plan."""
        state = self.state
        if state is not None:
            me = self.vehicle_polygon(state, self.params, 0.02)
            polygons = [g for p in polygons for g in getattr(p.difference(me), "geoms", [p.difference(me)])
                        if not g.is_empty and g.area > 1e-4]
        env = self._make_env(polygons)
        if self.t_lidar_first is None:
            self.t_lidar_first = time.monotonic()
        area = sum(p.area for p in polygons)
        with self._pending_lock:
            self._pending = (env, f"lidar map: {len(polygons)} blocked regions, {area:.0f} m2 "
                                  f"(unknown = {self.unknown_policy})")

    def _eval_env(self):
        """The environment collisions / results are judged in (the real world)."""
        return self.truth_env if self.source == "lidar" else self.env

    def _update_world(self, now: float) -> bool:
        """Swap in an environment prepared by a worker thread. Returns True if the planning
        world changed after the first snapshot."""
        if self.world is None:
            return False
        with self._pending_lock:
            pending, self._pending = self._pending, None
            truth, self._pending_truth = self._pending_truth, None
        if truth is not None:
            self.truth_env = truth
        if pending is None:
            return False
        self.env, desc = pending
        self._n_world_versions += 1
        first = self._n_world_versions == 1
        if self.source != "lidar" or first or self._n_world_versions % 10 == 0:
            self.get_logger().info(("world obstacles: " if first else "world changed -> obstacles: ") + desc)
        self._publish_scene()
        return not first

    def _remaining_blocked(self, state) -> bool:
        rest = self.ref[self.ref_idx:]
        if not rest:
            return False
        # judge the path with the margin it was planned with: a path found with a relaxed start
        # margin (car stopped close to an obstacle) would otherwise be "blocked" at every map
        # update -> stop, same plan, blocked again ... (livelock seen with 5 Hz lidar maps)
        env, old = self.env, self.env.safety_margin
        env.safety_margin = min(old, self.plan_margin)
        try:
            return not env.is_path_collision_free(rest)
        finally:
            env.safety_margin = old

    def _goal_gaps(self, goal):
        """Free distance ahead of / behind the goal footprint along the refining axis u, in the
        planning map (inf = nothing within GOAL_REACH). Returns (ahead, behind, u, measured strip)."""
        import numpy as np
        from shapely.geometry import Polygon
        p = self.params
        x, y, yaw = goal
        c = np.array([x + p.center_offset * math.cos(yaw), y + p.center_offset * math.sin(yaw)])
        if self.task.scenario_type == "parallel":  # neighbours in front / behind
            u, half_u, half_v = np.array([math.cos(yaw), math.sin(yaw)]), p.length / 2, p.width / 2
        else:  # neighbours left / right
            u, half_u, half_v = np.array([-math.sin(yaw), math.cos(yaw)]), p.width / 2, p.length / 2
        v = np.array([-u[1], u[0]])
        hu, hv = half_u + self.GOAL_REACH, half_v - 0.05
        strip = Polygon([c + a * hu * u + b * hv * v for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
        ahead = behind = math.inf
        for poly in self.env.obstacles:
            if not poly.intersects(strip):
                continue
            inter = poly.intersection(strip)
            for g in getattr(inter, "geoms", [inter]):
                if g.is_empty or not hasattr(g, "exterior"):
                    continue
                s = (np.asarray(g.exterior.coords) - c) @ u
                if ((np.array(g.centroid.coords[0]) - c) @ u) > 0:
                    ahead = min(ahead, float(s.min()) - half_u)
                else:
                    behind = min(behind, float(-s.max()) - half_u)
        # the part that must have been seen: the goal footprint and the free room up to the nearest
        # obstacle on each side -- not the whole strip: behind the neighbours (deep in the stalls of a
        # lot) the lidar never sees, and with the whole strip the goal was never refined (random
        # perpendicular lot, neighbour over the line: "goal in collision" until the run gave up)
        ra, rb = half_u + min(max(ahead, 0.0), self.GOAL_REACH), half_u + min(max(behind, 0.0), self.GOAL_REACH)
        seen = Polygon([c + ra * u + hv * v, c + ra * u - hv * v, c - rb * u - hv * v, c - rb * u + hv * v])
        return ahead, behind, (float(u[0]), float(u[1])), seen

    def _refine_goal(self, now: float, state, replan: bool = True) -> bool:
        """Centre the goal in the measured gap if a neighbour is too close (see GOAL_CLEAR_MIN).
        Always measured from the scenario's goal, so repeated map updates never accumulate.
        Returns True if it re-planned."""
        if self.source != "lidar" or self.env is None:
            return False
        if math.hypot(state[0] - self.base_goal[0], state[1] - self.base_goal[1]) < self.GOAL_FREEZE:
            return False
        from parking_gz.goal_select import refine_shift
        ahead, behind, u, strip = self._goal_gaps(self.task.goal)
        if self.lidar.known_fraction(strip) < self.GOAL_KNOWN:
            self._shift_candidate = (self.goal_shift, now)
            return False  # not seen well enough: unknown cells would count as free room
        shift = refine_shift(ahead, behind, self.GOAL_CLEAR_MIN, self.GOAL_IMBALANCE, self.GOAL_SHIFT_MAX)
        if abs(shift - self._shift_candidate[0]) >= 0.05:
            self._shift_candidate = (shift, now)
        if now - self._shift_candidate[1] < self.GOAL_STABLE or abs(shift - self.goal_shift) < 0.05:
            return False
        gx, gy, gyaw = self.task.goal
        self.base_goal = (gx + shift * u[0], gy + shift * u[1], gyaw)
        self.goal_shift = shift
        self.events.append((round(now, 3), "goal_shift", round(shift, 3)))
        self.get_logger().warn(f"GOAL REFINED: measured gap ahead {ahead:.2f} m / behind {behind:.2f} m of the "
                               f"given goal -> goal moved {shift:+.2f} m to the middle of the gap")
        if replan and self.mode in ("driving", "waiting_path"):
            self._send(0.0, self.last_cmd[1])
            self._replan("goal_refined", state)
            return True
        return False

    def _off_path(self, state):
        """(lateral, heading error) if the car is off the active path segment beyond the limits
        (see OFF_PATH_*), else None. Compared with the controller's closest point on its current
        segment: a path that doubles back (gear change) cannot match the wrong leg."""
        if self.plan_dist < self.OFF_PATH_GRACE:
            return None
        segs = getattr(self.controller, "_segments", None)
        k, i = getattr(self.controller, "_seg", 0), getattr(self.controller, "_idx", 0)
        if not segs or k >= len(segs) or len(segs[k]) == 0:
            return None
        x, y, yaw = segs[k][min(i, len(segs[k]) - 1)]
        lat = math.hypot(state[0] - x, state[1] - y)
        dyaw = abs(math.atan2(math.sin(state[2] - yaw), math.cos(state[2] - yaw)))
        return (lat, dyaw) if lat > self.OFF_PATH_LAT or dyaw > self.OFF_PATH_YAW else None

    def _advance_ref_idx(self, state, window: int = 80) -> None:
        hi = min(len(self.ref), self.ref_idx + window)
        best = min(range(self.ref_idx, hi), key=lambda i: math.hypot(self.ref[i][0] - state[0],
                                                                      self.ref[i][1] - state[1]))
        self.ref_idx = best

    def _plan_margin(self, start) -> float:
        """Largest safety margin <= the scenario's at which ``start`` is free. After a stop next
        to an obstacle the inflated footprint may already touch it; planning must still be able
        to leave (same idea as ``ReplanningExecutor._plan_margin`` in the repo)."""
        env, margin = self.env, self.env.safety_margin
        if margin <= 0.0 or not env.is_collision(start) or env.is_collision(start, margin=0.0):
            return margin
        while margin > 0.0 and env.is_collision(start, margin=margin):
            margin = max(0.0, round(margin - 0.02, 9))
        return margin

    def _replan(self, reason: str, start, quiet: bool = False) -> None:
        from parking_gz.goal_select import describe, plan_best

        env = self.env
        t0 = time.perf_counter()
        margin, old = self._plan_margin(start), env.safety_margin
        env.safety_margin = margin
        try:  # always from the scenario's goal: the choice nose-in / tail-in is made anew each time
            # the option chosen last time first: seen (random perpendicular seed 13) tail-in timed out
            # (10 s) at every re-plan before nose-in was found in ~2 s -- the car stood still meanwhile
            best, options = plan_best(self.planner, start, self.base_goal, env, self.goal_labels, self.goal_auto,
                                      self.smooth_path if self.smooth else None, self.M,
                                      first=self.last_choice, parallel=self.PARALLEL_OPTIONS)
        finally:
            env.safety_margin = old
        ms = (time.perf_counter() - t0) * 1000.0
        self.replans.append((reason, ms, best is not None))
        if best is not None:
            self.last_choice = best.label
        if best is None:
            if self.mode != "waiting_path" or not quiet:
                self.get_logger().error(f"[{reason}] {self.planner_name}: {describe(options)} ({ms:.0f} ms) -> "
                                        "waiting for the world to change")
            self.mode = "waiting_path"
            return
        path = best.path
        if best.goal != self.goal:  # switched between nose-in and tail-in, or refined
            self.goal = best.goal
            env.set_goal(best.goal)
            self._publish_scene()
        if not self.goal_log or self.goal_log[-1][1] != list(self.goal):
            self.goal_log.append((round(self._now(), 3), [round(v, 4) for v in self.goal]))
        self.ref, self.ref_idx, self.mode, self.t_waiting = path, 0, "driving", None
        self.plan_dist = 0.0  # distance driven on this plan (OFF_PATH_GRACE)
        self.seg_seen = 0  # the controller's segment index last checked (gear change check)
        self.plan_margin = margin  # the margin this path was planned with (see _remaining_blocked)
        self.plan_log.append((reason, tuple(start), margin, path, round(self._now(), 3)))
        self.controller.reset()
        relaxed = f", start margin relaxed to {margin:.2f} m" if margin < old else ""
        choice = f" | chose {best.label} ({describe(options)})" if self.goal_auto else ""
        self.get_logger().info(
            f"[{reason}] {self.planner_name}: path in {ms:.0f} ms, length {self.M.path_length(path):.2f} m, "
            f"{self.M.gear_changes(path)} gear changes{relaxed}{choice}")
        self.pub_plan.publish(self._path_msg(path))

    # ================================================================== actuation / result
    def _send(self, v: float, steer: float) -> None:
        self.last_cmd = (v, steer)
        sl, sr, wl, wr = ackermann_commands(v, steer, self.params.wheelbase)
        for key, val in (("steer_fl", sl), ("steer_fr", sr), ("wheel_rl", wl), ("wheel_rr", wr)):
            self.pub_cmd[key].publish(Float64(data=float(val)))

    def _finish(self, now: float) -> None:
        self.mode = "done"
        self._send(0.0, self.last_cmd[1])
        M, final = self.M, self.state
        env = self._eval_env() or self.env  # the real world (lidar mode: not the car's map)
        pos_err, yaw_err = M.final_errors(final, self.goal)
        ok = (not self.collided) and (not self.fail_reason) and pos_err <= 0.1 and yaw_err <= 3.0
        rms = M.rms_tracking_error([d[:3] for d in self.driven], self.ref) if self.ref and self.driven else math.nan
        if not ok and not self.fail_reason:
            self.fail_reason = "collision" if self.collided else "goal tolerance"
        n_re = sum(1 for r, _, _ in self.replans if r != "initial")
        plan_ms = sum(ms for _, ms, _ in self.replans)
        self.get_logger().info(
            "RESULT " + ("SUCCESS" if ok else f"FAIL ({self.fail_reason})")
            + f" | pos err {pos_err:.3f} m, yaw err {yaw_err:.2f} deg"
            + f" | collision {self.collided} | min clearance {M.min_clearance_along(self.driven, env):.2f} m"
            + f" | RMS tracking {rms:.3f} m (last plan) | gear changes {M.gear_changes(self.driven)}"
            + f" | time {now - (self.t_start or now):.1f} s (sim) | replans {n_re}, planning {plan_ms:.0f} ms total"
            + (f" | goal refined {self.goal_shift:+.2f} m" if self.goal_shift else "")
            + f" | obstacles: {self.source}"
            + (f" (unknown = {self.unknown_policy}, emergency stops {self.estops})" if self.source == "lidar" else ""))
        self._save_trace(ok, env)

    def _save_trace(self, ok: bool, env) -> None:
        """Run trace for failure analysis: driven poses (sim time), every plan with the pose it
        started from, and the obstacles of the judging world at the end.
        -> ~/parking_gz_results/runs/<scenario>_<obstacles>_<time>.json"""
        import json
        from datetime import datetime
        from pathlib import Path
        try:
            out = Path.home() / "parking_gz_results" / "runs"
            out.mkdir(parents=True, exist_ok=True)
            name = Path(str(self.task.name)).stem
            f = out / f"{name}_{self.source}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
            f.write_text(json.dumps({
                "scenario": str(self.task.name), "obstacles": self.source, "success": ok, "fail_reason": self.fail_reason,
                "goal": list(self.goal), "driven": [[round(v, 4) for v in d] for d in self.driven],
                "plans": [{"reason": r, "start": [round(v, 4) for v in s], "margin": m, "t": tp,
                           "path": [[round(v, 4) for v in q] for q in path]} for r, s, m, path, tp in self.plan_log],
                "events": self.events,
                "goals": self.goal_log, "goal_given": list(self.task.goal), "goal_shift": self.goal_shift,
                "world": [list(map(list, p.exterior.coords)) for p in env.obstacles if hasattr(p, "exterior")],
            }))
            self.get_logger().info(f"trace: {f}")
        except Exception as e:  # noqa: BLE001 -- never let the trace break the result
            self.get_logger().warn(f"trace not saved: {e}")

    # ================================================================== visualisation
    def _path_msg(self, path) -> PathMsg:
        msg = PathMsg()
        msg.header.frame_id = FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.poses = [self._pose(x, y, yaw) for x, y, yaw, *_ in path]
        return msg

    def _pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = FRAME
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        qx, qy, qz, qw = _quat_from_yaw(yaw)
        ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        return ps

    def _append_driven(self, state) -> None:
        self.driven_msg.header.stamp = self.get_clock().now().to_msg()
        self.driven_msg.poses.append(self._pose(*state))
        self.pub_driven.publish(self.driven_msg)

    def _polygon_marker(self, ns: str, mid: int, poly, color: ColorRGBA, width: float = 0.05,
                        z: float = 0.02) -> Marker:
        m = Marker()
        m.header.frame_id = FRAME
        # LINE_LIST (segment pairs): a geometry may come in several parts (a lidar obstacle's
        # inflated margin was a MultiPolygon -> no .exterior -> the node crashed, seen 2026-12-12)
        m.ns, m.id, m.type, m.action = ns, mid, Marker.LINE_LIST, Marker.ADD
        m.scale.x, m.color = width, color
        m.pose.orientation.w = 1.0
        for part in getattr(poly, "geoms", [poly]):
            if part.is_empty or not hasattr(part, "exterior"):
                continue
            c = list(part.exterior.coords)
            for (x0, y0), (x1, y1) in zip(c, c[1:]):
                m.points += [Point(x=float(x0), y=float(y0), z=z), Point(x=float(x1), y=float(y1), z=z)]
        return m

    def _publish_scene(self) -> None:
        from shapely.geometry import box

        env = self.env
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr = MarkerArray(markers=[clear])
        arr.markers.append(self._polygon_marker("bounds", 0, box(*env.bounds), _color(0.8, 0.8, 0.8), 0.08))
        for i, obs in enumerate(env.obstacles):
            arr.markers.append(self._polygon_marker("obstacles", i, obs, _color(0.9, 0.3, 0.3), 0.06))
            if env.safety_margin > 0:
                arr.markers.append(self._polygon_marker(
                    "margin", i, obs.buffer(env.safety_margin, join_style=2), _color(0.9, 0.3, 0.3, 0.35), 0.02))
        if env.spot is not None:
            arr.markers.append(self._polygon_marker("spot", 0, env.spot.polygon, _color(1.0, 0.85, 0.1), 0.06))
        goal = self.vehicle_polygon(env.goal, env.params)  # real (non-inflated) footprint at the goal
        arr.markers.append(self._polygon_marker("goal", 0, goal, _color(0.2, 0.9, 0.3), 0.04))
        self.pub_scene.publish(arr)

    def _publish_ego(self, state) -> None:
        judge = self._eval_env()
        if self.env is None or judge is None:
            return
        crash = judge.is_collision(state, margin=0.0)
        col = _color(1.0, 0.1, 0.1) if crash else (
            _color(1.0, 0.55, 0.0) if self.last_cmd[0] < 0 else _color(0.1, 0.5, 1.0))
        arr = MarkerArray()
        arr.markers.append(self._polygon_marker("ego", 0, self.vehicle_polygon(state, self.params), col, 0.07, 0.05))
        if self.env.safety_margin > 0:
            arr.markers.append(self._polygon_marker(
                "ego", 1, self.vehicle_polygon(state, self.params, self.env.safety_margin),
                _color(col.r, col.g, col.b, 0.35), 0.02, 0.05))
        self.pub_ego.publish(arr)

    def close(self) -> None:
        if self.world is not None:
            self.world.close()
        if self.lidar is not None:
            self.lidar.close()


def main(args=None) -> None:
    # Own SIGINT/SIGTERM handling: rclpy's default handler raises KeyboardInterrupt wherever
    # the main thread is, which can be inside a C++ message conversion -> RuntimeError traceback.
    stop = {"flag": False}

    def _request_stop(*_):
        stop["flag"] = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)
    node = ParkingNode()
    code = 0
    try:
        while rclpy.ok() and not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    except Exception:  # noqa: BLE001 -- os._exit below would otherwise swallow the traceback
        import traceback
        traceback.print_exc()
        code = 1
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
        # gz-transport keeps background threads alive; do not hang on interpreter exit
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)


if __name__ == "__main__":
    main()
