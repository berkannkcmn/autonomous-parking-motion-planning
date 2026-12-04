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
    MAX_TIME = 600.0  # [s] give up (sim time)

    def __init__(self) -> None:
        super().__init__("parking_node")
        for name, default in (("scenario", "parallel_hard"), ("planner", "hybrid_astar_c2f"), ("seed", 0),
                              ("smooth", True), ("dt", 0.1), ("repo", ""), ("obstacle_source", "gazebo"),
                              ("world_file", ""), ("world_name", "parking"), ("give_up", 0.0),
                              ("start_delay", 0.0), ("goal_mode", "yaml")):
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
        self.params = self.task.params
        self.planner = PLANNERS[self.planner_name](seed=seed)
        self.controller = PurePursuitController(params=self.params)

        self.source = gp("obstacle_source").value
        self.world = None
        if self.source == "gazebo":
            from parking_gz.world_obstacles import WorldObstacles
            world_file = gp("world_file").value
            if not world_file:
                raise ValueError("obstacle_source=gazebo needs the world_file parameter")
            self.world = WorldObstacles(gp("world_name").value, world_file, self.task.bounds)
            self.env = None  # built from the first world snapshot, never from the YAML obstacles
            self._pending = None  # (env, obstacle names) prepared by the polling thread
            self._pending_lock = threading.Lock()
            self._n_world_versions = 0
            self.world.start(self._on_world_change, period=self.WORLD_CHECK_PERIOD)
        elif self.source != "yaml":
            raise ValueError(f"unknown obstacle_source '{self.source}' (gazebo | yaml)")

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
        self.ref_idx = 0
        self.driven: list[tuple[float, float, float, int]] = []
        self.driven_msg = PathMsg()
        self.driven_msg.header.frame_id = FRAME
        self.collided = False
        self.t_start: float | None = None
        self.t_retry = -1e9
        self.last_cmd = (0.0, 0.0)
        self.replans: list[tuple[str, float, bool]] = []  # (reason, planning ms, success)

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
            if self.env is None or now - self.t_first_odom < self.start_delay:
                self._send(0.0, 0.0)
                return
            self._publish_scene()
            self.t_start = now
            self._replan("initial", state)
            return
        if now - (self.t_start or now) > self.MAX_TIME:
            self.get_logger().error("time limit reached")
            self.fail_reason = "time limit"
            self._finish(now)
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
        if changed and self._remaining_blocked(state):
            self.get_logger().warn("path blocked by a changed obstacle -> stop and re-plan")
            self._send(0.0, self.last_cmd[1])
            self._replan("path_blocked", state)
            return

        v, steer = self.controller.step(state, self.ref, self.dt)
        self._send(v, steer)
        # standing still (v == 0, e.g. while switching gear) keeps the previous direction,
        # otherwise every stop in reverse would count as two extra gear changes
        direction = (1 if v > 0 else -1) if v != 0 else (self.driven[-1][3] if self.driven else self.ref[0][3])
        self.driven.append((*state, direction))
        self._append_driven(state)
        self._advance_ref_idx(state)

        if self.env.is_collision(state, margin=0.0):
            self.collided = True
            self.get_logger().warn(f"COLLISION at x={state[0]:.2f} y={state[1]:.2f}")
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

    def _on_world_change(self, obstacles) -> None:
        """Polling thread: build the new planning environment off the control loop."""
        t = self.task
        env = self.ParkingEnv(
            bounds=t.bounds, obstacles=[poly for _, poly in obstacles], start=t.start, goal=self.goal,
            spot=t.spot, name=t.name, scenario_type=t.scenario_type, difficulty=t.difficulty,
            safety_margin=t.safety_margin, params=t.params)
        env.is_collision(t.goal)  # builds the clearance grid now (~0.1 s), not in the next tick
        with self._pending_lock:
            self._pending = (env, [name for name, _ in obstacles])

    def _update_world(self, now: float) -> bool:
        """Swap in an environment prepared by the polling thread. Returns True if the world
        changed after the first snapshot."""
        if self.world is None:
            return False
        with self._pending_lock:
            pending, self._pending = self._pending, None
        if pending is None:
            return False
        self.env, names = pending
        self._n_world_versions += 1
        first = self._n_world_versions == 1
        self.get_logger().info(("world obstacles: " if first else "world changed -> obstacles: ") + ", ".join(names))
        self._publish_scene()
        return not first

    def _remaining_blocked(self, state) -> bool:
        rest = self.ref[self.ref_idx:]
        return bool(rest) and not self.env.is_path_collision_free(rest)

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
            best, options = plan_best(self.planner, start, self.task.goal, env, self.goal_labels, self.goal_auto,
                                      self.smooth_path if self.smooth else None, self.M)
        finally:
            env.safety_margin = old
        ms = (time.perf_counter() - t0) * 1000.0
        self.replans.append((reason, ms, best is not None))
        if best is None:
            if self.mode != "waiting_path" or not quiet:
                self.get_logger().error(f"[{reason}] {self.planner_name}: {describe(options)} ({ms:.0f} ms) -> "
                                        "waiting for the world to change")
            self.mode = "waiting_path"
            return
        path = best.path
        if best.goal != self.goal:  # switched between nose-in and tail-in
            self.goal = best.goal
            env.set_goal(best.goal)
            self._publish_scene()
        self.ref, self.ref_idx, self.mode, self.t_waiting = path, 0, "driving", None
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
        M, env, final = self.M, self.env, self.state
        pos_err, yaw_err = M.final_errors(final, env.goal)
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
            + f" | obstacles: {self.source}")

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
        m.ns, m.id, m.type, m.action = ns, mid, Marker.LINE_STRIP, Marker.ADD
        m.scale.x, m.color = width, color
        m.pose.orientation.w = 1.0
        m.points = [Point(x=float(x), y=float(y), z=z) for x, y in poly.exterior.coords]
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
        if self.env is None:
            return
        crash = self.env.is_collision(state, margin=0.0)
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
    try:
        while rclpy.ok() and not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
        # gz-transport keeps background threads alive; do not hang on interpreter exit
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
