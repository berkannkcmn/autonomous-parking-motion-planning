"""Scripted traffic: pedestrians and cars that move when the ego car comes near.

Scenario YAML::

    movers:
      - model: pedestrian_0          # a model of the world (world_gen: pedestrians:, parked_car_<i>)
        trigger: {near: [19.0, 8.0], dist: 11.0}   # starts once the moving ego is this close
        speed: 1.3                   # [m/s] along the polyline (ramped up over accel_time)
        accel_time: 0.5
        path: [[19.0, 12.5], [19.0, 6.5], [36.0, 6.5]]
        yaw_offset: 90.0             # [deg] model heading relative to the direction of travel

The models are static and are moved kinematically with ``/world/<w>/set_pose`` on sim time,
so their motion is the same in every run (it does not depend on the physics step). Their poses
reach the obstacle tracker (ground truth) through ``pose/info`` like any other model; the car's
own map only ever sees them through the lidar.
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Mover:
    def __init__(self, cfg: dict):
        self.model = cfg["model"]
        pts = np.array(cfg["path"], float)
        self.pts = pts
        seg = np.hypot(*np.diff(pts, axis=0).T)
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
        self.speed = float(cfg.get("speed", 1.3))
        self.ta = float(cfg.get("accel_time", 1.0))
        trig = cfg.get("trigger", {})
        self.near = trig.get("near", pts[0].tolist())
        self.dist = float(trig.get("dist", 10.0))
        self.yaw_offset = math.radians(float(cfg.get("yaw_offset", 0.0)))
        self.z = float(cfg.get("z", 0.0))
        self.t0: float | None = None
        self.done = False

    def arc(self, t: float) -> float:
        v, ta = self.speed, self.ta
        return v * t * t / (2 * ta) if t < ta else v * (t - ta / 2)

    def pose(self, t: float) -> tuple[float, float, float]:
        s = min(self.arc(t), self.s[-1])
        self.done = s >= self.s[-1]
        i = int(np.clip(np.searchsorted(self.s, s, side="right") - 1, 0, len(self.pts) - 2))
        f = (s - self.s[i]) / max(self.s[i + 1] - self.s[i], 1e-9)
        x, y = self.pts[i] + f * (self.pts[i + 1] - self.pts[i])
        d = self.pts[i + 1] - self.pts[i]
        return float(x), float(y), math.atan2(d[1], d[0]) + self.yaw_offset


class Traffic(Node):
    RATE = 20.0  # [Hz] of sim time

    def __init__(self) -> None:
        super().__init__("traffic")
        for name, default in (("scenario", ""), ("world_name", "parking")):
            self.declare_parameter(name, default)
        import yaml
        from pathlib import Path
        scen = self.get_parameter("scenario").value
        cfg = yaml.safe_load(Path(scen).read_text(encoding="utf-8")) if scen.endswith((".yaml", ".yml")) else {}
        self.movers = [Mover(m) for m in (cfg or {}).get("movers", [])]
        self.service = f"/world/{self.get_parameter('world_name').value}/set_pose"
        self.ego = None
        self.ego_prev = None
        if not self.movers:
            self.get_logger().info("no movers in the scenario")
            return
        from gz.transport13 import Node as GzNode
        self.gz = GzNode()
        self.create_subscription(Odometry, "/ego/odom", self._on_odom, 10)
        self.create_timer(1.0 / self.RATE, self._tick)
        self.get_logger().info(f"{len(self.movers)} movers: {', '.join(m.model for m in self.movers)}")

    def _on_odom(self, msg: Odometry) -> None:
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.ego = (p.x, p.y, math.hypot(v.x, v.y))

    def _set_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> None:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.gz.request(self.service, req, Pose, Boolean, 200)

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        for m in self.movers:
            if m.done:
                continue
            if m.t0 is None:
                if self.ego is None or self.ego[2] < 0.2:
                    continue
                if math.hypot(self.ego[0] - m.near[0], self.ego[1] - m.near[1]) > m.dist:
                    continue
                m.t0 = now
                self.get_logger().info(f"MOVER {m.model} starts at t={now:.2f} s")
            x, y, yaw = m.pose(now - m.t0)
            self._set_pose(m.model, x, y, m.z, yaw)
            if m.done:
                self.get_logger().info(f"MOVER {m.model} done at t={now:.2f} s")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Traffic()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - launch shut the context down mid-spin at the end of a run
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
