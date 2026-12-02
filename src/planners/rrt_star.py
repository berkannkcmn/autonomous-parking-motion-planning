"""RRT* planner with Reeds-Shepp steering.

Owner: Person B (implemented by Person A).

Tree of collision-free Reeds-Shepp (RS) edges, grown by random sampling, with the
RRT* choose-parent and rewire steps (Karaman & Frazzoli, 2011):

    1. Sample a pose: the target pose with probability ``goal_sample_rate``, a pose
       near the tree root with probability ``local_sample_rate`` (Gaussian), otherwise
       uniformly in the workspace. Colliding samples are rejected.
    2. Extend: the nearest node (Euclidean pre-filter, then RS length) is connected to
       the sample with its cheapest RS candidate. The edge is cut at ``max_extend``
       metres and at the first collision (the free prefix is kept), so the tree can
       creep out of narrow slots instead of discarding every blocked extension.
    3. Choose parent: among the near nodes (radius shrinking like (log n / n)^(1/3)),
       the cheapest collision-free full RS connection to the new pose. Candidates are
       tried in order of a lower bound (node cost + RS length) and pruned with it.
    4. Rewire: near nodes are re-parented through the new node when that is cheaper;
       cost changes are propagated to their subtrees.
    5. Connect: every new node tries a collision-free RS curve to the target pose
       (like the analytic expansion of Hybrid A*). The cheapest solution found until
       ``max_iterations`` / ``time_limit_s`` is returned.

Curvature: edges use ``curvature_scale`` (0.9) x the vehicle's maximum curvature, so the
tracking controller keeps some steering authority (see RRTStarConfig).

Cost (same weights as Hybrid A*): length * (back_cost if reversing in the FINAL path)
+ switch_back_cost per gear change, including the change at the junction of two edges.
Steering terms are omitted.

Search direction: like Hybrid A*, the tree is rooted at the GOAL by default and the
result is reversed (time-reversible kinematics). The tight end of a parking problem is
the slot; growing out of it and connecting to the open start with an RS curve is far
easier than hitting the slot from outside.

Statistics: ``last_stats`` is a ``PlanStats`` (as Hybrid A*); ``expansions`` counts
iterations, ``analytic_attempts`` counts target-connection attempts. ``seed`` makes
the run reproducible.

Reference: Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal
motion planning. IJRR, 30(7).

Written from the paper; not adapted from PythonRobotics.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from src.common.types import Path, State
from src.common.utils import wrap_angle
from src.environment.parking_env import ParkingEnv
from src.planners.hybrid_astar import PlanStats, reverse_path
from src.planners.reeds_shepp import RSPath, all_reeds_shepp_paths, reeds_shepp_length, sample_rs_path
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class RRTStarConfig:
    max_iterations: int = 3000
    goal_sample_rate: float = 0.1  # probability of sampling the target pose
    local_sample_rate: float = 0.2  # probability of sampling near the root
    local_sigma_xy: float = 1.5  # [m] std. dev. of local samples
    local_sigma_yaw: float = math.radians(30.0)  # [rad]
    connect_circle_dist: float = 10.0  # rewiring radius constant [m]
    max_near: int = 20  # at most this many near nodes (closest first)
    max_extend: float = 3.0  # [m] longest edge added by one extension
    min_extend: float = 0.2  # [m] shorter free prefixes are discarded
    max_candidates: int = 6  # RS candidates tried per connection (cheapest first)
    step_size: float = 0.1  # [m] Reeds-Shepp sampling step
    back_cost: float = 2.0  # reverse driving multiplier (as Hybrid A*)
    switch_back_cost: float = 10.0  # gear change penalty (as Hybrid A*)
    search_from_goal: bool = True  # grow the tree from the goal, reverse the result
    # Plan with curvature_scale * max_curvature. RS edges drive at full lock; with a
    # rate-limited steering a tracker has no authority left to correct errors there.
    # 5 seeds x 6 scenarios with Pure Pursuit: 1.0 -> 15/28 planned paths parked
    # (26/28 with the later steering-rate-aware controller), 0.9 -> 28/28 (both
    # controllers); 0.8 makes parallel_hard harder to plan (1/5 instead of 3/5).
    curvature_scale: float = 0.9
    time_limit_s: float | None = 10.0  # optional wall-clock limit


@dataclass
class _Node:
    pose: State
    parent: int  # -1 for the root
    cost: float
    first_dir: int  # direction of the first motion of the incoming edge (0 for the root)
    last_dir: int  # direction of the last motion of the incoming edge (0 for the root)
    edge_base: float  # incoming edge cost without the junction gear-change term
    edge: Path  # incoming edge samples, starting at the parent pose
    children: list[int] = field(default_factory=list)


class RRTStarPlanner:
    """Implements ``src.common.types.Planner``. Uses ``seed`` for reproducible sampling."""

    def __init__(
        self,
        config: RRTStarConfig | None = None,
        params: VehicleParams = DEFAULT_PARAMS,
        seed: int | None = None,
    ) -> None:
        self.config = config or RRTStarConfig()
        self.params = params
        self.seed = seed
        self.last_stats = PlanStats()
        self._penalised_dir = -1
        if not 0.0 < self.config.curvature_scale <= 1.0:
            raise ValueError("curvature_scale must be in (0, 1]")
        self._kappa = self.config.curvature_scale * params.max_curvature

    # ------------------------------------------------------------------ public
    def plan(self, start: State, goal: State, env: ParkingEnv) -> Path | None:
        t0 = time.perf_counter()
        stats = PlanStats()
        self.last_stats = stats
        path: Path | None = None
        if env.is_collision(start):
            stats.failure_reason = "start_in_collision"
        elif env.is_collision(goal):
            stats.failure_reason = "goal_in_collision"
        elif self.config.search_from_goal:
            self._penalised_dir = 1  # forward in the tree == reverse in the final path
            path = self._search(goal, start, env, stats, t0)
            path = reverse_path(path) if path is not None else None
        else:
            self._penalised_dir = -1
            path = self._search(start, goal, env, stats, t0)
        stats.time_ms = (time.perf_counter() - t0) * 1000.0
        stats.success = path is not None
        if stats.success:
            stats.failure_reason = ""
        return path

    # ----------------------------------------------------------------- helpers
    def _rs_cost(self, rs: RSPath) -> tuple[float, int, int]:
        """(cost without junction term, first direction, last direction)."""
        cfg = self.config
        radius = 1.0 / self._kappa
        cost, prev = 0.0, 0
        first = 0
        for seg in rs.lengths:
            d = 1 if seg > 0 else -1
            first = first or d
            cost += abs(seg) * radius * (cfg.back_cost if d == self._penalised_dir else 1.0)
            if prev and d != prev:
                cost += cfg.switch_back_cost
            prev = d
        return cost, first, prev

    def _junction(self, parent: _Node, first_dir: int) -> float:
        return self.config.switch_back_cost if parent.last_dir and first_dir != parent.last_dir else 0.0

    def _candidates(self, a: State, b: State, parent: _Node) -> list[tuple[float, RSPath, float, int, int]]:
        """RS candidates a -> b, cheapest first: (total edge cost, rs, base, first, last)."""
        out = []
        for rs in all_reeds_shepp_paths(a, b, self._kappa):
            base, first, last = self._rs_cost(rs)
            out.append((base + self._junction(parent, first), rs, base, first, last))
        out.sort(key=lambda c: c[0])
        return out[: self.config.max_candidates]

    def _sample(self, rs: RSPath, a: State) -> Path:
        return sample_rs_path(rs, a, self._kappa, self.config.step_size)

    @staticmethod
    def _free(path: Path, env: ParkingEnv) -> bool:
        return not any(env.is_collision((p[0], p[1], p[2])) for p in path)

    def _connect(self, parent_idx: int, nodes: list[_Node], b: State, env: ParkingEnv, bound: float):
        """Cheapest collision-free RS edge from node ``parent_idx`` to ``b`` with total
        cost below ``bound``: (cost, base, first, last, samples) or None."""
        parent = nodes[parent_idx]
        for total, rs, base, first, last in self._candidates(parent.pose, b, parent):
            if parent.cost + total >= bound:
                break
            samples = self._sample(rs, parent.pose)
            if self._free(samples[1:], env):
                return total, base, first, last, samples
        return None

    # ------------------------------------------------------------------ search
    def _search(self, root: State, target: State, env: ParkingEnv, stats: PlanStats, t0: float) -> Path | None:
        cfg, k = self.config, self._kappa
        rng = np.random.default_rng(self.seed)
        x0, y0, x1, y1 = env.bounds
        nodes = [_Node(root, -1, 0.0, 0, 0, 0.0, [(*root, 1)])]
        xy = np.empty((cfg.max_iterations + 1, 2))
        xy[0] = root[:2]
        solutions: list[tuple[int, float, int, int, Path]] = []  # (node, base, first, last, tail)
        best = math.inf

        def solution_cost(sol) -> float:
            n = nodes[sol[0]]
            return n.cost + sol[1] + self._junction(n, sol[2])

        def finish(reason: str) -> Path | None:
            nonlocal best
            if not solutions:
                stats.failure_reason = reason
                return None
            sol = min(solutions, key=solution_cost)
            stats.cost = solution_cost(sol)
            return self._reconstruct(nodes, sol[0], sol[4])

        for it in range(cfg.max_iterations):
            if cfg.time_limit_s is not None and time.perf_counter() - t0 > cfg.time_limit_s:
                return finish("timeout")
            stats.expansions = it + 1

            # ---- 1. sample
            u = rng.random()
            if u < cfg.goal_sample_rate:
                q = target
            elif u < cfg.goal_sample_rate + cfg.local_sample_rate:
                q = (root[0] + rng.normal(0.0, cfg.local_sigma_xy), root[1] + rng.normal(0.0, cfg.local_sigma_xy),
                     wrap_angle(root[2] + rng.normal(0.0, cfg.local_sigma_yaw)))
            else:
                q = (rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(-math.pi, math.pi))
            if env.is_collision(q):
                continue

            # ---- 2. nearest + extend (free prefix, at most max_extend)
            n = len(nodes)
            d2 = np.sum((xy[:n] - q[:2]) ** 2, axis=1)
            pre = np.argsort(d2)[: min(10, n)]
            from_reeds = [(self._rs_len(nodes[i].pose, q, k), int(i)) for i in pre]
            nearest = min(from_reeds)[1]
            cands = self._candidates(nodes[nearest].pose, q, nodes[nearest])
            if not cands:
                continue
            samples = self._sample(cands[0][1], nodes[nearest].pose)
            new_pose = self._free_prefix_end(samples, env)
            if new_pose is None:
                continue

            # ---- 3. choose parent among near nodes
            r = min(cfg.connect_circle_dist * (math.log(n + 1) / (n + 1)) ** (1.0 / 3.0), cfg.connect_circle_dist)
            r = max(r, cfg.max_extend)
            d2 = np.sum((xy[:n] - new_pose[:2]) ** 2, axis=1)
            near = [int(i) for i in np.argsort(d2)[: cfg.max_near] if d2[i] <= r * r]
            if nearest not in near:
                near.append(nearest)
            order = sorted(near, key=lambda i: nodes[i].cost + self._rs_len(nodes[i].pose, new_pose, k))
            best_edge, best_parent, bound = None, -1, math.inf
            for i in order:
                if nodes[i].cost + self._rs_len(nodes[i].pose, new_pose, k) >= bound:
                    break  # lower bound (cost >= length) cannot improve
                e = self._connect(i, nodes, new_pose, env, bound)
                if e is not None:
                    best_edge, best_parent, bound = e, i, nodes[i].cost + e[0]
            if best_edge is None:
                continue
            total, base, first, last, edge = best_edge
            new = _Node(new_pose, best_parent, nodes[best_parent].cost + total, first, last, base, edge)
            nodes.append(new)
            new_idx = len(nodes) - 1
            nodes[best_parent].children.append(new_idx)
            xy[new_idx] = new_pose[:2]

            # ---- 4. rewire near nodes through the new node
            for i in near:
                if i == best_parent or i == 0:
                    continue
                lb = new.cost + self._rs_len(new_pose, nodes[i].pose, k)
                if lb >= nodes[i].cost:
                    continue
                e = self._connect(new_idx, nodes, nodes[i].pose, env, nodes[i].cost)
                if e is None or self._is_ancestor(nodes, i, new_idx):
                    continue
                self._reparent(nodes, i, new_idx, e)

            # ---- 5. connect to the target
            stats.analytic_attempts += 1
            e = self._connect(new_idx, nodes, target, env, best)
            if e is not None:
                total, base, first, last, tail = e
                solutions.append((new_idx, base, first, last, tail))
                best = min(solution_cost(s) for s in solutions)

        return finish("max_iterations")

    @staticmethod
    def _rs_len(a: State, b: State, k: float) -> float:
        return reeds_shepp_length(a, b, k)

    def _free_prefix_end(self, samples: Path, env: ParkingEnv) -> State | None:
        """End pose of the longest collision-free prefix (<= max_extend) of an edge."""
        cfg = self.config
        travelled, last_free = 0.0, None
        for a, b in zip(samples, samples[1:]):
            travelled += math.hypot(b[0] - a[0], b[1] - a[1])
            if travelled > cfg.max_extend + 1e-9 or env.is_collision((b[0], b[1], b[2])):
                break
            last_free = (b[0], b[1], b[2], travelled)
        if last_free is None or last_free[3] < cfg.min_extend:
            return None
        return last_free[:3]

    @staticmethod
    def _is_ancestor(nodes: list[_Node], a: int, b: int) -> bool:
        """True if node ``a`` is an ancestor of node ``b``."""
        while b != -1:
            if b == a:
                return True
            b = nodes[b].parent
        return False

    def _reparent(self, nodes: list[_Node], i: int, new_parent: int, edge) -> None:
        total, base, first, last, samples = edge
        node = nodes[i]
        nodes[node.parent].children.remove(i)
        node.parent, node.first_dir, node.last_dir, node.edge_base, node.edge = new_parent, first, last, base, samples
        nodes[new_parent].children.append(i)
        node.cost = nodes[new_parent].cost + total
        stack = list(node.children)  # propagate (junction terms may change too)
        while stack:
            c = nodes[stack.pop()]
            p = nodes[c.parent]
            c.cost = p.cost + c.edge_base + self._junction(p, c.first_dir)
            stack.extend(c.children)

    @staticmethod
    def _reconstruct(nodes: list[_Node], last: int, tail: Path) -> Path:
        edges: list[Path] = [tail]
        i = last
        while i > 0:
            edges.append(nodes[i].edge)
            i = nodes[i].parent
        edges.reverse()
        path: Path = list(edges[0])
        for e in edges[1:]:
            path.extend(e[1:])
        # the first point carries the direction of the first motion
        if len(path) > 1:
            path[0] = (*path[0][:3], path[1][3])
        return path
