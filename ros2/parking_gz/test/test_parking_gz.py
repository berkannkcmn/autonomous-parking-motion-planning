"""Unit tests for the pure-Python parts of parking_gz (no running Gazebo needed).

    cd <repo>/ros2/parking_gz && python3 -m pytest test -q
Tests that need the gz Python bindings or the built vehicle library are skipped without them.
"""

import math
from pathlib import Path

import pytest

from parking_gz.common import GZ_GEOMETRY, ackermann_commands, add_repo_to_path
from parking_gz.goal_select import flipped_goal


def test_repo_found():
    root = add_repo_to_path()
    assert (root / "src" / "common" / "types.py").exists()


def test_ackermann_straight_and_turn():
    sl, sr, wl, wr = ackermann_commands(1.0, 0.0, 2.7)
    assert sl == sr == 0.0 and wl == pytest.approx(wr) == pytest.approx(1.0 / GZ_GEOMETRY.wheel_radius)
    sl, sr, wl, wr = ackermann_commands(1.0, math.radians(30), 2.7)
    assert sl > math.radians(30) > sr > 0  # inner (left) wheel turns more
    assert wl < wr  # inner rear wheel spins slower
    # both front wheels point at the same turning centre
    half = GZ_GEOMETRY.track / 2
    r = 2.7 / math.tan(math.radians(30))
    assert math.tan(sl) == pytest.approx(2.7 / (r - half))
    assert math.tan(sr) == pytest.approx(2.7 / (r + half))


def test_flipped_goal_keeps_centre():
    co = 1.35
    g = (10.0, 2.0, math.radians(90))
    f = flipped_goal(g, co)
    centre = (g[0] + co * math.cos(g[2]), g[1] + co * math.sin(g[2]))
    centre_f = (f[0] + co * math.cos(f[2]), f[1] + co * math.sin(f[2]))
    assert centre_f == pytest.approx(centre)
    assert math.cos(f[2] - g[2]) == pytest.approx(-1.0)
    assert flipped_goal(f, co) == pytest.approx(g)


def test_refine_shift():
    from parking_gz.goal_select import refine_shift
    assert refine_shift(1.2, 1.3) == 0.0  # roomy
    assert refine_shift(0.2, 0.25) == 0.0  # narrow but centred: keep the given goal
    assert refine_shift(1.26, 0.16) == pytest.approx(0.55)  # neighbour over the line behind
    assert refine_shift(0.1, 2.5) == pytest.approx(-1.0)  # clamped to max_shift
    assert refine_shift(0.1, math.inf) == pytest.approx(-0.3)  # one neighbour: just clear of it
    assert refine_shift(math.inf, 0.05) == pytest.approx(0.35)


def test_mover_follows_path():
    pytest.importorskip("rclpy")
    from parking_gz.traffic import Mover
    m = Mover({"model": "p", "path": [[0, 0], [10, 0], [10, 5]], "speed": 2.0, "accel_time": 1.0})
    assert m.pose(0.0)[:2] == pytest.approx((0.0, 0.0))
    assert m.pose(1.0)[0] == pytest.approx(1.0)  # ramp: v t^2 / (2 ta)
    x, y, yaw = m.pose(6.0)  # s = 2 * (6 - 0.5) = 11 -> 1 m up the second leg
    assert (x, y) == pytest.approx((10.0, 1.0)) and yaw == pytest.approx(math.pi / 2)
    m.pose(100.0)
    assert m.done


def test_clip_resampled_to_video_rate(tmp_path):
    """An inserted clip keeps its own duration in the presentation video (30 fps clip, FPS video)."""
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    from parking_gz.record_video import FPS, clip_frames
    clip = tmp_path / "c.mp4"
    vw = cv2.VideoWriter(str(clip), cv2.VideoWriter_fourcc(*"mp4v"), 30, (64, 36))
    for i in range(60):  # 2 s
        vw.write(np.full((36, 64, 3), i * 4, np.uint8))
    vw.release()
    frames = list(clip_frames(clip, (128, 128)))
    assert len(frames) == pytest.approx(2 * FPS, abs=1)
    assert frames[0].shape == (128, 128, 3)


def test_street_slots_are_continuous():
    """Parallel row: the slots touch each other (no unpainted stretch), the target slot is exactly
    the scenario's spot, every car lies inside its own slot, a long free stretch becomes empty slots."""
    from parking_gz.world_gen import street_slot_dividers
    cars = [3.0, 9.0, 23.0, 29.0, 45.0]  # 4.5 m cars; 29 -> 45 is a long free stretch
    cfg = {"spot": {"center": [16.0, 1.25], "length": 7.0, "width": 2.5},
           "obstacles": [{"type": "car", "center": [x, 1.25, 0.0]} for x in cars]
           + [{"type": "car", "center": [10.0, 7.0, 180.0]}]}  # the opposite kerb: not in the row
    slots = street_slot_dividers(cfg, 0.0, 60.0)
    assert all(a[1] == pytest.approx(b[0]) for a, b in zip(slots, slots[1:]))
    assert [(a, b) for a, b, t in slots if t] == [pytest.approx((12.5, 19.5))]
    for x in cars:
        assert any(a <= x - 2.25 and x + 2.25 <= b for a, b, t in slots if not t)
    assert len(slots) == 5 + 1 + 2  # 31.25 -> 42.75 free: 10.7 m between the 0.4 m margins -> 2 empty slots
    assert max(b - a for a, b, t in slots) < 8.0


def test_plan_best_tries_first_label_first():
    """``first`` decides which of nose-in / tail-in is planned first (the other then gets the short
    alternative budget); the cheaper path still wins whatever the order."""
    from types import SimpleNamespace

    from parking_gz.goal_select import plan_best
    calls = []

    class Planner:
        def plan(self, start, goal, env):
            calls.append(goal)
            return [(0.0, 0.0, 0.0, 1), (1.0 if goal[2] == 0.0 else 2.0, 0.0, 0.0, 1)]

    env = SimpleNamespace(is_collision=lambda s: False, params=SimpleNamespace(center_offset=1.35))
    M = SimpleNamespace(path_length=lambda p: p[-1][0], gear_changes=lambda p: 0)
    for first, order in ((None, (0.0, math.pi)), ("b", (math.pi, 0.0))):
        calls.clear()
        best, _ = plan_best(Planner(), (0.0, 0.0, 0.0), (5.0, 1.0, 0.0), env, ("a", "b"), True, M=M, first=first)
        assert tuple(round(abs(g[2]), 6) for g in calls) == pytest.approx(order)
        assert best.label == "a"


def test_plan_best_parallel_overlaps_and_stops_the_slow_option():
    """Parallel: both options run at once; once the quick one has a path the slow one gets the
    alternative budget (>= ALT_BUDGET_MIN s from the start) and is stopped."""
    import time
    from types import SimpleNamespace

    from parking_gz.goal_select import ALT_BUDGET_MIN, plan_best

    class Planner:
        def plan(self, start, goal, env):
            time.sleep(0.3 if goal[2] == 0.0 else 30.0)  # nose / tail: quick / hopeless
            return [(0.0, 0.0, 0.0, 1), (1.0, 0.0, 0.0, 1)]

    env = SimpleNamespace(is_collision=lambda s: False, params=SimpleNamespace(center_offset=1.35))
    M = SimpleNamespace(path_length=lambda p: p[-1][0], gear_changes=lambda p: 0)
    t0 = time.perf_counter()
    best, options = plan_best(Planner(), (0.0, 0.0, 0.0), (5.0, 1.0, 0.0), env, ("a", "b"), True, M=M,
                              first="b", parallel=True)
    wall = time.perf_counter() - t0
    assert best.label == "a"
    assert [o.reason for o in options if o.label == "b"] == ["timeout"]
    assert ALT_BUDGET_MIN - 0.1 < wall < ALT_BUDGET_MIN + 1.5  # not 0.3 + 30 s, not 30 s


def test_random_street_slots_equal():
    """Random streets: every painted slot has the target's length and every parked car stands
    inside one slot (no car across a line)."""
    np = pytest.importorskip("numpy")
    add_repo_to_path()
    from src.vehicle.params import DEFAULT_PARAMS
    from parking_gz.random_scenario import _parallel
    from parking_gz.world_gen import street_slot_dividers
    for seed in range(20):
        cfg = _parallel(np.random.default_rng(seed), DEFAULT_PARAMS)
        x0, _, x1, _ = cfg["bounds"]
        slots = street_slot_dividers(cfg, x0, x1)
        assert all(b - a == pytest.approx(cfg["slot_pitch"]) for a, b, _ in slots)
        assert cfg["spot"]["length"] == pytest.approx(cfg["slot_pitch"])
        for o in cfg["obstacles"]:
            if "model" in o:
                ca, cb = o["center"][0] - o["length"] / 2, o["center"][0] + o["length"] / 2
                assert any(a - 1e-6 <= ca and cb <= b + 1e-6 for a, b, t in slots if not t), (seed, ca, cb)
        assert 1.25 <= cfg["gap_ratio"] <= 1.85


def test_grid_to_polygons_policies():
    import numpy as np

    from parking_gz.lidar_obstacles import grid_to_polygons

    data = np.full((100, 100), -1, np.int8)  # 10 x 10 m, all unknown, origin (0, 0)
    data[:, 40:60] = 0  # a free corridor x in [4, 6]
    data[50:60, 20:30] = 100  # an occupied 1 x 1 m block at x [2, 3], y [5, 6]
    bounds = (0.0, 0.0, 10.0, 10.0)
    free = grid_to_polygons(data, (0.0, 0.0), 0.1, bounds, "free")
    assert len(free) == 1 and free[0].area == pytest.approx(1.0)
    blocked = grid_to_polygons(data, (0.0, 0.0), 0.1, bounds, "obstacle")
    area = sum(p.area for p in blocked)
    assert area == pytest.approx(80.0, abs=0.5)  # everything but the 2 m wide corridor
    # car standing at (8, 8) facing +x: its near ring is not blocked
    near = grid_to_polygons(data, (0.0, 0.0), 0.1, bounds, "obstacle", ego=(8.0, 8.0, 0.0))
    assert sum(p.area for p in near) < area - 10.0


def test_option_time_limit_applied_and_restored():
    from dataclasses import dataclass

    from parking_gz.goal_select import _time_limited

    @dataclass(frozen=True)
    class Cfg:
        time_limit_s: float | None = 30.0

    class P:
        config = Cfg()

    p = P()
    with _time_limited(p, 5.0):
        assert p.config.time_limit_s == 5.0
    assert p.config.time_limit_s == 30.0
    p.config = Cfg(time_limit_s=2.0)
    with _time_limited(p, 5.0):
        assert p.config.time_limit_s == 2.0  # never loosens a tighter limit
    with _time_limited(p, None):
        assert p.config.time_limit_s == 2.0


def _catalog_or_skip():
    from parking_gz.vehicle_assets import load_catalog
    try:
        return load_catalog()
    except FileNotFoundError:
        pytest.skip("vehicle library not built (ros2 run parking_gz build_vehicles --download)")


@pytest.mark.parametrize("kind", ["parallel", "perpendicular", "angled"])
def test_random_scenario_schema(kind, tmp_path):
    _catalog_or_skip()
    from parking_gz.random_scenario import generate
    add_repo_to_path()
    from src.environment.parking_env import ParkingEnv

    out = tmp_path / f"{kind}.yaml"
    cfg = generate(kind, 5, out, require_feasible=False, log=lambda *_: None)
    env = ParkingEnv.from_yaml(out)
    assert cfg["type"] == kind and env.scenario_type == kind
    assert not env.is_collision(env.start)
    assert not env.is_collision(env.goal)
    assert all("model" in o for o in cfg["obstacles"] if o.get("type", "car") == "car")
    assert all(o["type"] == "polygon" and len(o["points"]) >= 4 for o in cfg["obstacles"] if "model" in o)
    if kind != "parallel":
        assert cfg["goal_mode"] == "auto"


def test_world_obstacles_match_yaml(tmp_path):
    """Collision shapes parsed from a generated world == the YAML rectangles (no Gazebo run)."""
    pytest.importorskip("gz.transport13")
    _catalog_or_skip()
    from parking_gz.world_gen import build_world
    from parking_gz.world_obstacles import Tf, project, shapes_from_sdf
    add_repo_to_path()
    from src.environment.parking_env import ParkingEnv

    world = tmp_path / "w.sdf"
    world.write_text(build_world("parallel_hard"))
    shapes = shapes_from_sdf(world)
    env = ParkingEnv.from_scenario("parallel_hard")
    import re
    text = world.read_text()
    for i, rect in enumerate(env.obstacles):
        x, y, z, r, p, yaw = map(float, re.search(rf'<model name="parked_car_{i}"><static>true</static><pose>([^<]+)</pose>',
                                                   text).group(1).split())
        from parking_gz.world_obstacles import _rot_rpy
        import numpy as np
        tf = Tf(_rot_rpy(r, p, yaw), np.array([x, y, z]))
        poly = project(shapes[f"parked_car_{i}"][0], tf, (0.05, 2.0))
        assert poly.symmetric_difference(rect).area < 1e-3


def _organized_plane(origin, u, v, nu=40, nv=8, du=0.05, dv=0.05):
    """Organized cloud (nv x nu x 3) on the plane origin + i*du*u + j*dv*v (sensor at 0)."""
    import numpy as np
    i, j = np.meshgrid(np.arange(nu) - nu / 2, np.arange(nv) - nv / 2)
    return (np.asarray(origin)[None, None, :] + (i * du)[..., None] * np.asarray(u)
            + (j * dv)[..., None] * np.asarray(v)).astype(np.float32)


def test_lidar_return_model():
    """Realistic returns: a wall facing the sensor keeps (almost) every point; grazing far ground
    and a black car side-on far away lose them; the incidence angle comes from the neighbours."""
    import numpy as np
    from parking_gz.sensor_model import ReturnModel, incidence_cos, keep_mask

    rng = np.random.default_rng(0)
    model = ReturnModel(r10=45.0)
    wall = _organized_plane((10.0, 0.0, 0.0), (0, 1, 0), (0, 0, 1))  # facing the sensor, 10 m
    assert np.median(incidence_cos(wall)) > 0.99
    assert keep_mask(wall, np.full(wall.shape[:2], 0.1), model, rng).mean() > 0.95
    ground = _organized_plane((25.0, 0.0, -1.9), (0, 1, 0), (1, 0, 0), du=0.1, dv=0.5)  # 1.9 m below, 25 m
    assert np.median(incidence_cos(ground)) < 0.1
    assert keep_mask(ground, np.full(ground.shape[:2], 0.1), model, rng).mean() < 0.05
    side = _organized_plane((18.0, 0.0, 0.0), (1, 0.2, 0), (0, 0, 1))  # black car seen at a glancing angle
    assert keep_mask(side, np.full(side.shape[:2], 0.05), model, rng).mean() < 0.3
    assert keep_mask(side, np.full(side.shape[:2], 0.7), model, rng).mean() > 0.9  # white paint: fine
    # the far ground behind an object edge keeps its grazing normal (no depth-jump artefact)
    edge = ground.copy()
    edge[:, :3] = _organized_plane((8.0, 0.0, 0.0), (0, 1, 0), (0, 0, 1), nu=3)  # a pole in front
    assert np.median(incidence_cos(edge)[:, 4:]) < 0.1
    holes = wall.copy()
    holes[:, ::5] = np.nan  # missing returns are never "kept"
    assert not keep_mask(holes, np.full(holes.shape[:2], 0.5), model, rng)[:, ::5].any()


def _column_scan(surface, sensor_h=0.55, elevations_deg=None, n_cols=20, noise=0.0, seed=0):
    """Organized scan (rings x columns) of a 2D surface profile z = surface(d) seen along +x
    by a sensor at height sensor_h: each ring hits where the beam first meets the surface."""
    import numpy as np
    elev = np.radians(elevations_deg if elevations_deg is not None else np.linspace(-45, -2, 16))
    rng = np.random.default_rng(seed)
    ds = np.linspace(0.05, 15.0, 6000)
    h = len(elev)
    wx, wz, valid = np.zeros((h, n_cols)), np.zeros((h, n_cols)), np.zeros((h, n_cols), bool)
    for i, e in enumerate(elev):
        beam = sensor_h + np.tan(e) * ds
        hit = np.nonzero(beam <= surface(ds))[0]
        if hit.size:
            k = hit[0]
            wx[i], wz[i], valid[i] = ds[k], surface(ds[k]) + rng.normal(0, noise, n_cols), True
    wy = np.tile(np.linspace(-0.5, 0.5, n_cols), (h, 1))
    return wx, wy, wz, valid, elev


def test_ground_segmentation_sees_curbs():
    """Height above the LOCAL ground: a 0.20 m curb (below the old 0.25 m threshold) is an
    obstacle; flat ground, a 4 % ramp and 2 cm noise stay ground."""
    import numpy as np
    from parking_gz.ground_seg import segment_ground

    def seg(surface, noise=0.0):
        wx, wy, wz, valid, elev = _column_scan(surface, noise=noise)
        g, _ = segment_ground(wx, wy, wz, valid, (0.0, 0.0), 0.0, elev)
        return wx, wz, valid, g

    wx, wz, valid, g = seg(lambda d: np.where(d >= 3.0, 0.20, 0.0))  # curb face at 3 m
    edge = valid & (wz > 0.15) & (wx < 4.5)  # the curb and the first 1.5 m behind it
    assert edge.any() and not (g & edge).any()  # are obstacles (the raised sidewalk far
    # beyond may count as ground again: it is a level surface, and the edge already blocks it)
    assert (g[valid & (wz < 0.05)]).all()  # the road in front of it is ground
    _, _, valid, g = seg(lambda d: 0.04 * d)  # 4 % ramp up
    assert g[valid].all()
    _, _, valid, g = seg(lambda d: np.zeros_like(d), noise=0.02)  # flat, noisy
    assert g[valid].mean() > 0.97


def test_vehicle_outlines_match_world(tmp_path):
    """Random scenarios: each catalog vehicle is a body-outline polygon in the YAML, and the
    world's collision (parsed from the SDF) is that same polygon; it fits inside the catalog
    bounding box but is not the box (rounded corners)."""
    pytest.importorskip("gz.transport13")
    cat = {v["id"]: v for v in _catalog_or_skip()[0]}
    if not all(v.get("outline") for v in cat.values()):
        pytest.skip("catalog without outlines: re-run `ros2 run parking_gz build_vehicles`")
    from shapely.geometry import Polygon, box
    from parking_gz.random_scenario import generate
    from parking_gz.world_gen import build_world
    from parking_gz.world_obstacles import static_truth_polygons

    out = tmp_path / "a.yaml"
    cfg = generate("angled", 3, out, require_feasible=False, log=lambda *_: None)
    world = tmp_path / "w.sdf"
    world.write_text(build_world(str(out)))
    truth = dict(static_truth_polygons(world))
    cars = [(i, o) for i, o in enumerate(cfg["obstacles"]) if "model" in o]
    assert cars
    for i, o in cars:
        assert o["type"] == "polygon"
        yaml_poly = Polygon(o["points"])
        assert yaml_poly.symmetric_difference(truth[f"parked_car_{i}#0"]).area < 0.01
        v = cat[o["model"]]
        ol = Polygon(v["outline"])
        bb = box(-v["length"] / 2 - 0.02, -v["width_mirrors"] / 2 - 0.02, v["length"] / 2 + 0.02, v["width_mirrors"] / 2 + 0.02)
        assert bb.contains(ol) and ol.area < 0.99 * v["length"] * v["width"] + 0.05
