"""Scenario YAML -> Gazebo Harmonic SDF world with real vehicle models and a street scene.

World frame == scenario frame (metres, x/y identical), so poses from Gazebo can be fed to
the planning code unchanged. The ego model frame is the REAR AXLE centre on the ground,
which is exactly the ``State`` convention of the repo.

Only the LOOK is realistic. Everything that matters for the experiment comes from the
scenario and ``VehicleParams``: obstacles collide as the scenario rectangles/polygons, the
ego car collides as its 4.5 x 1.8 m footprint and steers with the repo's wheelbase.

Assets: Gazebo Fuel models by Open Robotics, all CC0 1.0 (public domain):
Prius Hybrid, SUV, Pickup, Lamp Post, Oak tree, Pine Tree, Stop Sign; textures from
Asphalt Plane / Grass Plane.

    ros2 run parking_gz gen_world --scenario parallel_hard --out /tmp/parallel_hard.sdf
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from parking_gz.common import GZ_GEOMETRY, GzVehicleGeometry, add_repo_to_path

FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"
FUEL_FILES = "https://fuel.gazebosim.org/1.0/openrobotics/models/"


# ============================================================================ assets
# Vehicles come from the repaired local library (vehicle_assets.py -> assets/vehicles/catalog.json).
# Prius Hybrid mesh (cm units, front = -y, wheel centres at z = 0.30 m, axles at y = -1.41 / +1.45 m)
PRIUS_FRONT_AXLE_Y, PRIUS_REAR_AXLE_Y, PRIUS_WHEEL_Z = -1.41, 1.45, 0.30
PRIUS_WHEEL_RADIUS = 0.3127
EGO_VARIANT = "prius_red"  # never used for parked cars, so the ego car is easy to spot


def _catalog() -> tuple[dict[str, dict], Path]:
    from parking_gz.vehicle_assets import load_catalog
    cat, assets = load_catalog()
    return {v["id"]: v for v in cat}, assets


# Lidar reflectivity (near infrared, ~905 nm) of the body paint per catalog colour: what the
# realistic lidar model (sensor_model) reads back from the points' intensity (<laser_retro>).
# Dark paint returns little, especially at glancing angles; light paint a lot.
PAINT_REFLECTIVITY = {"black": 0.05, "darkblue": 0.08, "green": 0.15, "blue": 0.15, "red": 0.2,
                      "orange": 0.4, "yellow": 0.5, "beige": 0.55, "white": 0.7, "original": 0.4}
ASPHALT_REFLECTIVITY, GRASS_REFLECTIVITY = 0.1, 0.3


def _retro(value: float | None) -> str:
    return f"<laser_retro>{value:.3f}</laser_retro>" if value else ""


def _vehicle_visual(name: str, v: dict, assets: Path, fit: tuple[float, float] | None = None) -> str:
    """Mesh visual of a catalog vehicle centred on the link origin, front along +x.
    ``fit=(length, width)`` stretches it into a given rectangle (legacy scenarios). Carries the
    paint's lidar reflectivity (PAINT_REFLECTIVITY)."""
    sx = sy = sz = 1.0
    if fit is not None:
        sx, sy = fit[0] / v["length"], fit[1] / v["width"]
        sz = math.sqrt(sx * sy)
    yaw, k = v["yaw"], v["scale"]
    # mesh-frame scale: with yaw = +-90 deg the mesh y axis is the car's length
    along_y = abs(math.sin(yaw)) > 0.5
    scale = (k * (sy if along_y else sx), k * (sx if along_y else sy), k * sz)
    ox, oy, oz = v["offset"]
    return _mesh_visual(name, str(assets / v["mesh"]), (ox * sx, oy * sy, oz * sz, 0, 0, yaw), scale,
                        retro=PAINT_REFLECTIVITY.get(v.get("color", "original"), 0.4))


def _texture_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        d = Path(get_package_share_directory("parking_gz")) / "assets" / "textures"
        if d.exists():
            return d
    except Exception:  # noqa: BLE001 - running outside a ROS environment
        pass
    return Path(__file__).resolve().parents[1] / "assets" / "textures"


# ============================================================================ SDF helpers
def _f(*vals: float) -> str:
    return " ".join(f"{v:.4f}" for v in vals)


def _material(rgb, alpha: float = 1.0, emissive: float = 0.0) -> str:
    r, g, b = rgb
    return (f"<material><ambient>{_f(r, g, b, alpha)}</ambient><diffuse>{_f(r, g, b, alpha)}</diffuse>"
            f"<specular>0.2 0.2 0.2 1</specular>"
            f"<emissive>{_f(r * emissive, g * emissive, b * emissive, 1)}</emissive></material>")


def _textured(texture: Path, roughness: float = 0.9) -> str:
    return (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>"
            f"<pbr><metal><albedo_map>{texture}</albedo_map><roughness>{roughness}</roughness>"
            f"<metalness>0</metalness></metal></pbr></material>")


def _box_visual(name, pose, size, rgb, alpha=1.0, emissive=0.0, shadows=True) -> str:
    cs = "" if shadows else "<cast_shadows>false</cast_shadows>"
    return (f'<visual name="{name}">{cs}<pose>{_f(*pose)}</pose><geometry><box><size>{_f(*size)}</size></box>'
            f"</geometry>{_material(rgb, alpha, emissive)}</visual>")


def _box_collision(name, pose, size, mu: float = 0.8) -> str:
    return (f'<collision name="{name}"><pose>{_f(*pose)}</pose><geometry><box><size>{_f(*size)}</size></box>'
            f"</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>"
            f"</collision>")


def _mesh_visual(name, uri, pose, scale, submesh: str | None = None, center: bool = False,
                 retro: float | None = None) -> str:
    sub = f"<submesh><name>{submesh}</name><center>{str(center).lower()}</center></submesh>" if submesh else ""
    return (f'<visual name="{name}"><pose>{_f(*pose)}</pose><geometry><mesh><uri>{uri}</uri>'
            f"<scale>{_f(*scale)}</scale>{sub}</mesh></geometry>{_retro(retro)}</visual>")


def _include(name: str, fuel_name: str, pose) -> str:
    return (f"<include><name>{name}</name><uri>{FUEL}{fuel_name.replace(' ', '%20')}</uri>"
            f"<pose>{_f(*pose)}</pose><static>true</static></include>")


def _tiles(name: str, x0, y0, x1, y1, tile: float, z: float, texture: Path | list[Path],
           thickness: float = 0.01, retro: float | None = None) -> str:
    """Cover a rectangle with textured tiles (Gazebo maps a texture once per box face).
    With several textures, tiles pick one deterministically (breaks up visible repetition)."""
    textures = texture if isinstance(texture, list) else [texture]
    nx, ny = max(1, round((x1 - x0) / tile)), max(1, round((y1 - y0) / tile))
    tx, ty = (x1 - x0) / nx, (y1 - y0) / ny
    vis = []
    for i in range(nx):
        for j in range(ny):
            r = (i * 7 + j * 13 + i * j) % 6  # the first texture on 4/6 of the tiles, the others share the rest
            t = textures[0] if r < 4 or len(textures) == 1 else textures[1 + (r - 4) % (len(textures) - 1)]
            vis.append(f'<visual name="{name}_{i}_{j}"><cast_shadows>false</cast_shadows>'
                       f"<pose>{_f(x0 + (i + 0.5) * tx, y0 + (j + 0.5) * ty, z, 0, 0, 0)}</pose>"
                       f"<geometry><box><size>{_f(tx, ty, thickness)}</size></box></geometry>{_textured(t)}"
                       f"{_retro(retro)}</visual>")
    return "".join(vis)


def _line(name, p0, p1, width=0.12, rgb=(0.95, 0.95, 0.95), z=0.012) -> str:
    (ax, ay), (bx, by) = p0, p1
    length = math.hypot(bx - ax, by - ay)
    yaw = math.atan2(by - ay, bx - ax)
    return _box_visual(name, ((ax + bx) / 2, (ay + by) / 2, z, 0, 0, yaw), (length, width, 0.004), rgb,
                       emissive=0.15, shadows=False)


def _rect_lines(name, cx, cy, yaw, length, width, rgb, lw=0.12) -> str:
    c, s = math.cos(yaw), math.sin(yaw)

    def pt(u, v):
        return cx + u * c - v * s, cy + u * s + v * c

    hl, hw = length / 2, width / 2
    corners = [pt(-hl, -hw), pt(hl, -hw), pt(hl, hw), pt(-hl, hw)]
    return "".join(_line(f"{name}_{k}", corners[k], corners[(k + 1) % 4], lw, rgb) for k in range(4))


# ============================================================================ vehicles
LEGACY_CARS = ["suv", "prius_blue", "pickup", "hatchback_yellow", "prius_black", "suv_beige", "hatchback_blue"]


def _not_red(v: dict) -> bool:
    """Red is reserved for the ego car."""
    return v["color"] != "red" and "red" not in v["id"]


def _vehicle_collision(v: dict, mu: float = 0.8) -> str:
    """Collision of a catalog vehicle: its top-view body outline extruded to its height
    (rounded corners as the mesh has them); the bounding box for catalogs without outlines."""
    if not v.get("outline"):
        return _box_collision("col", (0, 0, v["height"] / 2, 0, 0, 0), (v["length"], v["width"], v["height"]), mu)
    pts = "".join(f"<point>{_f(x, y)}</point>" for x, y in v["outline"])
    return (f'<collision name="col"><geometry><polyline>{pts}<height>{_f(v["height"])}</height></polyline>'
            f"</geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>"
            f"</collision>")


def is_vehicle(obs: dict) -> bool:
    """Scenario obstacle drawn as a vehicle: the repo's ``type: car`` rectangles and catalog
    vehicles (random scenarios write those as ``type: polygon`` with the body outline)."""
    return obs.get("type", "car") == "car" or "model" in obs


def parked_car(i: int, obs: dict, params) -> str:
    """Static parked vehicle.

    * ``model: <catalog id>`` (random scenarios): the real vehicle at its real size; it
      collides with its body outline, which the YAML also holds (``points``), so collision
      shape == what the 2D simulator sees == what the lidar sees.
    * no model (the repo's scenarios): a catalog car stretched into the scenario rectangle,
      colliding as that rectangle, so the experiment stays exactly the one the team defined.
    """
    cat, assets = _catalog()
    cx, cy, yaw_deg = obs["center"]
    length = float(obs.get("length", params.length))
    width = float(obs.get("width", params.width))
    if obs.get("model") in cat:
        v = cat[obs["model"]]
        visual = _vehicle_visual("body", v, assets)
        collision = _vehicle_collision(v) if obs.get("type") == "polygon" else \
            _box_collision("col", (0, 0, v["height"] / 2, 0, 0, 0), (length, width, v["height"]))
    else:
        v = cat[LEGACY_CARS[i % len(LEGACY_CARS)]]
        visual = _vehicle_visual("body", v, assets, fit=(length - 0.05, width))
        collision = _box_collision("col", (0, 0, 0.75, 0, 0, 0), (length, width, 1.5))
    return f"""
    <model name="parked_car_{i}"><static>true</static><pose>{_f(float(cx), float(cy), 0, 0, 0, math.radians(float(yaw_deg)))}</pose>
      <link name="link">
        {collision}
        {visual}
      </link>
    </model>"""


def decor_vehicle(name: str, v: dict, assets: Path, x: float, y: float, yaw: float) -> str:
    """Parked vehicle OUTSIDE the workspace (scenery); it still collides physically."""
    return f"""
    <model name="{name}"><static>true</static><pose>{_f(x, y, 0, 0, 0, yaw)}</pose>
      <link name="link">
        {_vehicle_collision(v)}
        {_vehicle_visual("body", v, assets)}
      </link>
    </model>"""


PEDESTRIAN_MESH = "https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes/walk.dae"
PEDESTRIAN_SPEED = 1.35  # [m/s] walking speed of the actor (slightly above the mover's 1.3)


def pedestrian(name: str, x: float, y: float, yaw: float) -> str:
    """A walking person: a gz actor (Fuel "actor", skinned walk animation) that follows the
    invisible model ``<name>_target`` with the FollowActor system. gz-sim moves actors only by
    their own script or by FollowActor -- set_pose has no effect on them -- so the traffic node
    moves the target, and the target (a 0.28 m cylinder) is also what the ground truth sees.
    The lidar sees the actor (no <laser_retro>: default reflectivity 0.3, like clothes).
    The actor starts with yaw 0: with FollowActor, an actor posed at yaw -90 deg was not drawn at
    all (gz-sim 8); FollowActor turns it towards the target once it walks."""
    return f"""
    <actor name="{name}"><pose>{_f(x, y, 1.0, 0, 0, 0)}</pose>
      <skin><filename>{PEDESTRIAN_MESH}</filename><scale>1.0</scale></skin>
      <animation name="walk"><filename>{PEDESTRIAN_MESH}</filename><scale>1.0</scale><interpolate_x>true</interpolate_x></animation>
      <plugin filename="gz-sim-follow-actor-system" name="gz::sim::systems::FollowActor">
        <target>{name}_target</target><min_distance>0.05</min_distance><max_distance>100</max_distance>
        <velocity>{PEDESTRIAN_SPEED}</velocity><animation>walk</animation></plugin>
    </actor>
    <model name="{name}_target"><static>true</static><pose>{_f(x, y, 0, 0, 0, yaw)}</pose>
      <link name="link">
        <collision name="col"><pose>0 0 0.9 0 0 0</pose><geometry><cylinder><radius>0.28</radius><length>1.8</length></cylinder></geometry></collision>
      </link>
    </model>"""


def polygon_obstacle(i: int, points: list[list[float]], height: float = 1.0) -> str:
    pts = "".join(f"<point>{_f(x, y)}</point>" for x, y in points)
    geom = f"<geometry><polyline>{pts}<height>{height}</height></polyline></geometry>"
    return f"""
    <model name="obstacle_{i}"><static>true</static>
      <link name="link">
        <collision name="col">{geom}</collision>
        <visual name="vis">{geom}{_material((0.75, 0.45, 0.15))}</visual>
      </link>
    </model>"""


def lidar_sensor(params, r: float) -> str:
    """Roof lidar (see common.LidarSpec), in the chassis link frame (which sits at axle height r)."""
    from parking_gz.common import LIDAR as S
    return f"""
        <sensor name="lidar" type="gpu_lidar">
          <pose>{_f(S.x, 0, S.height - r, 0, 0, 0)}</pose>
          <topic>{S.topic}</topic><gz_frame_id>lidar_link</gz_frame_id>
          <update_rate>{S.rate}</update_rate><always_on>true</always_on><visualize>false</visualize>
          <lidar>
            <scan>
              <horizontal><samples>{S.h_samples}</samples><resolution>1</resolution>
                <min_angle>{-math.pi:.6f}</min_angle><max_angle>{math.pi:.6f}</max_angle></horizontal>
              <vertical><samples>{S.channels}</samples><resolution>1</resolution>
                <min_angle>{math.radians(S.v_min_deg):.6f}</min_angle><max_angle>{math.radians(S.v_max_deg):.6f}</max_angle></vertical>
            </scan>
            <range><min>{S.range_min}</min><max>{S.range_max}</max><resolution>0.01</resolution></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>{S.noise_std}</stddev></noise>
          </lidar>
        </sensor>"""


_MOUNT_CACHE: dict = {}


def corner_mounts(params, variant: str = EGO_VARIANT, band: tuple[float, float] = (0.40, 0.70)
                  ) -> dict[str, tuple[float, float]]:
    """Corner lidar positions ON the ego body (vehicle frame: rear axle on the ground).

    For each sensor the outermost point of the Prius body (as ego_vehicle places and scales the
    mesh) in its viewing direction, from the body's centre, among the mesh vertices at bumper
    height (``band`` around the sensor height): the bumper corner. The sensor sits 2 cm outside
    it (gpu_lidar renders visuals: inside the body it would be blind), its housing touches the
    body. Shared with lidar_mapper (extrinsics)."""
    from parking_gz.common import CORNER_LIDARS
    key = (round(params.wheelbase, 4), round(params.center_offset, 4), variant)
    if key in _MOUNT_CACHE:
        return _MOUNT_CACHE[key]
    cat, assets = _catalog()
    mesh = assets / cat[variant]["mesh"]
    pts = np.array([list(map(float, ln.split()[1:4])) for ln in mesh.open(errors="ignore")
                    if ln.startswith("v ")]) * 0.01
    k = params.wheelbase / (PRIUS_REAR_AXLE_Y - PRIUS_FRONT_AXLE_Y)
    vx = PRIUS_REAR_AXLE_Y * k - pts[:, 1] * k  # mesh y (scaled by k) -> car x, see ego_vehicle
    vy = pts[:, 0]
    vz = GZ_GEOMETRY.wheel_radius - PRIUS_WHEEL_Z + pts[:, 2]  # above the ground
    sel = (vz > band[0]) & (vz < band[1])
    vx, vy = vx[sel], vy[sel]
    out = {}
    for S in CORNER_LIDARS:
        dx, dy = math.cos(S.yaw), math.sin(S.yaw)
        i = int(np.argmax((vx - params.center_offset) * dx + vy * dy))
        out[S.name] = (float(vx[i] + 0.02 * dx), float(vy[i] + 0.02 * dy))
    _MOUNT_CACHE[key] = out
    return out


def corner_lidars(params, r: float) -> str:
    """Corner lidars (common.CORNER_LIDARS) + their small housings, on the bumper corners of the
    body (corner_mounts): the housing is fixed to the body, the sensor 2 cm in front of it
    (gpu_lidar renders visuals: a sensor inside a visual would be blind)."""
    from parking_gz.common import CORNER_LIDARS
    mounts = corner_mounts(params)
    out = []
    for S in CORNER_LIDARS:
        (x, y), yaw = mounts[S.name], S.yaw
        half = math.radians(S.h_fov_deg) / 2
        hx, hy = x - 0.045 * math.cos(yaw), y - 0.045 * math.sin(yaw)  # housing: behind, into the body
        out.append(f"""
        <sensor name="lidar_{S.name}" type="gpu_lidar">
          <pose>{_f(x, y, S.height - r, 0, 0, yaw)}</pose>
          <topic>{S.topic}</topic><gz_frame_id>lidar_{S.name}_link</gz_frame_id>
          <update_rate>{S.rate}</update_rate><always_on>true</always_on><visualize>false</visualize>
          <lidar>
            <scan>
              <horizontal><samples>{S.h_samples}</samples><resolution>1</resolution>
                <min_angle>{-half:.6f}</min_angle><max_angle>{half:.6f}</max_angle></horizontal>
              <vertical><samples>{S.channels}</samples><resolution>1</resolution>
                <min_angle>{math.radians(S.v_min_deg):.6f}</min_angle><max_angle>{math.radians(S.v_max_deg):.6f}</max_angle></vertical>
            </scan>
            <range><min>{S.range_min}</min><max>{S.range_max}</max><resolution>0.01</resolution></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>{S.noise_std}</stddev></noise>
          </lidar>
        </sensor>""")
        out.append(_box_visual(f"lidar_{S.name}_housing", (hx, hy, S.height - r, 0, 0, yaw), (0.05, 0.09, 0.08),
                               (0.06, 0.06, 0.07)))
    return "".join(out)


def lidar_mount(r: float) -> str:
    """Roof rack + pedestal holding the lidar (visual only), like research cars / robotaxis:
    two cross bars on feet on the roof, a plate on the bars and a pedestal up to the sensor head
    (1.72-1.88 m), centred on the middle of the Prius roof (LIDAR.x). The measuring point
    LIDAR.height = 1.9 m stays just ABOVE the head: gpu_lidar renders visuals, a sensor inside
    its own housing would be blind. Self hits on the rack are removed by lidar_mapper's ego
    box filter. Heights are world heights; the chassis frame sits at z = r."""
    from parking_gz.common import LIDAR
    co = LIDAR.x
    dark, metal = (0.08, 0.08, 0.09), (0.35, 0.36, 0.38)
    v = []
    # roof height under the bars (Prius mesh): ~1.49 m at 0.45 m, ~1.51 m at 1.22 m from the rear axle
    for k, (x, roof) in enumerate(((co - 0.39, 1.49), (co + 0.38, 1.51))):  # rear / front bar
        v.append(_box_visual(f"rack_bar_{k}", (x, 0, 1.575 - r, 0, 0, 0), (0.06, 1.18, 0.04), metal))
        for side in (-1, 1):  # feet down to the roof
            h = 1.555 - roof
            v.append(_box_visual(f"rack_foot_{k}_{side}", (x, side * 0.55, roof + h / 2 - r, 0, 0, 0),
                                 (0.08, 0.06, h + 0.02), dark))
    v.append(_box_visual("lidar_plate", (co, 0, 1.605 - r, 0, 0, 0), (0.86, 0.36, 0.02), dark))
    v.append(f'<visual name="lidar_pedestal"><pose>{_f(co, 0, 1.6675 - r, 0, 0, 0)}</pose><geometry><cylinder>'
             f"<radius>0.045</radius><length>0.105</length></cylinder></geometry>{_material(metal)}</visual>")
    v.append(f'<visual name="lidar_head"><pose>{_f(co, 0, 1.80 - r, 0, 0, 0)}</pose><geometry><cylinder>'
             f"<radius>0.085</radius><length>0.16</length></cylinder></geometry>{_material(dark)}</visual>")
    v.append(f'<visual name="lidar_window"><pose>{_f(co, 0, 1.85 - r, 0, 0, 0)}</pose><geometry><cylinder>'
             f"<radius>0.087</radius><length>0.04</length></cylinder></geometry>"
             f"{_material((0.15, 0.2, 0.28), emissive=0.15)}</visual>")
    return "".join(v)


def ego_vehicle(start, params, g: GzVehicleGeometry = GZ_GEOMETRY, variant: str = EGO_VARIANT,
                lidar: bool = False) -> str:
    """Prius-looking Ackermann car. Model frame = rear axle centre on the ground. Rear wheels
    are velocity-commanded, front steering joints position-commanded (topics /ego/*)."""
    cat, assets = _catalog()
    PRIUS_OBJ = str(assets / cat[variant]["mesh"])  # same groups/submeshes as the Fuel original
    x, y, yaw = start
    L, r, half = params.wheelbase, g.wheel_radius, g.track / 2.0
    co = params.center_offset
    length, width = params.length, params.width
    steer_lim = math.radians(50.0)  # inner wheel exceeds the bicycle max_steer (Ackermann)
    z_bottom = 0.15 - r  # body bottom in the chassis frame (chassis frame at axle height)

    # Prius mesh: shrink along the car so that its wheel arches sit on the repo's wheelbase
    k = L / (PRIUS_REAR_AXLE_Y - PRIUS_FRONT_AXLE_Y)
    body_scale = (0.01, 0.01 * k, 0.01)
    body_pose = (PRIUS_REAR_AXLE_Y * k, 0.0, -PRIUS_WHEEL_Z, 0, 0, math.pi / 2)
    body = "".join(_mesh_visual(f"prius_{sm.lower()}", PRIUS_OBJ, body_pose, body_scale, sm)
                   for sm in ("Hybrid", "Hybrid_Interior", "Hybrid_Windows"))

    def wheel_link(name: str, px: float, py: float, parent_steer: bool) -> str:
        m = g.wheel_mass
        i_axis, i_other = 0.5 * m * r**2, m / 12 * (3 * r**2 + g.wheel_width**2)
        left = py > 0
        sub = "Wheel_Front_Left_" if left else "Wheel_Front_Right"
        geom = f"<geometry><cylinder><radius>{r}</radius><length>{g.wheel_width}</length></cylinder></geometry>"
        return f"""
      <link name="wheel_{name}"><pose>{_f(px, py, r, 0, 0, 0)}</pose>
        <inertial><mass>{m}</mass><inertia><ixx>{i_other:.4f}</ixx><iyy>{i_axis:.4f}</iyy><izz>{i_other:.4f}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="col"><pose>0 0 0 {-math.pi / 2:.6f} 0 0</pose>{geom}
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        {_mesh_visual("tire", PRIUS_OBJ, (0, 0.04 if left else -0.04, 0, 0, 0, math.pi / 2), (0.01, 0.01, 0.01),
                      sub, center=True)}
      </link>"""

    def steer_link(name: str, py: float) -> str:
        return f"""
      <link name="steer_{name}"><pose>{_f(L, py, r, 0, 0, 0)}</pose>
        <inertial><mass>5</mass><inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.05</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      </link>"""

    def pos_ctrl(joint: str, topic: str) -> str:
        return f"""
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>{joint}</joint_name><topic>{topic}</topic>
      <use_velocity_commands>true</use_velocity_commands>
      <p_gain>12</p_gain><i_gain>0</i_gain><d_gain>0</d_gain><cmd_max>3</cmd_max><cmd_min>-3</cmd_min>
    </plugin>"""

    def vel_ctrl(joint: str, topic: str) -> str:
        return f"""
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>{joint}</joint_name><topic>{topic}</topic><initial_velocity>0</initial_velocity>
    </plugin>"""

    def inertia_box(m, sx, sy, sz):
        return (f"<inertia><ixx>{m / 12 * (sy**2 + sz**2):.4f}</ixx><iyy>{m / 12 * (sx**2 + sz**2):.4f}</iyy>"
                f"<izz>{m / 12 * (sx**2 + sy**2):.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>")

    bm = g.body_mass
    return f"""
    <model name="ego"><pose>{_f(x, y, 0.0, 0, 0, yaw)}</pose>
      <link name="chassis"><pose>0 0 {r:.4f} 0 0 0</pose>
        <inertial><pose>{_f(co, 0, 0.2, 0, 0, 0)}</pose><mass>{bm}</mass>{inertia_box(bm, length, width, 1.0)}</inertial>
        {_box_collision("body_col", (co, 0, z_bottom + 0.6, 0, 0, 0), (length, width, 1.2), mu=0.5)}
        {body}
        {lidar_sensor(params, r) if lidar else ""}
        {lidar_mount(r) if lidar else ""}
        {corner_lidars(params, r) if lidar else ""}
      </link>
      {wheel_link("rl", 0.0, half, False)}{wheel_link("rr", 0.0, -half, False)}
      {steer_link("fl", half)}{steer_link("fr", -half)}
      {wheel_link("fl", L, half, True)}{wheel_link("fr", L, -half, True)}

      <joint name="rl_joint" type="revolute"><parent>chassis</parent><child>wheel_rl</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz></axis></joint>
      <joint name="rr_joint" type="revolute"><parent>chassis</parent><child>wheel_rr</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz></axis></joint>
      <joint name="steer_fl_joint" type="revolute"><parent>chassis</parent><child>steer_fl</child>
        <axis><xyz expressed_in="__model__">0 0 1</xyz>
          <limit><lower>{-steer_lim:.4f}</lower><upper>{steer_lim:.4f}</upper><effort>1e6</effort></limit></axis></joint>
      <joint name="steer_fr_joint" type="revolute"><parent>chassis</parent><child>steer_fr</child>
        <axis><xyz expressed_in="__model__">0 0 1</xyz>
          <limit><lower>{-steer_lim:.4f}</lower><upper>{steer_lim:.4f}</upper><effort>1e6</effort></limit></axis></joint>
      <joint name="fl_joint" type="revolute"><parent>steer_fl</parent><child>wheel_fl</child>
        <axis><xyz expressed_in="steer_fl">0 1 0</xyz></axis></joint>
      <joint name="fr_joint" type="revolute"><parent>steer_fr</parent><child>wheel_fr</child>
        <axis><xyz expressed_in="steer_fr">0 1 0</xyz></axis></joint>
      {pos_ctrl("steer_fl_joint", "/ego/steer_fl")}{pos_ctrl("steer_fr_joint", "/ego/steer_fr")}
      {vel_ctrl("rl_joint", "/ego/wheel_rl")}{vel_ctrl("rr_joint", "/ego/wheel_rr")}
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>map</odom_frame><robot_base_frame>base_link</robot_base_frame>
        <odom_topic>/ego/odom</odom_topic><dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency>
      </plugin>
    </model>"""


def is_street(kind: str) -> bool:
    """Parallel parking happens on a street; perpendicular / angled stalls in a parking lot."""
    return kind not in ("perpendicular", "angled")


# ============================================================================ themes
# Light: sun direction (from the sun), colour, intensity, ambient, background. The repo's
# fixed scenarios use "default"; random scenarios draw a theme + time of day from their name.
LIGHTS = {
    "noon": {"dir": (-0.35, 0.45, -0.82), "sun": (1.0, 0.97, 0.9), "int": 1.2, "amb": 0.50, "bg": (0.62, 0.75, 0.9)},
    "morning": {"dir": (0.75, 0.35, -0.45), "sun": (1.0, 0.92, 0.80), "int": 1.1, "amb": 0.42, "bg": (0.70, 0.78, 0.88)},
    "afternoon": {"dir": (-0.65, 0.35, -0.55), "sun": (1.0, 0.93, 0.82), "int": 1.15, "amb": 0.45,
                  "bg": (0.62, 0.74, 0.88)},
    "golden": {"dir": (-0.85, 0.25, -0.30), "sun": (1.0, 0.72, 0.45), "int": 1.25, "amb": 0.33, "bg": (0.85, 0.66, 0.5)},
    "overcast": {"dir": (-0.2, 0.2, -0.95), "sun": (0.78, 0.78, 0.80), "int": 0.7, "amb": 0.65, "bg": (0.72, 0.74, 0.76)},
}
THEMES = {
    "default": {"light": "noon"},
    "town": {"buildings": "plaster", "sidewalk_rgb": (0.72, 0.62, 0.55), "curb_rgb": (0.78, 0.76, 0.72)},
    "city": {"buildings": "mixed", "sidewalk_rgb": (0.66, 0.66, 0.66), "curb_rgb": (0.84, 0.84, 0.82)},
    "brick": {"buildings": "brick", "sidewalk_rgb": (0.70, 0.69, 0.66), "lot_edge": "hedge"},
    "park": {"lot_edge": "hedge", "sidewalk_rgb": (0.76, 0.72, 0.64)},
}


def pick_theme(cfg: dict) -> dict:
    """Default look for the repo's scenarios; a random but reproducible one for random_* scenarios."""
    import random as _random
    name = str(cfg.get("name", ""))
    if not name.startswith("random"):
        return {**THEMES["default"], "name": "default"}
    rng = _random.Random("theme:" + name)
    key = rng.choice([k for k in THEMES if k != "default"])
    light = rng.choice(list(LIGHTS))
    return {**THEMES[key], "name": key, "light": light, "seed": rng.randrange(10**6)}


# ---------------------------------------------------------------------------- buildings
FACADE_STYLES = {
    "plaster": [(0.86, 0.80, 0.68), (0.80, 0.84, 0.86), (0.90, 0.86, 0.78), (0.78, 0.72, 0.66), (0.84, 0.76, 0.62)],
    "brick": [(0.55, 0.27, 0.20), (0.62, 0.33, 0.24), (0.48, 0.25, 0.20)],
    "glass": [(0.30, 0.38, 0.45), (0.24, 0.30, 0.34)],
}


def _facade_texture(style: str, base: tuple, cols: int, floors: int, seed: int) -> Path:
    """Procedurally drawn facade (own work, no licence issue), cached by its parameters.
    The whole texture maps onto one box face: ``cols`` x ``floors`` windows."""
    import numpy as np
    from PIL import Image, ImageDraw

    out_dir = Path(__file__).resolve().parents[1] / "assets" / "textures" / "facades"
    out_dir.mkdir(parents=True, exist_ok=True)
    key = f"{style}_{'%02x%02x%02x' % tuple(int(c * 255) for c in base)}_{cols}x{floors}_{seed}"
    path = out_dir / f"facade_{key}.png"
    if path.exists():
        return path
    rng = np.random.default_rng(seed)
    W = H = 512
    noise = rng.normal(0.0, 0.035, (H, W, 1))
    img = np.clip(np.array(base)[None, None, :] + noise, 0, 1)
    if style == "brick":  # mortar lines
        for yy in range(0, H, 6):
            img[yy, :, :] = np.clip(img[yy, :, :] + 0.18, 0, 1)
    im = Image.fromarray((img * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    cw, fh = W / cols, H / floors
    for f in range(floors):
        for c in range(cols):
            if style == "glass":
                x0, y0, x1, y1 = c * cw + 2, f * fh + 2, (c + 1) * cw - 2, (f + 1) * fh - 6
                tone = int(rng.uniform(70, 120))
                d.rectangle([x0, y0, x1, y1], fill=(tone - 20, tone + 5, tone + 30))
                d.line([x0, (y0 + y1) / 2, x1, (y0 + y1) / 2], fill=(150, 160, 170), width=1)
                continue
            ground = f == floors - 1
            mx, my = cw * (0.18 if not ground else 0.08), fh * (0.22 if not ground else 0.12)
            x0, y0, x1, y1 = c * cw + mx, f * fh + my, (c + 1) * cw - mx, (f + 1) * fh - my * (0.8 if ground else 1.3)
            d.rectangle([x0 - 3, y0 - 3, x1 + 3, y1 + 3], fill=(235, 232, 225))  # frame
            lit = rng.random() < 0.08
            glass = (205, 185, 120) if lit else tuple(int(v) for v in rng.uniform([40, 55, 70], [70, 85, 105]))
            d.rectangle([x0, y0, x1, y1], fill=glass)
            if not ground:
                d.line([(x0 + x1) / 2, y0, (x0 + x1) / 2, y1], fill=(225, 222, 215), width=2)
                d.rectangle([x0 - 5, y1 + 3, x1 + 5, y1 + 7], fill=(200, 198, 190))  # sill
    im.save(path)
    return path


def buildings(ax0: float, ax1: float, front_y: float, theme: dict) -> str:
    """A row of box buildings with facade textures; front faces at y = front_y (south of it)."""
    import random as _random
    rng = _random.Random(theme.get("seed", 0))
    vis = []
    x, k = ax0 - 8.0, 0
    while x < ax1 + 8.0:
        style = theme["buildings"]
        if style == "mixed":
            style = rng.choice(["plaster", "glass", "brick", "plaster"])
        width = rng.uniform(10.0, 22.0)
        depth = rng.uniform(10.0, 14.0)
        floors = rng.randint(2, 4) if style != "glass" else rng.randint(5, 9)
        height = floors * 3.2 + 0.6
        cols = max(2, round(width / 3.2))
        base = rng.choice(FACADE_STYLES[style])
        tex = _facade_texture(style, base, cols, floors, rng.randrange(1000))
        cx, cy = x + width / 2, front_y - depth / 2
        vis.append(f'<visual name="bld_{k}"><pose>{_f(cx, cy, height / 2, 0, 0, 0)}</pose><geometry><box>'
                   f"<size>{_f(width, depth, height)}</size></box></geometry>{_textured(tex, 0.8)}</visual>")
        vis.append(_box_visual(f"roof_{k}", (cx, cy, height + 0.15, 0, 0, 0), (width + 0.3, depth + 0.3, 0.3),
                               (0.25, 0.25, 0.27)))
        if style != "glass" and rng.random() < 0.75:  # shop on the ground floor
            from parking_gz.scene_dressing import shop_front
            vis += shop_front(k, cx, front_y, width, rng)
        x += width + rng.uniform(1.5, 6.0)
        k += 1
    # second, taller row behind (depth of the street block)
    x = ax0 - 12.0 + rng.uniform(0, 6)
    while x < ax1 + 12.0:
        style = theme["buildings"] if theme["buildings"] != "mixed" else rng.choice(["glass", "plaster", "glass"])
        width, depth = rng.uniform(14.0, 28.0), rng.uniform(12.0, 18.0)
        floors = rng.randint(5, 9) if style != "glass" else rng.randint(9, 16)
        height = floors * 3.2 + 0.6
        tex = _facade_texture(style, rng.choice(FACADE_STYLES[style]), max(2, round(width / 3.2)), floors,
                              rng.randrange(1000))
        cx, cy = x + width / 2, front_y - 18.0 - depth / 2
        vis.append(f'<visual name="bld2_{k}"><pose>{_f(cx, cy, height / 2, 0, 0, 0)}</pose><geometry><box>'
                   f"<size>{_f(width, depth, height)}</size></box></geometry>{_textured(tex, 0.8)}</visual>")
        vis.append(_box_visual(f"roof2_{k}", (cx, cy, height + 0.15, 0, 0, 0), (width + 0.3, depth + 0.3, 0.3),
                               (0.25, 0.25, 0.27)))
        x += width + rng.uniform(2.0, 8.0)
        k += 1
    return f'<model name="buildings"><static>true</static><link name="link">{"".join(vis)}</link></model>'


# ============================================================================ surroundings
SLOT_END_MARGIN = 0.4  # [m] painted room beyond the first / last car of the row
SLOT_STANDARD = 6.0  # [m] length of the empty slots painted into a long free stretch


def street_slot_dividers(cfg: dict, x0: float, x1: float, car_length: float = 4.5):
    """Parallel parking row as one continuous strip of slots: [(xa, xb, is_target)].

    Every parked car in the target slot's row gets a slot that reaches the neighbouring slots, so
    the row has no unpainted stretches and the target slot reads as one of the row's slots (a slot
    drawn around each car separately left gaps of different lengths between the slots). Between two
    cars the divider is the middle of the gap; next to the target slot it is the slot's own (yellow)
    edge, so a neighbour over the line is shown over the line. A free stretch longer than
    SLOT_STANDARD is painted as empty slots."""
    spot = cfg["spot"]
    scx, scy, L, W = float(spot["center"][0]), float(spot["center"][1]), float(spot["length"]), float(spot["width"])
    if cfg.get("slot_pitch"):  # random streets: painted slots of one length, the target is one of them
        pitch, a, b = float(cfg["slot_pitch"]), scx - L / 2, scx + L / 2
        slots = [(a, b, True)]
        while a - pitch > x0 - 1e-6:
            slots.insert(0, (a - pitch, a, False))
            a -= pitch
        while b + pitch < x1 + 1e-6:
            slots.append((b, b + pitch, False))
            b += pitch
        return slots
    items = [(scx - L / 2, scx + L / 2, True)]
    for obs in cfg.get("obstacles", []):
        if not is_vehicle(obs):
            continue
        ocx, ocy, oyaw = (float(v) for v in obs["center"])
        if abs(ocy - scy) > W / 2 + 0.3 or abs(math.sin(math.radians(oyaw))) > 0.5:
            continue  # another row (the opposite kerb) or not parked along the street
        half = float(obs.get("length", car_length)) / 2
        items.append((ocx - half, ocx + half, False))
    items.sort(key=lambda it: (it[0] + it[1]) / 2)
    edges = [items[0][0] if items[0][2] else items[0][0] - SLOT_END_MARGIN]
    slots = []
    for a, b in zip(items, items[1:]):
        if a[2] or b[2]:  # the target slot's own edge
            cut_a = cut_b = a[1] if a[2] else b[0]
            fill = []
        else:
            gap = b[0] - a[1]
            if gap <= SLOT_STANDARD:
                cut_a = cut_b = (a[1] + b[0]) / 2
                fill = []
            else:  # a long free stretch: close both car slots, empty slots in between
                cut_a, cut_b = a[1] + SLOT_END_MARGIN, b[0] - SLOT_END_MARGIN
                n = max(1, round((cut_b - cut_a) / SLOT_STANDARD))
                fill = [cut_a + (cut_b - cut_a) * k / n for k in range(n + 1)]
        slots.append((edges[-1], cut_a, a[2]))
        for fa, fb in zip(fill, fill[1:]):
            slots.append((fa, fb, False))
        edges.append(cut_b)
    last = items[-1]
    slots.append((edges[-1], last[1] if last[2] else last[1] + SLOT_END_MARGIN, last[2]))
    return [(max(xa, x0), min(xb, x1), t) for xa, xb, t in slots if min(xb, x1) - max(xa, x0) > 0.3]


def street_slot_lines(cfg: dict, x0: float, x1: float, rgb, lw: float = 0.1) -> list[str]:
    """White slot markings of the parallel row (see street_slot_dividers): the street-side line and a
    divider at every slot boundary. The target slot keeps its yellow rectangle (drawn elsewhere);
    white is not painted over it (same height -> flicker). Cars outside the row keep a slot of
    their own."""
    spot = cfg["spot"]
    scy, W = float(spot["center"][1]), float(spot["width"])
    ya, yb = scy - W / 2, scy + W / 2
    vis = []
    slots = street_slot_dividers(cfg, x0, x1)
    done = {round(e, 3) for xa, xb, t in slots if t for e in (xa, xb)}  # yellow edges
    for k, (xa, xb, t) in enumerate(slots):
        if t:
            continue
        vis.append(_line(f"slot_edge_{k}", (xa, yb), (xb, yb), lw, rgb))
        for j, xe in enumerate((xa, xb)):
            if round(xe, 3) not in done:
                done.add(round(xe, 3))
                vis.append(_line(f"slot_div_{k}_{j}", (xe, ya), (xe, yb), lw, rgb))
    for i, obs in enumerate(cfg.get("obstacles", [])):  # vehicles of another row
        if is_vehicle(obs):
            ocx, ocy, oyaw = (float(v) for v in obs["center"])
            if abs(ocy - scy) > W / 2 + 0.3 or abs(math.sin(math.radians(oyaw))) > 0.5:
                slot_len = max(float(obs.get("length", 4.5)) + 0.6, 5.0)
                vis.append(_rect_lines(f"slot_{i}", ocx, ocy, math.radians(oyaw), slot_len, W, rgb, lw))
    return vis


def scenery(cfg: dict, bounds, kind: str, theme: dict | None = None) -> str:
    """Street (parallel) or parking lot (perpendicular) around the scenario workspace.

    Collision only where the scenario itself has an obstacle-like boundary: the curb at
    y_min (parallel) or the back wall at y_min (perpendicular). Every other workspace bound
    is a painted line -- the planner never leaves the workspace anyway.
    """
    theme = theme or THEMES["default"]
    tex = _texture_dir()
    asphalt, grass = tex / "asphalt.png", tex / "grass_grass_dry.png"
    x0, y0, x1, y1 = bounds
    street = is_street(kind)
    ext = 25.0 if street else 12.0  # asphalt beyond the workspace along x
    road_y1 = y1 + 3.5 if street else y1  # parallel: opposite lane beyond the workspace
    sw = 2.5  # sidewalk width
    ax0, ax1 = x0 - ext, x1 + ext

    vis, col, models = [], [], []
    # ground: grass around, asphalt on the road / lot
    vis.append(_tiles("grass", ax0 - 20, y0 - sw - 30, ax1 + 20, road_y1 + sw + 20, 10.0, -0.004, grass,
                      retro=GRASS_REFLECTIVITY))
    from parking_gz import scene_dressing as dress
    vis.append(_tiles("asphalt", ax0, y0, ax1, road_y1, 4.0, 0.0, dress.asphalt_variants(asphalt),
                      retro=ASPHALT_REFLECTIVITY))

    concrete, curb_rgb = theme.get("sidewalk_rgb", (0.70, 0.69, 0.66)), theme.get("curb_rgb", (0.80, 0.80, 0.78))
    pavers = dress.paver_texture(concrete)
    w = ax1 - ax0
    # south: curb + sidewalk (street) or wall + sidewalk (lot) -- this one collides
    if street:
        curb_h = 0.15
        pose, size = ((ax0 + ax1) / 2, y0 - 0.1, curb_h / 2, 0, 0, 0), (w, 0.2, curb_h)
        vis.append(_box_visual("curb_s", pose, size, curb_rgb))
        col.append(_box_collision("curb_s_col", pose, size))
    elif theme.get("lot_edge") == "hedge":
        pose, size = ((ax0 + ax1) / 2, y0 - 0.4, 0.55, 0, 0, 0), (w, 0.8, 1.1)
        vis.append(_box_visual("hedge_s", pose, size, (0.16, 0.33, 0.12)))
        col.append(_box_collision("hedge_s_col", pose, size))
    else:
        wall_h = 0.9
        pose, size = ((ax0 + ax1) / 2, y0 - 0.15, wall_h / 2, 0, 0, 0), (w, 0.3, wall_h)
        vis.append(_box_visual("wall_s", pose, size, theme.get("wall_rgb", (0.62, 0.6, 0.57))))
        col.append(_box_collision("wall_s_col", pose, size))
    # sidewalks: paver texture on 2 m tiles (0.14 m high slabs)
    vis.append(_tiles("sidewalk_s", ax0, y0 - 0.2 - sw, ax1, y0 - 0.2, 2.0, 0.07, pavers, thickness=0.14))
    # north: curb + sidewalk (visual)
    vis.append(_box_visual("curb_n", ((ax0 + ax1) / 2, road_y1 + 0.1, 0.075, 0, 0, 0), (w, 0.2, 0.15), curb_rgb))
    vis.append(_tiles("sidewalk_n", ax0, road_y1 + 0.2, ax1, road_y1 + 0.2 + sw, 2.0, 0.07, pavers, thickness=0.14))
    # furniture, markings, pedestrians (visual only, outside the workspace)
    n_walk_c = road_y1 + 0.2 + sw / 2
    d_vis, d_models = dress.dressing(cfg, bounds, kind, theme, {"ax0": ax0, "ax1": ax1, "road_y1": road_y1, "sw": sw,
                                                                 "s_side": y0 - 0.2 - sw, "n_walk": n_walk_c})
    vis += d_vis
    models += d_models

    # markings: workspace edges, centre line, slots
    white, yellow = (0.95, 0.95, 0.95), (1.0, 0.82, 0.1)
    if street:
        n = int((ax1 - ax0) // 6)
        for k in range(n):  # dashed centre line on the workspace's upper bound
            xa = ax0 + 6 * k + 1.5
            vis.append(_line(f"centre_{k}", (xa, y1), (xa + 3.0, y1), 0.12, white))
    elif kind == "angled":
        vis.append(_line("lot_edge_n", (x0, y1 - 0.15), (x1, y1 - 0.15), 0.15, white))
        theta = math.radians(float(cfg["angle_deg"]))
        w, depth = float(cfg["spot"]["width"]), float(cfg["spot"]["length"])
        pitch, sx0 = float(cfg["stall_pitch"]), float(cfg["stall_x0"])
        cy = 0.2 + (depth / 2) * math.sin(theta) + (w / 2) * math.cos(theta)
        rows = [(False, -theta)] + ([(True, theta)] if int(cfg.get("rows", 1)) == 2 else [])
        for north, psi in rows:
            ux, uy = math.cos(psi), math.sin(psi)
            nx, ny = -uy, ux
            side = 1.0 if nx > 0 else -1.0  # the stall's lateral direction that points to -x is -side*n
            yc = (y1 - cy) if north else (y0 + cy)
            k = 0
            while sx0 + (k + 0.5) * pitch < x1 + pitch:
                # the -x side of stall k: from its centre, half a width sideways, full depth along the axis
                cx = sx0 + (k + 0.5) * pitch
                bx, by = cx - side * nx * w / 2, yc - side * ny * w / 2
                a = (bx + ux * depth / 2, by + uy * depth / 2)
                b = (bx - ux * depth / 2, by - uy * depth / 2)
                if x0 + 0.2 < min(a[0], b[0]) and max(a[0], b[0]) < x1 - 0.2:
                    vis.append(_line(f"astall_{'n' if north else 's'}_{k}", a, b, 0.12, white))
                k += 1
            # front line of the row (aisle side)
            front_y = (y1 - 2 * cy + 0.2) if north else (y0 + 2 * cy - 0.2)
            vis.append(_line(f"arow_front_{'n' if north else 's'}", (x0, front_y), (x1, front_y), 0.08, white))
    else:
        vis.append(_line("lot_edge_n", (x0, y1 - 0.15), (x1, y1 - 0.15), 0.15, white))
        # stall dividers along the whole row, aligned with the target spot
        spot = cfg.get("spot")
        if spot:
            pitch, depth = float(spot["width"]), float(spot["length"])
            cx = float(spot["center"][0])
            k0, k1 = math.floor((x0 - cx) / pitch), math.ceil((x1 - cx) / pitch)
            # a second row across the aisle (random lots): the lot is deeper than one row + aisle
            aisle = float(cfg.get("aisle_width", y1 - y0 - depth))
            two_rows = (y1 - y0) >= 2 * depth + aisle - 0.01
            for k in range(k0, k1 + 1):
                xl = cx + (k + 0.5) * pitch
                if x0 < xl < x1:
                    vis.append(_line(f"stall_{k}", (xl, y0), (xl, y0 + depth), 0.12, white))
                    if two_rows:
                        vis.append(_line(f"stall_n_{k}", (xl, y1 - depth), (xl, y1), 0.12, white))
            vis.append(_line("stall_front", (x0, y0 + depth), (x1, y0 + depth), 0.08, white))
            if two_rows:
                vis.append(_line("stall_front_n", (x0, y1 - depth), (x1, y1 - depth), 0.08, white))
    for side, xe in (("w", x0), ("e", x1)):  # workspace ends
        vis.append(_line(f"end_{side}", (xe, y0), (xe, y1), 0.1, (0.9, 0.9, 0.9)))
    spot = cfg.get("spot")
    if spot:
        vis.append(_rect_lines("spot", float(spot["center"][0]), float(spot["center"][1]),
                               math.radians(float(spot.get("yaw", 0.0))), float(spot["length"]),
                               float(spot["width"]), yellow, 0.14))
        if street:
            vis += street_slot_lines(cfg, x0, x1, white)

    # props (static Fuel models, placed well outside the workspace)
    s_side = y0 - 0.2 - sw  # back edge of the south sidewalk
    n_walk = road_y1 + 0.2 + sw / 2
    xs = [ax0 + 6 + 12 * k for k in range(int((ax1 - ax0 - 6) // 12) + 1)]
    for k, xl in enumerate(xs):
        models.append(_include(f"lamp_s_{k}", "Lamp Post", (xl, y0 - 0.6, 0.14, 0, 0, -math.pi / 2)))
        models.append(_include(f"lamp_n_{k}", "Lamp Post", (xl + 6, n_walk + 0.6, 0.14, 0, 0, math.pi / 2)))
        tree = "Oak tree" if k % 2 == 0 else "Pine Tree"
        models.append(_include(f"tree_s_{k}", tree, (xl + 6, s_side - 3.0, 0, 0, 0, 0.7 * k)))
        if k % 2 == 1:
            models.append(_include(f"tree_n_{k}", "Pine Tree", (xl, n_walk + sw + 2.5, 0, 0, 0, 0)))
    if theme.get("buildings"):  # a row of procedural buildings behind the south sidewalk
        models.append(buildings(ax0, ax1, s_side - 7.0, theme))
    else:  # second row of trees (Fuel House 1-3 / Gas Station render black in ogre2 -> not used)
        for k, xt in enumerate(range(int(ax0) + 3, int(ax1), 9)):
            tree = "Pine Tree" if k % 3 else "Oak tree"
            models.append(_include(f"tree_b_{k}", tree, (xt, s_side - 9.0 - 3.0 * (k % 2), 0, 0, 0, 1.3 * k)))
    models.append(_include("stop_sign", "Stop Sign", (x1 + 2.0, y0 - 0.8, 0.14, 0, 0, math.pi / 2)))
    # (Fuel "Fire hydrant" is not used: its diffuse texture is missing on Fuel.)
    # Note: `gz sdf -k` cannot resolve Fuel <include>s and reports them as errors; gz sim loads them.

    link = "".join(col) + "".join(vis)
    return (f'<model name="scenery"><static>true</static><link name="link">{link}</link></model>'
            + "".join(models))


def goal_marker(goal, cfg: dict | None = None) -> str:
    cfg = cfg or {}
    if cfg.get("goal_mode") == "auto" and "spot" in cfg:
        # nose-in or tail-in is decided by the planner at run time -> a marker without direction
        sx, sy = map(float, cfg["spot"]["center"])
        vis = (_box_visual("dot", (0, 0, 0.014, 0, 0, math.pi / 4), (0.35, 0.35, 0.004), (0.1, 0.9, 0.2),
                           emissive=0.5, shadows=False))
        return (f'<model name="goal_marker"><static>true</static><pose>{_f(sx, sy, 0, 0, 0, 0)}</pose>'
                f'<link name="link">{vis}</link></model>')
    x, y, yaw = goal
    vis = (_box_visual("shaft", (0.35, 0, 0.014, 0, 0, 0), (0.7, 0.08, 0.004), (0.1, 0.9, 0.2), emissive=0.5,
                       shadows=False)
           + _box_visual("head", (0.75, 0, 0.014, 0, 0, math.pi / 4), (0.25, 0.25, 0.004), (0.1, 0.9, 0.2),
                         emissive=0.5, shadows=False))
    return (f'<model name="goal_marker"><static>true</static><pose>{_f(x, y, 0, 0, 0, yaw)}</pose>'
            f'<link name="link">{vis}</link></model>')


# ============================================================================ world
def gui_block(bounds) -> str:
    x0, y0, x1, y1 = bounds
    cx = (x0 + x1) / 2
    dist = max(x1 - x0, 2.2 * (y1 - y0), 12.0) * 0.5  # deep lots (two rows) need a higher view
    cam = (cx, y1 + dist * 0.8, dist * 0.65, 0, 0.6, -math.pi / 2)
    floating = ('<property key="resizable" type="bool">false</property><property key="width" type="double">5'
                '</property><property key="height" type="double">5</property><property key="state" '
                'type="string">floating</property><property key="showTitleBar" type="bool">false</property>')
    return f"""
  <gui fullscreen="0">
    <plugin filename="MinimalScene" name="3D View">
      <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property>
        <property type="string" key="state">docked</property></gz-gui>
      <engine>ogre2</engine><scene>scene</scene>
      <ambient_light>0.45 0.45 0.45</ambient_light><background_color>0.62 0.75 0.9</background_color>
      <camera_pose>{_f(*cam)}</camera_pose>
      <camera_clip><near>0.1</near><far>1000</far></camera_clip>
    </plugin>
    <plugin filename="GzSceneManager" name="Scene Manager"><gz-gui>{floating}</gz-gui></plugin>
    <plugin filename="InteractiveViewControl" name="Interactive view control"><gz-gui>{floating}</gz-gui></plugin>
    <plugin filename="CameraTracking" name="Camera Tracking"><gz-gui>{floating}</gz-gui></plugin>
    <plugin filename="SelectEntities" name="Select entities"><gz-gui>{floating}</gz-gui></plugin>
    <plugin filename="Spawn" name="Spawn entities"><gz-gui>{floating}</gz-gui></plugin>
    <plugin filename="TransformControl" name="Transform control">
      <gz-gui><title>Transform control</title>
        <anchors target="3D View"><line own="left" target="left"/><line own="top" target="top"/></anchors>
        <property key="resizable" type="bool">false</property><property key="width" type="double">230</property>
        <property key="height" type="double">50</property><property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property>
        <property key="cardBackground" type="string">#666666</property></gz-gui>
    </plugin>
    <plugin filename="Shapes" name="Shapes">
      <gz-gui><title>Shapes</title>
        <anchors target="Transform control"><line own="left" target="right"/><line own="top" target="top"/></anchors>
        <property key="resizable" type="bool">false</property><property key="width" type="double">200</property>
        <property key="height" type="double">50</property><property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property>
        <property key="cardBackground" type="string">#666666</property></gz-gui>
    </plugin>
    <plugin filename="WorldControl" name="World control">
      <gz-gui><title>World control</title><property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property><property type="double" key="height">72</property>
        <property type="double" key="z">1</property><property type="string" key="state">floating</property>
        <anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors>
      </gz-gui>
      <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
    </plugin>
    <plugin filename="WorldStats" name="World stats">
      <gz-gui><title>World stats</title><property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property><property type="double" key="height">110</property>
        <property type="double" key="width">290</property><property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors>
      </gz-gui>
      <sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor>
      <iterations>true</iterations>
    </plugin>
    <plugin filename="EntityTree" name="Entity tree"><gz-gui><property type="string" key="state">docked_collapsed</property></gz-gui></plugin>
  </gui>"""


def decor_traffic(cfg: dict, bounds, kind: str) -> str:
    """Parked vehicles outside the workspace, deterministic per scenario name:
    street -> along the opposite curb (facing the other way), lot -> beyond the lot ends."""
    import random as _random
    cat, assets = _catalog()
    rng = _random.Random(cfg.get("name", "scene"))
    x0, y0, x1, y1 = bounds
    pool = [v for v in cat.values() if _not_red(v)]
    big = [v for v in pool if v["category"] in ("bus", "truck", "van")]
    out = []
    if is_street(kind):
        curb_y = y1 + 3.5  # opposite curb (see scenery)
        x = x0 - 20.0 + rng.uniform(0, 6)
        k = 0
        while x < x1 + 20.0:
            v = rng.choice(big) if rng.random() < 0.3 else rng.choice([c for c in pool if c["category"] == "car"])
            if rng.random() < 0.8:
                out.append(decor_vehicle(f"traffic_{k}", v, assets, x + v["length"] / 2,
                                         curb_y - 0.3 - v["width"] / 2, math.pi))
                k += 1
            x += v["length"] + rng.uniform(1.0, 6.0)
    else:  # lot: vans / short trucks next to the lot ends (asphalt reaches 12 m beyond them)
        short = [v for v in big if v["length"] < 8.0]
        for k, (xa, side) in enumerate(((x0 - 2.5, -1), (x1 + 2.5, 1))):
            v = rng.choice(short)
            out.append(decor_vehicle(f"traffic_{k}", v, assets, xa + side * v["length"] / 2,
                                     y0 + 2.0, 0.0 if side > 0 else math.pi))
    return "".join(out)


def record_camera(env, cfg: dict, out_dir: str, rate: float = 15.0) -> str:
    """Static recording camera (video of a run, headless): an oblique view over the slot from
    the open side of the workspace, wide enough to see the approach. It publishes on
    /record/image; ``record_video --grab <out_dir>`` saves the frames named by their sim time
    (gz renders a camera only while someone subscribes; out_dir is unused here)."""
    x0, y0, x1, y1 = env.bounds
    spot = cfg.get("spot") or {}
    cx, cy = (spot.get("center") or [(x0 + x1) / 2, (y0 + y1) / 2])[:2]
    cx = min(max(float(cx) - 3.0, x0 + 8.0), x1 - 8.0)  # a little towards the approach side
    tx, ty = cx, float(cy) + 1.0  # look-at point: just beside the slot
    px, py, pz = cx, y1 + 4.0, 20.0  # high above the open side: steep view, over lamps and vans
    yaw = math.atan2(ty - py, tx - px)
    pitch = math.atan2(pz, math.hypot(tx - px, ty - py))
    return f"""
    <model name="cam_record"><static>true</static><pose>{_f(px, py, pz, 0, pitch, yaw)}</pose>
      <link name="link"><sensor name="record" type="camera">
        <update_rate>{rate}</update_rate><always_on>true</always_on><topic>/record/image</topic>
        <camera><horizontal_fov>1.45</horizontal_fov><image><width>1280</width><height>720</height></image>
          <clip><near>0.3</near><far>200</far></clip></camera>
      </sensor></link>
    </model>"""


def build_world(scenario: str, repo: str | None = None, lidar: bool = False, record: str = "") -> str:
    add_repo_to_path(repo)
    from src.common.utils import SCENARIO_DIR
    from src.environment.parking_env import ParkingEnv

    env = ParkingEnv.from_scenario(scenario)
    scenario_file = Path(scenario) if scenario.endswith((".yaml", ".yml")) else SCENARIO_DIR / f"{scenario}.yaml"
    cfg = yaml.safe_load(scenario_file.read_text(encoding="utf-8"))
    p = env.params

    models = []
    for i, obs in enumerate(cfg.get("obstacles", [])):
        if is_vehicle(obs):
            models.append(parked_car(i, obs, p))
        else:
            models.append(polygon_obstacle(i, obs["points"], float(obs.get("height", 1.0))))
    for k, ped in enumerate(cfg.get("pedestrians", [])):
        x, y, yaw_deg = ped["pose"]
        models.append(pedestrian(ped.get("name", f"pedestrian_{k}"), float(x), float(y), math.radians(float(yaw_deg))))
    models.append(goal_marker(env.goal, cfg))
    theme = pick_theme(cfg)
    light = LIGHTS[theme["light"]]
    models.append(scenery(cfg, env.bounds, env.scenario_type, theme))
    models.append(decor_traffic(cfg, env.bounds, env.scenario_type))
    from parking_gz.scene_dressing import skyline
    models.append(skyline(env.bounds, env.bounds[1] - 0.2 - 2.5 - 7.0, theme))
    models.append(ego_vehicle(env.start, p, lidar=lidar))
    if record:
        models.append(record_camera(env, cfg, record))
    sensors = ('<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
               "<render_engine>ogre2</render_engine></plugin>") if (lidar or record) else ""

    return f"""<?xml version="1.0"?>
<sdf version="1.10">
<world name="parking">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  {sensors}
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <!-- theme: {theme["name"]}, light: {theme["light"]} -->
  <scene><ambient>{_f(light["amb"], light["amb"], light["amb"], 1)}</ambient><background>{_f(*light["bg"], 1)}</background><shadows>true</shadows>
    <sky></sky></scene>
  {gui_block(env.bounds)}
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose>
    <diffuse>{_f(*light["sun"], 1)}</diffuse><specular>0.3 0.3 0.3 1</specular><intensity>{light["int"]}</intensity>
    <direction>{_f(*light["dir"])}</direction></light>
  <model name="ground"><static>true</static>
    <link name="link">
      <collision name="col"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
      <visual name="far"><cast_shadows>false</cast_shadows><pose>0 0 -0.02 0 0 0</pose>
        <geometry><plane><normal>0 0 1</normal><size>1200 1200</size></plane></geometry>
        {_material((0.36, 0.42, 0.26))}</visual>
    </link>
  </model>
  {"".join(models)}
</world>
</sdf>
"""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="parallel_hard")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--repo", default=None, help="planning repo root (default: $PARKING_REPO or ~/autonomous-...)")
    ap.add_argument("--lidar", action="store_true", help="give the ego car the roof lidar")
    args, _ = ap.parse_known_args(argv)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(build_world(args.scenario, args.repo, args.lidar), encoding="utf-8")
    print(f"[gen_world] wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
