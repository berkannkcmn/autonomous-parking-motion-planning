"""Build a local, repaired vehicle library with real dimensions and colour variants.

Several Gazebo Fuel vehicles reference textures that do not exist where their .mtl/.dae
points (or point to other models). This tool copies each source model from the local Fuel
cache into ``assets/vehicles/<variant>/``, rewrites texture references to local files
(searching the other downloaded models for missing ones), tints grey body textures into
colour variants, measures the real size, and writes ``assets/vehicles/catalog.json``.

Catalog entry (per variant): mesh (relative to assets/), the visual transform that puts the
car with its front along +x, centred on the origin with the wheels on z = 0 (``scale``,
``yaw``, ``offset``), the real ``length`` / ``width`` / ``height`` [m] and the top-view
``outline`` of the body (polygon, catalog frame) used as the collision shape -- so the
planner, the physics and the lidar all see the same car (rounded corners, not a box).

    ros2 run parking_gz build_vehicles            # needs the models in ~/.gz/fuel (gz fuel download)
"""

from __future__ import annotations

import argparse
import colorsys
import json
import math
import re
import shutil
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PIL import Image

FUEL = Path.home() / ".gz/fuel/fuel.gazebosim.org/openrobotics/models"
PKG_ASSETS = Path(__file__).resolve().parents[1] / "assets"

# body colours (name -> (hue 0-1, saturation 0-1, brightness factor)); None = keep the texture
PAINT = {
    "red": (0.0, 0.75, 0.85), "blue": (0.60, 0.70, 0.80), "darkblue": (0.62, 0.65, 0.45),
    "green": (0.38, 0.55, 0.55), "black": (0.0, 0.0, 0.25), "white": (0.0, 0.0, 1.15),
    "beige": (0.10, 0.25, 1.0), "orange": (0.07, 0.85, 1.0), "yellow": (0.14, 0.8, 1.05),
}


@dataclass
class Source:
    fuel_dir: str  # folder name in the Fuel cache
    mesh: str  # relative to the model version folder
    native_scale: float  # scale from the original model.sdf (dae: unit is applied by the loader)
    yaw: float  # rotation that puts the front along +x (verified visually)
    category: str  # car | van | truck | bus
    license: str
    body_texture: str | None = None  # texture file to tint for colour variants
    colors: tuple[str | None, ...] = (None,)
    dae_unit: float = 1.0  # extra factor the loader applies (collada <unit>)


SOURCES: dict[str, Source] = {
    "prius": Source("prius%20hybrid", "meshes/Hybrid.obj", 0.01, math.pi / 2, "car", "CC0-1.0",
                    "Hybrid.png", (None, "red", "blue", "black", "darkblue", "green")),
    "hatchback": Source("hatchback", "meshes/hatchback.obj", 0.0254, math.pi / 2, "car", "CC0-1.0",
                        "hatchback.png", (None, "black", "yellow", "green")),
    "hatchback_red": Source("hatchback%20red", "meshes/hatchback.obj", 0.0254, math.pi / 2, "car", "CC0-1.0"),
    "hatchback_blue": Source("hatchback%20blue", "meshes/hatchback.obj", 0.0254, math.pi / 2, "car", "CC0-1.0"),
    "suv": Source("suv", "meshes/suv.obj", 0.06, -math.pi / 2, "car", "CC0-1.0",
                  "suv.png", (None, "black", "white", "darkblue", "beige")),
    "pickup": Source("pickup", "meshes/pickup.dae", 1.0, -math.pi / 2, "car", "CC0-1.0",
                     "pickup_diffuse.jpg", (None, "red", "black", "blue"), dae_unit=0.0254),
    "ambulance": Source("ambulance", "meshes/ambulance.obj", 0.0254, math.pi / 2, "van", "CC0-1.0"),
    "truck_delivery": Source("truckdelivery", "meshes/truck.obj", 1.0, 0.0, "van", "CC0-1.0",
                             "TruckDelivery_Diffuse.png", (None, "orange", "blue")),
    "truck_box": Source("truckbox", "meshes/truck.obj", 1.0, 0.0, "van", "CC-BY-4.0"),
    "bus": Source("bus", "meshes/bus.obj", 0.01, math.pi / 2, "bus", "CC0-1.0"),
    "fire_truck": Source("fire%20truck", "meshes/fire_truck.obj", 0.1, math.pi / 2, "truck", "CC0-1.0"),
}


def latest(d: Path) -> Path:
    return max((p for p in d.iterdir() if p.name.isdigit()), key=lambda p: int(p.name))


def _texture_pool() -> dict[str, Path]:
    """basename (lower case) -> file, over every downloaded Fuel model (for broken references)."""
    pool: dict[str, Path] = {}
    for f in FUEL.rglob("*"):
        if f.suffix.lower() in (".png", ".jpg", ".jpeg") and "thumbnails" not in f.parts:
            pool.setdefault(f.name.lower(), f)
    return pool


def tint(src: Path, dst: Path, paint: tuple[float, float, float]) -> None:
    """Recolour the low-saturation mid/high-brightness pixels (the paint) of a grey body texture."""
    h, s, k = paint
    img = np.asarray(Image.open(src).convert("RGB")).astype(np.float32) / 255.0
    mx, mn = img.max(axis=2), img.min(axis=2)
    sat = np.where(mx > 1e-6, (mx - mn) / np.maximum(mx, 1e-6), 0.0)
    mask = (sat < 0.18) & (mx > 0.30)  # dark parts (tyres, trims, glass) stay as they are
    v = np.clip(mx * k, 0.0, 1.0)
    r, g, b = colorsys.hsv_to_rgb(h, s, 1.0)
    target = np.stack([v * r, v * g, v * b], axis=2) if s > 0 else np.repeat(v[..., None], 3, axis=2)
    out = np.where(mask[..., None], target, img)
    Image.fromarray((out * 255).astype(np.uint8)).save(dst, quality=92)


def _obj_bbox(path: Path) -> np.ndarray:
    pts = [list(map(float, ln.split()[1:4])) for ln in path.open(errors="ignore") if ln.startswith("v ")]
    return np.array(pts)


def _dae_points(path: Path) -> np.ndarray:
    root = ET.parse(path).getroot()
    ns = root.tag.split("}")[0][1:]
    pts = []
    for fa in root.iter(f"{{{ns}}}float_array"):
        if "position" in (fa.get("id") or "").lower():
            v = np.array([float(t) for t in fa.text.split()])
            pts.append(v.reshape(-1, 3))
    return np.vstack(pts)


def _outline(xy: np.ndarray, zs: np.ndarray, z0: float, z1: float, shift: tuple[float, float],
             tol: float = 0.01) -> list[list[float]]:
    """Top-view outline of the body: convex hull of the mesh vertices up to half the height
    (bumpers, wings, doors; the mirrors sit higher and are left out, as for ``width``),
    simplified to ``tol`` [m], in the catalog frame (centred, front along +x)."""
    from shapely.geometry import MultiPoint
    band = (zs > z0 + 0.02 * (z1 - z0)) & (zs < z0 + 0.50 * (z1 - z0))
    pts = xy[band] if band.sum() > 20 else xy
    hull = MultiPoint((pts + np.asarray(shift)).tolist()).convex_hull.simplify(tol)
    return [[round(float(x), 3), round(float(y), 3)] for x, y in list(hull.exterior.coords)[:-1]]


def _copy_model(src: Source, model_id: str, variant_dir: Path, color: str | None, pool: dict[str, Path]) -> Path:
    """Copy mesh + textures into ``variant_dir`` (flat), fix references, tint the body.

    Texture files get unique names (prefixed with the model id): Gazebo caches textures by
    file NAME, so three different 'hatchback.png' would all show the first one loaded."""
    mdir = latest(FUEL / src.fuel_dir)
    mesh = mdir / src.mesh
    variant_dir.mkdir(parents=True, exist_ok=True)
    dst_mesh = variant_dir / mesh.name

    def local_texture(ref: str) -> str:
        name = Path(ref.replace("\\", "/")).name
        found = next((p for p in mdir.rglob("*") if p.name.lower() == name.lower()), None) or pool.get(name.lower())
        if found is None:
            raise FileNotFoundError(f"{src.fuel_dir}: texture '{ref}' not found anywhere")
        out = variant_dir / f"{model_id}__{found.name}"
        if color and src.body_texture and found.name.lower() == src.body_texture.lower():
            out = variant_dir / f"{model_id}__{Path(found.name).stem}_{color}.jpg"
            tint(found, out, PAINT[color])
        elif not out.exists():
            shutil.copy2(found, out)
        return out.name

    if mesh.suffix == ".obj":
        text = mesh.read_text(errors="ignore")
        mtl_name = re.search(r"^mtllib\s+(.+)$", text, re.M).group(1).strip()
        mtl = (mesh.parent / mtl_name).read_text(errors="ignore")
        mtl = re.sub(r"^(\s*map_\w+\s+)(.+)$", lambda m: m.group(1) + local_texture(m.group(2).strip()), mtl,
                     flags=re.M)
        (variant_dir / Path(mtl_name).name).write_text(mtl)
        dst_mesh.write_text(re.sub(r"^mtllib\s+.+$", f"mtllib {Path(mtl_name).name}", text, count=1, flags=re.M))
    else:  # collada: rewrite <init_from> image paths
        text = mesh.read_text(errors="ignore")
        text = re.sub(r"<init_from>([^<]+\.(?:png|jpg|jpeg))</init_from>",
                      lambda m: f"<init_from>{local_texture(m.group(1))}</init_from>", text, flags=re.I)
        dst_mesh.write_text(text)
    return dst_mesh


def build(out: Path = PKG_ASSETS) -> list[dict]:
    pool = _texture_pool()
    vdir = out / "vehicles"
    if vdir.exists():
        shutil.rmtree(vdir)
    catalog = []
    for model_id, src in SOURCES.items():
        mesh = latest(FUEL / src.fuel_dir) / src.mesh
        raw = _obj_bbox(mesh) if mesh.suffix == ".obj" else _dae_points(mesh)
        k = src.native_scale * src.dae_unit
        c, s = math.cos(src.yaw), math.sin(src.yaw)
        pts = raw * k
        xy = np.column_stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]])
        (x0, y0), (x1, y1) = xy.min(axis=0), xy.max(axis=0)
        z0, z1 = pts[:, 2].min(), pts[:, 2].max()
        # body width without the mirrors: lateral extent of the slice at 25-50 % of the height
        # (mirrors sit higher, ~55-70 %); the collision box uses this width
        zs = pts[:, 2]
        band = (zs > z0 + 0.25 * (z1 - z0)) & (zs < z0 + 0.50 * (z1 - z0))
        body_w = float(xy[band, 1].max() - xy[band, 1].min()) if band.sum() > 20 else float(y1 - y0)
        outline = _outline(xy, zs, z0, z1, (-(x0 + x1) / 2, -(y0 + y1) / 2))
        for color in src.colors:
            vid = model_id + (f"_{color}" if color else "")
            dst = _copy_model(src, model_id, vdir / vid, color, pool)
            catalog.append({
                "id": vid, "model": model_id, "color": color or "original", "category": src.category,
                "mesh": str(dst.relative_to(out)), "scale": src.native_scale, "yaw": round(src.yaw, 6),
                "offset": [round(-(x0 + x1) / 2, 4), round(-(y0 + y1) / 2, 4), round(-z0, 4)],
                "length": round(float(x1 - x0), 3), "width": round(body_w, 3),
                "width_mirrors": round(float(y1 - y0), 3), "center_y": round(float(-(y0 + y1) / 2), 4),
                "height": round(float(z1 - z0), 3), "outline": outline, "license": src.license,
                "source": f"https://fuel.gazebosim.org/1.0/OpenRobotics/models/{src.fuel_dir}",
            })
            print(f"{vid:22s} {catalog[-1]['length']:5.2f} x {catalog[-1]['width']:4.2f} "
                  f"(mirrors {catalog[-1]['width_mirrors']:4.2f}) x {catalog[-1]['height']:4.2f} m  {src.category}"
                  f"  outline {len(outline)} pts")
    (vdir / "catalog.json").write_text(json.dumps(catalog, indent=1))
    print(f"{len(catalog)} variants -> {vdir}")
    return catalog


def load_catalog(assets: Path | None = None) -> tuple[list[dict], Path]:
    """Catalog + the assets folder it is relative to (installed share dir or source tree)."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("parking_gz")) / "assets")
    except Exception:  # noqa: BLE001
        pass
    candidates += [PKG_ASSETS]
    for a in ([assets] if assets else candidates):
        f = a / "vehicles" / "catalog.json"
        if f.exists():
            return json.loads(f.read_text()), a
    raise FileNotFoundError("vehicle catalog missing: run `ros2 run parking_gz build_vehicles`")


# Fuel models the scenes use: vehicle sources (above) + props included at run time
SCENE_MODELS = ["Lamp Post", "Oak tree", "Pine Tree", "Stop Sign", "Speed limit sign", "TrashBin",
                "FoodCourtBenchShort", "FoodCourtBenchLong", "AirportBench", "Construction Cone",
                "Construction Barrel", "Fire hydrant", "Standing person", "Walking person", "Casual female",
                "Asphalt Plane", "Grass Plane"]


def download_models() -> None:
    """``gz fuel download`` every model the package needs into ~/.gz/fuel (needs internet)."""
    import subprocess
    import urllib.parse
    names = [urllib.parse.unquote(s.fuel_dir) for s in SOURCES.values()] + SCENE_MODELS
    # Fuel folder names are lower case; the API is case-insensitive
    for name in dict.fromkeys(names):
        url = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/" + urllib.parse.quote(name)
        ok = subprocess.run(["gz", "fuel", "download", "-u", url], capture_output=True).returncode == 0
        print(f"{'ok  ' if ok else 'FAIL'} {name}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=PKG_ASSETS)
    ap.add_argument("--download", action="store_true", help="first download the needed Fuel models")
    args, _ = ap.parse_known_args(argv)
    if args.download:
        download_models()
    build(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
