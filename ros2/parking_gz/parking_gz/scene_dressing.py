"""Scene dressing around the parking workspace: street furniture, road markings, pedestrians,
ground textures, shop fronts and a distant skyline.

Everything here is VISUAL ONLY and stays outside the workspace (sidewalks, road beyond the
workspace bounds, far background), so planning and experiment results are unaffected:
procedural models have no <collision>, Fuel <include>s are skipped by WorldObstacles.
Deterministic per scenario (random.Random seeded with the scenario name).

Procedural textures (pavers, asphalt variants, signs) are drawn here and cached in
assets/textures/generated/.
"""

from __future__ import annotations

import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

GEN_DIR = Path(__file__).resolve().parents[1] / "assets" / "textures" / "generated"
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

PEOPLE = ["Standing person", "Walking person", "Casual female"]
SHOPS = ["MARKET", "CAFE", "ECZANE", "FIRIN", "BERBER", "PASTANE", "LOKANTA", "KIRTASİYE", "BANKA", "ÇİÇEKÇİ",
         "KASAP", "OPTİK", "TERZİ", "KUAFÖR", "BÜFE"]
AWNING_RGB = [(0.70, 0.12, 0.10), (0.10, 0.35, 0.60), (0.12, 0.45, 0.20), (0.85, 0.55, 0.10), (0.35, 0.35, 0.38),
              (0.55, 0.15, 0.40)]


def _wg():
    from parking_gz import world_gen  # lazy: world_gen imports this module
    return world_gen


# ============================================================================ textures
def _font(size: int):
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default(size=size)


def paver_texture(rgb: tuple[float, float, float]) -> Path:
    """Concrete pavers (8 x 8 per texture -> 25 cm stones on a 2 m tile)."""
    GEN_DIR.mkdir(parents=True, exist_ok=True)
    path = GEN_DIR / ("pavers_%02x%02x%02x.png" % tuple(int(c * 255) for c in rgb))
    if path.exists():
        return path
    rng = np.random.default_rng(7)
    n, size = 8, 512
    cell = size // n
    img = np.zeros((size, size, 3), np.float32)
    for i in range(n):
        for j in range(n):
            tone = np.array(rgb) * rng.uniform(0.9, 1.07)
            img[i * cell:(i + 1) * cell, j * cell:(j + 1) * cell] = tone
    img += rng.normal(0, 0.025, img.shape)
    for k in range(n + 1):  # joints
        img[max(k * cell - 2, 0):k * cell + 2, :] *= 0.72
        img[:, max(k * cell - 2, 0):k * cell + 2] *= 0.72
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(path)
    return path


def asphalt_variants(base: Path) -> list[Path]:
    """The base asphalt + two worn versions (dark blotches / oil stains, patches and cracks)."""
    GEN_DIR.mkdir(parents=True, exist_ok=True)
    out = [base]
    for k in (1, 2):
        path = GEN_DIR / f"asphalt_v{k}.png"
        if not path.exists():
            rng = random.Random(100 + k)
            im = Image.open(base).convert("RGB")
            w, h = im.size
            overlay = Image.new("L", (w, h), 0)
            d = ImageDraw.Draw(overlay)
            if k == 1:  # oil stains / dark blotches
                for _ in range(7):
                    x, y, r = rng.uniform(0, w), rng.uniform(0, h), rng.uniform(25, 90)
                    d.ellipse([x - r, y - r * 0.7, x + r, y + r * 0.7], fill=rng.randint(40, 85))
                overlay = overlay.filter(ImageFilter.GaussianBlur(18))
                im = Image.composite(Image.new("RGB", (w, h), (25, 25, 28)), im, overlay)
            else:  # repair patch (irregular, only slightly darker, soft edge) + cracks
                x0, y0 = rng.uniform(w * 0.1, w * 0.5), rng.uniform(h * 0.1, h * 0.5)
                pts = [(x0 + rng.uniform(-20, 20) + dx, y0 + rng.uniform(-20, 20) + dy)
                       for dx, dy in ((0, 0), (rng.uniform(160, 300), 0), (rng.uniform(160, 300), rng.uniform(100, 220)),
                                      (0, rng.uniform(100, 220)))]
                d.polygon(pts, fill=70)
                overlay = overlay.filter(ImageFilter.GaussianBlur(6))
                im = Image.composite(Image.new("RGB", (w, h), (62, 62, 64)), im, overlay)
                dc = ImageDraw.Draw(im)
                for _ in range(5):
                    x, y = rng.uniform(0, w), rng.uniform(0, h)
                    pts = [(x, y)]
                    for _ in range(rng.randint(4, 9)):
                        x += rng.uniform(-40, 40); y += rng.uniform(-40, 40); pts.append((x, y))
                    dc.line(pts, fill=(30, 30, 32), width=2)
            im.save(path)
        out.append(path)
    return out


def sign_texture(text: str, bg: tuple[int, int, int], fg: tuple[int, int, int] = (255, 255, 255),
                 w: int = 512, h: int = 128, border: bool = True) -> Path:
    GEN_DIR.mkdir(parents=True, exist_ok=True)
    key = "".join(c if c.isalnum() else "_" for c in text.encode("ascii", "replace").decode())
    path = GEN_DIR / f"sign_{key}_{'%02x%02x%02x' % bg}_{w}x{h}.png"
    if path.exists():
        return path
    im = Image.new("RGB", (w, h), bg)
    d = ImageDraw.Draw(im)
    if border:
        d.rectangle([4, 4, w - 5, h - 5], outline=fg, width=4)
    size = int(h * 0.62)
    font = _font(size)
    while d.textlength(text, font=font) > w * 0.86 and size > 10:
        size -= 4
        font = _font(size)
    tw = d.textlength(text, font=font)
    d.text(((w - tw) / 2, (h - size) / 2 - size * 0.12), text, font=font, fill=fg)
    im.save(path)
    return path


# ============================================================================ small builders
def _vis(name, pose, size, rgb, **kw):
    return _wg()._box_visual(name, pose, size, rgb, **kw)


def _tex_box(name, pose, size, tex: Path, rough=0.6):
    wg = _wg()
    return (f'<visual name="{name}"><pose>{wg._f(*pose)}</pose><geometry><box><size>{wg._f(*size)}</size></box>'
            f"</geometry>{wg._textured(tex, rough)}</visual>")


def _glass(name, pose, size, rgb=(0.55, 0.7, 0.8), transparency=0.6):
    wg = _wg()
    return (f'<visual name="{name}"><cast_shadows>false</cast_shadows><transparency>{transparency}</transparency>'
            f'<pose>{wg._f(*pose)}</pose><geometry><box><size>{wg._f(*size)}</size></box></geometry>'
            f"{wg._material(rgb)}</visual>")


def _cyl(name, pose, r, length, rgb, emissive=0.0):
    wg = _wg()
    return (f'<visual name="{name}"><pose>{wg._f(*pose)}</pose><geometry><cylinder><radius>{r}</radius>'
            f"<length>{length}</length></cylinder></geometry>{wg._material(rgb, 1.0, emissive)}</visual>")


def _sphere(name, pose, r, rgb, emissive=0.0):
    wg = _wg()
    return (f'<visual name="{name}"><pose>{wg._f(*pose)}</pose><geometry><sphere><radius>{r}</radius></sphere>'
            f"</geometry>{wg._material(rgb, 1.0, emissive)}</visual>")


def _model(name: str, visuals: list[str], pose=(0, 0, 0, 0, 0, 0)) -> str:
    wg = _wg()
    return (f'<model name="{name}"><static>true</static><pose>{wg._f(*pose)}</pose><link name="link">'
            f'{"".join(visuals)}</link></model>')


def traffic_light(name: str, x: float, y: float, yaw: float, state: str) -> str:
    """Pole + 3-lamp head facing the traffic (+x in the model frame); ``state`` lamp is lit."""
    lamps = []
    for k, (col, z) in enumerate((("red", 3.45), ("yellow", 3.15), ("green", 2.85))):
        rgb = {"red": (1, 0.1, 0.05), "yellow": (1, 0.75, 0.05), "green": (0.1, 1, 0.3)}[col]
        lit = col == state
        lamps.append(_sphere(f"lamp_{k}", (0.13, 0, z, 0, 0, 0), 0.11, rgb if lit else tuple(c * 0.25 for c in rgb),
                             emissive=1.0 if lit else 0.0))
    v = [_cyl("pole", (0, 0, 1.6, 0, 0, 0), 0.06, 3.2, (0.18, 0.18, 0.2)),
         _vis("head", (0.02, 0, 3.15, 0, 0, 0), (0.22, 0.34, 0.95), (0.08, 0.08, 0.08)), *lamps]
    return _model(name, v, (x, y, 0.14, 0, 0, yaw))


def bus_stop(name: str, x: float, y: float, yaw: float) -> str:
    """Glass shelter (open towards +y in the model frame) with a sign."""
    v = [_glass("back", (0, -0.7, 1.2, 0, 0, 0), (3.6, 0.05, 2.2)),
         _glass("side_l", (-1.8, -0.2, 1.2, 0, 0, 0), (0.05, 1.0, 2.2)),
         _glass("side_r", (1.8, -0.2, 1.2, 0, 0, 0), (0.05, 1.0, 2.2)),
         _vis("roof", (0, -0.15, 2.38, 0, 0, 0), (3.9, 1.5, 0.12), (0.25, 0.27, 0.3)),
         _vis("frame_l", (-1.8, -0.7, 1.2, 0, 0, 0), (0.08, 0.08, 2.3), (0.3, 0.3, 0.32)),
         _vis("frame_r", (1.8, -0.7, 1.2, 0, 0, 0), (0.08, 0.08, 2.3), (0.3, 0.3, 0.32)),
         _vis("seat", (0, -0.45, 0.45, 0, 0, 0), (2.6, 0.4, 0.06), (0.55, 0.38, 0.22)),
         _cyl("sign_pole", (2.4, 0.3, 1.25, 0, 0, 0), 0.04, 2.5, (0.3, 0.3, 0.32)),
         _tex_box("sign", (2.4, 0.3, 2.55, 0, 0, 0), (0.04, 0.7, 0.35),
                  sign_texture("DURAK", (20, 90, 160), w=256, h=128))]
    return _model(name, v, (x, y, 0.14, 0, 0, yaw))


def parking_sign(name: str, x: float, y: float, yaw: float) -> str:
    v = [_cyl("pole", (0, 0, 1.2, 0, 0, 0), 0.04, 2.4, (0.55, 0.55, 0.58)),
         _tex_box("panel", (0, 0, 2.6, 0, 0, 0), (0.05, 0.6, 0.6),
                  sign_texture("P", (20, 80, 170), w=256, h=256))]
    return _model(name, v, (x, y, 0.14, 0, 0, yaw))


# ============================================================================ road markings
def arrow(name: str, x: float, y: float, yaw: float, rgb=(0.95, 0.95, 0.95)) -> list[str]:
    c, s = math.cos(yaw), math.sin(yaw)

    def p(u, v):
        return x + u * c - v * s, y + u * s + v * c
    out = [_vis(f"{name}_shaft", (*p(-0.6, 0), 0.012, 0, 0, yaw), (2.0, 0.18, 0.004), rgb, emissive=0.15,
                shadows=False)]
    for k, side in enumerate((1, -1)):
        out.append(_vis(f"{name}_head{k}", (*p(0.55, side * 0.17), 0.012, 0, 0, yaw - side * 0.6),
                        (0.75, 0.16, 0.004), rgb, emissive=0.15, shadows=False))
    return out


def crosswalk(name: str, x: float, ya: float, yb: float) -> list[str]:
    """Zebra across the road at x (stripes along x), plus stop lines on both sides."""
    out, k = [], 0
    y = ya + 0.3
    while y + 0.5 < yb:
        out.append(_vis(f"{name}_{k}", (x, y + 0.25, 0.012, 0, 0, 0), (3.0, 0.5, 0.004), (0.95, 0.95, 0.95),
                        emissive=0.15, shadows=False))
        y += 1.0
        k += 1
    for side in (-1, 1):
        out.append(_vis(f"{name}_stop{side}", (x + side * 2.3, (ya + yb) / 2, 0.012, 0, 0, 0),
                        (0.3, yb - ya - 0.4, 0.004), (0.95, 0.95, 0.95), emissive=0.15, shadows=False))
    return out


# ============================================================================ main entry
def dressing(cfg: dict, bounds, kind: str, theme: dict, g: dict) -> tuple[list[str], list[str]]:
    """Returns (visuals for the scenery link, extra models). ``g`` = scenery geometry:
    ax0, ax1 (asphalt x range), road_y1, sw (sidewalk width), s_side (back of the south
    sidewalk), n_walk (centre of the north sidewalk)."""
    wg = _wg()
    rng = random.Random("dress:" + str(cfg.get("name", "")))
    x0, y0, x1, y1 = bounds
    street = _wg().is_street(kind)
    ax0, ax1, road_y1, sw = g["ax0"], g["ax1"], g["road_y1"], g["sw"]
    s_walk = y0 - 0.2 - sw / 2  # centre of the south sidewalk
    n_walk = g["n_walk"]
    vis: list[str] = []
    models: list[str] = []

    # ---- road markings (visual; outside the workspace where they could confuse)
    if street:
        for side, xc in (("w", x0 - 7.0), ("e", x1 + 7.0)):
            vis += crosswalk(f"zebra_{side}", xc, y0, road_y1)
        lane_ours, lane_other = (y0 + 2.5 + y1) / 2, (y1 + road_y1) / 2
        for k, xa in enumerate((x0 - 14.0, x1 + 13.0)):
            vis += arrow(f"arrow_a{k}", xa, lane_ours, 0.0)
            vis += arrow(f"arrow_b{k}", xa + 3.0, lane_other, math.pi)
        models.append(traffic_light("tl_w", x0 - 9.6, y0 - 0.7, 0.0, rng.choice(["red", "green"])))
        models.append(traffic_light("tl_e", x1 + 9.6, road_y1 + 0.7, math.pi, rng.choice(["red", "green"])))
    else:
        one_way = kind == "angled"
        for k in range(2):  # aisle direction arrows (visual only); angled lots are one-way (+x)
            vis += arrow(f"aisle_arrow_{k}", x0 + 3.0 + k * (x1 - x0 - 6.0), (y0 + y1) / 2,
                         0.0 if (k == 0 or one_way) else math.pi)
        models.append(parking_sign("p_sign_w", x0 - 1.5, y0 + 1.0, 0.0))
        models.append(parking_sign("p_sign_e", x1 + 1.5, y0 + 1.0, math.pi))

    # ---- street furniture on the sidewalks (avoid the lamp positions: x = ax0+6+12k / +12)
    def free_xs(n: int, lo: float, hi: float, taken: list[float], gap: float = 2.5) -> list[float]:
        xs = []
        for _ in range(n * 20):
            if len(xs) >= n:
                break
            x = rng.uniform(lo, hi)
            if all(abs(x - t) > gap for t in taken + xs):
                xs.append(x)
        return xs

    lamps = [ax0 + 6 + 12 * k for k in range(int((ax1 - ax0) // 12) + 2)]
    taken_s = lamps + [x0 - 9.6]
    if street:  # bus stop on the south sidewalk beyond the workspace end
        xb = x1 + rng.uniform(15.0, 20.0)
        if xb < ax1 - 3:
            models.append(bus_stop("bus_stop", xb, s_walk + 0.25, 0.0))
            models.append(wg._include("bus_stop_bench", "FoodCourtBenchShort", (xb, s_walk - 0.2, 0.14, 0, 0, 0)))
            taken_s += [xb - 3, xb, xb + 3]
    for k, xb in enumerate(free_xs(rng.randint(2, 4), ax0 + 3, ax1 - 3, taken_s, 4.0)):
        models.append(wg._include(f"bench_{k}", rng.choice(["AirportBench", "FoodCourtBenchLong"]),
                                  (xb, s_walk - 0.6, 0.14, 0, 0, math.pi / 2)))
        models.append(wg._include(f"bin_{k}", "TrashBin", (xb + 1.6, s_walk - 0.6, 0.14, 0, 0, 0)))
        taken_s += [xb, xb + 1.6]
    hydrant = free_xs(1, ax0 + 5, ax1 - 5, taken_s)  # may find no free spot on a short / crowded sidewalk
    if hydrant:
        models.append(wg._include("hydrant", "Fire hydrant", (hydrant[0], y0 - 0.55, 0.14, 0, 0, 0)))
    if street:
        models.append(wg._include("speed_sign", "Speed limit sign", (x0 - 3.0, n_walk - 0.6, 0.14, 0, 0, math.pi)))
    # a little construction corner beyond one end of the workspace
    # (street: parking lane beyond the workspace end -- the decor traffic uses the opposite curb;
    #  lot: north edge -- the decor vans stand at the south ends)
    xc = (x0 - 4.0) if rng.random() < 0.5 else (x1 + 1.5)
    yc = y0 + 1.2 if street else y1 - 1.2
    if rng.random() < 0.6:
        for k in range(3):
            models.append(wg._include(f"cone_{k}", "Construction Cone", (xc + k * 0.9, yc + 0.3 * (k % 2), 0, 0, 0, 0)))
        models.append(wg._include("barrel", "Construction Barrel", (xc + 3.0, yc, 0, 0, 0, 0)))

    # ---- pedestrians on both sidewalks
    taken_n = [x + 6 for x in lamps]
    for k in range(rng.randint(3, 7)):
        south = rng.random() < 0.55
        xs = free_xs(1, ax0 + 4, ax1 - 4, taken_s if south else taken_n, 1.5)
        if not xs:
            continue
        yy = (s_walk if south else n_walk) + rng.uniform(-0.6, 0.6)
        models.append(wg._include(f"person_{k}", rng.choice(PEOPLE),
                                  (xs[0], yy, 0.14, 0, 0, rng.uniform(-math.pi, math.pi))))
        (taken_s if south else taken_n).append(xs[0])
    return vis, models


# ============================================================================ shops / skyline
def shop_front(k: int, cx: float, front_y: float, width: float, rng: random.Random) -> list[str]:
    """Awning + sign on the ground floor of a building whose front face is at y = front_y."""
    name = rng.choice(SHOPS)
    awn = rng.choice(AWNING_RGB)
    sw = min(width * 0.6, 6.0)
    sign = sign_texture(name, (245, 240, 228), fg=(40, 40, 45), w=512, h=110, border=False)
    return [_vis(f"awning_{k}", (cx, front_y + 0.7, 3.05, -0.35, 0, 0), (sw, 1.5, 0.06), awn),
            _tex_box(f"shopsign_{k}", (cx, front_y + 0.06, 3.75, 0, 0, 0), (sw, 0.08, 0.6), sign)]


def skyline(bounds, front_y: float, theme: dict) -> str:
    """Distant low-detail city blocks all around the scene + a ring of hills on the horizon.

    Blocks stand on a ring (rounded rectangle) 70-150 m from the workspace centre, so they
    show up whichever way the camera looks (the street runs along x)."""
    wg = _wg()
    rng = random.Random("sky:" + str(theme.get("seed", 0)) + theme.get("name", ""))
    x0, y0, x1, y1 = bounds
    xc, yc = (x0 + x1) / 2, (y0 + y1) / 2
    vis = []
    city = theme.get("name") in ("city", "town", "brick")
    k = 0
    rings = ((95.0, 12, 30), (140.0, 22, 60)) if city else ((95.0, 6, 14),)
    for r, hmin, hmax in rings:
        ang = rng.uniform(0, 0.1)
        while ang < 2 * math.pi:
            # half-axes: the ring is stretched along the street
            bx, by = xc + 1.3 * r * math.cos(ang), yc + r * math.sin(ang)
            w, d = rng.uniform(14, 32), rng.uniform(12, 24)
            h = rng.uniform(hmin, hmax)
            style = rng.choice(["plaster", "glass", "plaster", "brick"]) if city else "plaster"
            tex = wg._facade_texture(style, rng.choice(wg.FACADE_STYLES[style]), max(2, round(w / 3.2)),
                                     max(2, int(h / 3.2)), rng.randrange(1000))
            yaw = ang + math.pi / 2  # long side faces the scene
            vis.append(_tex_box(f"far_{k}", (bx, by, h / 2, 0, 0, yaw), (w, d, h), tex, 0.9))
            ang += (w + rng.uniform(4, 16)) / (1.15 * r)
            k += 1
    # hills on the horizon, all around
    for j in range(10):
        a = 2 * math.pi * j / 10 + rng.uniform(-0.2, 0.2)
        rr = rng.uniform(260, 320)
        hx, hy = xc + 1.2 * rr * math.cos(a), yc + rr * math.sin(a)
        rx, rz = rng.uniform(80, 140), rng.uniform(20, 45)
        tone = rng.uniform(0.85, 1.0)
        vis.append(f'<visual name="hill_{j}"><cast_shadows>false</cast_shadows><pose>{wg._f(hx, hy, 0, 0, 0, a)}</pose>'
                   f'<geometry><ellipsoid><radii>{wg._f(rx * 0.6, rx, rz)}</radii></ellipsoid></geometry>'
                   f'{wg._material((0.38 * tone, 0.48 * tone, 0.40 * tone))}</visual>')
    return f'<model name="skyline"><static>true</static><link name="link">{"".join(vis)}</link></model>'
