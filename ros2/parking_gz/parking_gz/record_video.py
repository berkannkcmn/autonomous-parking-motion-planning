"""Videos of a run: the 3D scene (recording camera) and, below it, "the car's view" (lidar map).

1) While the run goes (park.launch.py record:=<dir>), grab the camera frames with their sim time:
       ros2 run parking_gz record_video --grab <run dir>/frames
   (gz renders a camera only while someone subscribes; this process is that subscriber)
2) Afterwards compose the video of one run (a run dir holds frames/, snaps/ and trace.json):
       ros2 run parking_gz record_video <run dir> <out.mp4> --title "Paralel park"
   or a presentation video of several runs with title cards and a results card:
       ros2 run parking_gz record_video --compile <out.mp4> --part <run dir> "Paralel park" ...
The map panel shows the occupancy map the car has built (grey unknown, white free, black
obstacle), the live scan of every lidar, the planned path, the driven trail, the car and the
goal; a status box shows gear and speed, a banner the phase of the manoeuvre -- all at the
frame's sim time. Map snapshots: lidar_mapper with PARKING_MAPPER_SNAPSHOTS=<run dir>/snaps.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import signal
import time
from pathlib import Path

import cv2
import numpy as np
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont

FPS = 15.0
# BGR (OpenCV drawing)
ROOF_BGR, CORNER_F_BGR, CORNER_R_BGR = (255, 190, 0), (0, 140, 255), (220, 60, 220)
SENSOR_COLOURS = {"roof": ROOF_BGR, "fl": CORNER_F_BGR, "fr": CORNER_F_BGR, "rl": CORNER_R_BGR, "rr": CORNER_R_BGR}
PLAN_BGR, TRAIL_BGR, GOAL_BGR, CAR_BGR = (60, 190, 60), (60, 60, 230), (0, 215, 255), (40, 40, 220)


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    import matplotlib
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(str(Path(matplotlib.get_data_path()) / "fonts" / "ttf" / name), size)


class Text:
    """Collects text items for one frame and draws them in one PIL pass (Turkish glyphs)."""

    def __init__(self):
        self.items = []

    def add(self, text, xy, size=22, fill=(255, 255, 255), box=(0, 0, 0, 150), bold=False, anchor="la"):
        self.items.append((text, xy, size, fill, box, bold, anchor))

    def render(self, img_bgr: np.ndarray) -> np.ndarray:
        if not self.items:
            return img_bgr
        im = PILImage.fromarray(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)).convert("RGBA")
        layer = PILImage.new("RGBA", im.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(layer)
        for text, xy, size, fill, box, bold, anchor in self.items:
            f = _font(size, bold)
            x0, y0, x1, y1 = d.textbbox(xy, text, font=f, anchor=anchor)
            if box:
                d.rounded_rectangle((x0 - 10, y0 - 7, x1 + 10, y1 + 7), radius=8, fill=box)
            d.text(xy, text, font=f, fill=fill, anchor=anchor)
        return cv2.cvtColor(np.array(PILImage.alpha_composite(im, layer).convert("RGB")), cv2.COLOR_RGB2BGR)


# ------------------------------------------------------------------ 1) grabbing
def grab(out: Path, topic: str = "/record/image") -> int:
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    out.mkdir(parents=True, exist_ok=True)
    stop = {"flag": False, "n": 0}

    def on_image(msg: Image) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        cv2.imwrite(str(out / f"{t:09.3f}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        stop["n"] += 1

    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.update(flag=True))
    node = Node()
    node.subscribe(Image, topic, on_image)
    while not stop["flag"]:
        time.sleep(0.2)
    print(f"{stop['n']} frames -> {out}", flush=True)
    return 0


# ------------------------------------------------------------------ run data
class Run:
    """Frames, map snapshots and trace of one recorded run, queried by sim time."""

    def __init__(self, run_dir: Path):
        files = sorted((run_dir / "frames").glob("*.jpg"), key=lambda f: float(f.stem))
        self.frame_t, self.frame_f = [float(f.stem) for f in files], files
        self.snap_f = sorted((run_dir / "snaps").glob("snap_*.npz"), key=lambda f: float(f.stem[5:]))
        self.snap_t = [float(f.stem[5:]) for f in self.snap_f]
        tr = run_dir / "trace.json"
        self.trace = json.loads(tr.read_text()) if tr.exists() else {}
        self.plans = sorted(self.trace.get("plans", []), key=lambda p: p.get("t", 0.0))
        self.plan_t = [p.get("t", 0.0) for p in self.plans]
        self.events = self.trace.get("events", [])
        # ego poses every 0.2 s -> speed, gear, trail, phases
        self.poses = np.array([np.load(f)["pose"] for f in self.snap_f]) if self.snap_f else np.zeros((0, 3))
        t = np.array(self.snap_t)
        self.speed = np.zeros(len(t))
        self.gear = np.zeros(len(t), int)  # +1 forward, -1 reverse, 0 standing
        for k in range(1, len(t)):
            d = self.poses[k, :2] - self.poses[k - 1, :2]
            v = float(np.hypot(*d)) / max(t[k] - t[k - 1], 1e-3)
            self.speed[k] = v
            if v > 0.05:
                yaw = self.poses[k, 2]
                self.gear[k] = 1 if d[0] * math.cos(yaw) + d[1] * math.sin(yaw) > 0 else -1
        moving = np.nonzero(self.gear != 0)[0]
        self.t_first_move = t[moving[0]] if len(moving) else math.inf
        self.t_last_move = t[moving[-1]] if len(moving) else math.inf
        self.success = bool(self.trace.get("success"))

    def goal_at(self, t: float):
        """The goal in use at sim time t (refined / nose-in vs tail-in changes are in the trace)."""
        goals = self.trace.get("goals") or []
        cur = [g for tg, g in goals if tg <= t]
        return cur[-1] if cur else (goals[0][1] if goals else self.trace.get("goal"))

    def snap_index(self, t: float) -> int:
        return bisect.bisect_right(self.snap_t, t) - 1

    def phase(self, t: float) -> str:
        k = self.snap_index(t)
        recent = [e for e in self.events if 0.0 <= t - e[0] <= (3.5 if e[1] == "goal_shift" else 2.5)]
        if recent:
            e = recent[-1]
            if e[1] == "goal_shift":
                return f"Park yeri ölçüldü: hedef {abs(e[2]) * 100:.0f} cm kaydırıldı"
            if e[1] == "estop":
                return "Acil durma: yolda engel"
            if e[1] == "blocked":
                return "Yeni engel görüldü: yol yeniden planlanıyor"
            if e[1] == "resume":
                return "Yol açıldı: aynı planla devam"
        if k < 0 or t < self.t_first_move:
            return "Plan hesaplanıyor" if self.plans and t >= self.plans[0].get("t", 0.0) - 5 else "Başlangıç"
        if t > self.t_last_move + 0.6:
            return "Park tamamlandı ✓" if self.success else "Park tamamlanamadı"
        last = [e for e in self.events if e[0] <= t and e[1] in ("estop", "blocked", "resume")]
        if (self.gear[max(0, k - 5):k + 1] == 0).all() and last and last[-1][1] != "resume" \
                and t - last[-1][0] <= 30.0:
            return "Yolun açılması bekleniyor"
        gear = self.gear[max(0, k - 2):k + 1]
        g = int(gear[gear != 0][-1]) if (gear != 0).any() else 0
        reversed_before = (self.gear[:k + 1] == -1).any()
        if g == -1:
            return "Geri manevra"
        if reversed_before:
            return "İleri düzeltme"
        goal = self.trace.get("goal")
        if goal and math.hypot(self.poses[k, 0] - goal[0], self.poses[k, 1] - goal[1]) < 6.0 and g == 1 \
                and not (self.gear == -1).any():
            return "Park yerine giriş"
        return "Yaklaşma"


class MapPanel:
    """The car's view: occupancy map, live scans, plan, trail, car and goal (W px wide)."""

    def __init__(self, run: Run, width: int):
        self.run = run
        first = np.load(run.snap_f[0])
        x0, y0, x1, y1 = first["bounds"]
        self.view = (x0 - 3.0, y0 - 3.0, x1 + 3.0, y1 + 3.0)
        self.s = width / (self.view[2] - self.view[0])  # px per metre
        self.w, self.h = width, int(round((self.view[3] - self.view[1]) * self.s / 2) * 2)
        self._cache = (None, None)
        from parking_gz.common import add_repo_to_path
        add_repo_to_path()
        from src.vehicle.footprint import vehicle_polygon
        from src.vehicle.params import DEFAULT_PARAMS
        self.co = DEFAULT_PARAMS.center_offset
        self.footprint = lambda pose: np.array(vehicle_polygon(tuple(pose), DEFAULT_PARAMS).exterior.coords)

    def px(self, xy: np.ndarray) -> np.ndarray:
        x0, y0, x1, y1 = self.view
        return np.column_stack([(xy[:, 0] - x0) * self.s, (y1 - xy[:, 1]) * self.s]).astype(np.int32)

    def _dots(self, img, uv, col, r):
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        u, v = uv[ok, 0], uv[ok, 1]
        for du in range(-r, r + 1):
            for dv in range(-r, r + 1):
                img[np.clip(v + dv, 0, self.h - 1), np.clip(u + du, 0, self.w - 1)] = col

    def _base(self, snap) -> np.ndarray:
        occ = snap["occ"]
        rgb = np.empty(occ.shape + (3,), np.uint8)
        rgb[:] = 105  # unknown
        known = occ >= 0
        g = np.clip(240 - occ.astype(np.float32) * 2.25, 15, 240).astype(np.uint8)
        rgb[known] = g[known][:, None]
        img = np.flipud(rgb)
        ox, oy = snap["origin"]
        res = float(snap["res"])
        x0, _, _, y1 = self.view
        H = occ.shape[0]
        M = np.float32([[res * self.s, 0, (ox - x0) * self.s], [0, res * self.s, (y1 - (oy + H * res)) * self.s]])
        return cv2.warpAffine(img, M, (self.w, self.h), flags=cv2.INTER_NEAREST, borderValue=(105, 105, 105))

    def draw(self, t: float) -> np.ndarray:
        run = self.run
        k = run.snap_index(t)
        if k < 0:
            return np.full((self.h, self.w, 3), 105, np.uint8)
        if self._cache[0] != k:
            snap = np.load(run.snap_f[k])
            self._cache = (k, (snap, self._base(snap)))
        snap, base = self._cache[1]
        img = base.copy()
        names = [str(n) for n in snap["sensors"]]
        pts = snap["pts"]
        for i, name in enumerate(names):
            p = pts[pts[:, 3] == i]
            col = np.array(SENSOR_COLOURS.get(name, (0, 255, 255)), np.uint8)
            ground = p[:, 2] == 0
            self._dots(img, self.px(p[ground, :2]), (col * 0.55).astype(np.uint8), 0)
            self._dots(img, self.px(p[~ground, :2]), col, 1)
        goal = run.goal_at(t)
        if goal is not None:
            given = run.trace.get("goal_given")
            if run.trace.get("goal_shift") and given and list(goal[:2]) != list(given[:2]):
                cv2.polylines(img, [self.px(self.footprint(given))], True, (120, 170, 190), 1, cv2.LINE_AA)
            cv2.polylines(img, [self.px(self.footprint(goal))], True, GOAL_BGR, 2, cv2.LINE_AA)
        j = bisect.bisect_right(run.plan_t, t) - 1
        if j >= 0:
            cv2.polylines(img, [self.px(np.array(run.plans[j]["path"])[:, :2])], False, PLAN_BGR, 2, cv2.LINE_AA)
        trail = run.poses[:k + 1]
        if len(trail) > 1:
            c = trail[:, :2] + self.co * np.column_stack([np.cos(trail[:, 2]), np.sin(trail[:, 2])])
            cv2.polylines(img, [self.px(c)], False, TRAIL_BGR, 1, cv2.LINE_AA)
        fp = self.px(self.footprint(snap["pose"]))
        over = img.copy()
        cv2.fillPoly(over, [fp], CAR_BGR)
        img = cv2.addWeighted(over, 0.65, img, 0.35, 0)
        cv2.polylines(img, [fp], True, (20, 20, 150), 2, cv2.LINE_AA)
        # the recording camera looks from the far (+y) side: turn the map the same way round
        return np.ascontiguousarray(cv2.rotate(img, cv2.ROTATE_180))


def run_frames(run_dir: Path, title: str, width_hint: int | None = None):
    """Yields (frame BGR) of one run at FPS over its sim-time span; first yields the frame size."""
    run = Run(run_dir)
    first = cv2.imread(str(run.frame_f[0]))
    h, w = first.shape[:2]
    panel = MapPanel(run, w) if run.snap_f else None
    yield (w, h + (panel.h if panel else 0))
    t0, t1 = run.frame_t[0], run.frame_t[-1] + 2.0  # hold the last frame 2 s
    n, t = 0, t0
    while t <= t1 + 1e-6:
        k = bisect.bisect_right(run.frame_t, t) - 1
        cam = cv2.imread(str(run.frame_f[max(k, 0)]))
        txt = Text()
        txt.add(title, (16, 16), 24, bold=True)
        txt.add(f"t = {t - t0:4.1f} s", (w - 16, 16), 22, anchor="ra")
        phase = run.phase(t)
        txt.add(phase, (w // 2, h - 26), 30, bold=True, anchor="mb",
                box=(30, 120, 50, 200) if phase.startswith("Park tamam") else
                ((170, 40, 40, 210) if phase.startswith(("Yeni engel", "Acil")) else
                 ((190, 110, 0, 215) if phase.startswith("Yolun") else
                  ((30, 90, 170, 215) if phase.startswith("Park yeri ölçüldü") else (0, 0, 0, 170)))))
        if panel:
            mp = panel.draw(t)
            frame = np.vstack([cam, mp])
            y0 = h
            ks = max(run.snap_index(t), 0)
            g, v = run.gear[ks], run.speed[ks]
            gear_txt, gear_box = {1: ("İLERİ", (30, 120, 50, 220)), -1: ("GERİ", (200, 110, 0, 230))}.get(
                g, ("DURUYOR", (80, 80, 80, 220)))
            txt.add(f"{gear_txt}   {v:.1f} m/s", (16, y0 + 14), 24, bold=True, box=gear_box)
            txt.add("Aracın gözünden (yalnızca LiDAR)", (w - 16, y0 + 14), 20, anchor="ra")
            legend = "gri: bilinmiyor   beyaz: boş   siyah: engel"
            txt.add(legend, (16, y0 + panel.h - 14), 18, anchor="lb")
            items = [("tavan LiDAR", ROOF_BGR), ("köşe LiDAR'ları", CORNER_F_BGR), ("plan", PLAN_BGR),
                     ("sürülen iz", TRAIL_BGR), ("hedef", GOAL_BGR)]
            f = _font(18)
            widths = [f.getlength(lbl) + 34 for lbl, _ in items]
            x = w - 16 - sum(widths)
            yb = y0 + panel.h - 14
            cv2.rectangle(frame, (int(x) - 10, yb - 26), (w - 6, yb + 8), (0, 0, 0), -1)
            for (lbl, col), wd in zip(items, widths):
                cv2.rectangle(frame, (int(x), yb - 17), (int(x) + 16, yb - 3), col, -1)
                txt.add(lbl, (x + 22, yb), 18, box=None, anchor="lb")
                x += wd
        else:
            frame = cam
        yield txt.render(frame)
        n += 1
        t = t0 + n / FPS


def _write(frames, out: Path, size, writer=None):
    W, H = size
    vw = writer or cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    n = 0
    for fr in frames:
        if fr.shape[:2] != (H, W):  # pad to the common size (presentation video)
            pad = np.zeros((H, W, 3), np.uint8)
            y = (H - fr.shape[0]) // 2
            pad[y:y + fr.shape[0], :fr.shape[1]] = fr
            fr = pad
        vw.write(fr)
        n += 1
    return vw, n


def compose(run_dir: Path, out: Path, title: str) -> int:
    gen = run_frames(run_dir, title)
    size = next(gen)
    out.parent.mkdir(parents=True, exist_ok=True)
    vw, n = _write(gen, out, size)
    vw.release()
    print(f"{n} frames ({n / FPS:.0f} s) -> {out}")
    return 0


def card(size, lines: list[tuple[str, int, bool]], seconds: float = 3.0):
    W, H = size
    bg = np.zeros((H, W, 3), np.uint8)
    bg[:] = (40, 30, 25)
    txt = Text()
    total = sum(s * 1.6 for _, s, _ in lines)
    y = H / 2 - total / 2
    for text, s, bold in lines:
        txt.add(text, (W // 2, int(y)), s, bold=bold, box=None, anchor="mt")
        y += s * 1.6
    frame = txt.render(bg)
    for _ in range(int(seconds * FPS)):
        yield frame


def results_lines(runs_csv: Path) -> list[tuple[str, int, bool]]:
    rows = list(csv.DictReader(runs_csv.open()))
    out = [("Gazebo doğrulaması: 6 senaryo × 2 planlayıcı × 5 başlangıç", 30, True), ("", 20, False)]
    for planner, label in (("hybrid_astar_c2f", "Hybrid A*"), ("rrt_star", "RRT*")):
        parts = []
        for world, wl in (("2d", "2D"), ("gz1", "Gazebo"), ("gz2", "LiDAR")):
            g = [r for r in rows if r["planner"] == planner and r["world"] == world]
            parts.append(f"{wl} {sum(r['success'] == 'True' for r in g)}/{len(g)}")
        out.append((f"{label}:   " + "    ".join(parts), 28, False))
    failed = [r for r in rows if r["success"] != "True"]
    if all(r["failure_reason"].startswith("no_path") for r in failed):
        out += [("", 20, False), ("Hiçbir koşuda çarpışma yok", 28, True),
                (f"başarısız {len(failed)} koşuda planlayıcı süre içinde yol bulamadı; araç hareket etmedi", 22, False)]
    return out


def clip_frames(path: Path, size):
    """Frames of an existing video, scaled to fit ``size`` (letterboxed on black)."""
    W, H = size
    cap = cv2.VideoCapture(str(path))
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        s = min(W / fr.shape[1], H / fr.shape[0])
        fr = cv2.resize(fr, (int(fr.shape[1] * s), int(fr.shape[0] * s)), interpolation=cv2.INTER_AREA)
        pad = np.zeros((H, W, 3), np.uint8)
        y, x = (H - fr.shape[0]) // 2, (W - fr.shape[1]) // 2
        pad[y:y + fr.shape[0], x:x + fr.shape[1]] = fr
        yield pad
    cap.release()


def compile_video(out: Path, parts: list[tuple[Path, str]], runs_csv: Path | None,
                  clips: list[Path] | None = None) -> int:
    gens = [run_frames(d, t) for d, t in parts]
    sizes = [next(g) for g in gens]
    W, H = max(s[0] for s in sizes), max(s[1] for s in sizes)
    out.parent.mkdir(parents=True, exist_ok=True)
    vw, n = _write(card((W, H), [("Otonom Park", 64, True), ("Nonholonomik hareket planlama", 34, False),
                                 ("Gazebo fizik simülasyonu  ·  yalnızca araçtaki LiDAR'larla", 28, False)], 4.0),
                   out, (W, H))
    for c in clips or []:  # e.g. the planner search animation, right after the title card
        _, k = _write(clip_frames(c, (W, H)), out, (W, H), vw)
        n += k
    for (d, title), g in zip(parts, gens):
        _, k = _write(card((W, H), [(title, 54, True), ("Hedef park yerinin konumu verilir; çevresi bilinmez.", 28, False),
                                    ("Araç engelleri LiDAR ile kendisi haritalar ve park eder.", 28, False)], 2.5),
                      out, (W, H), vw)
        _, m = _write(g, out, (W, H), vw)
        n += k + m
    if runs_csv and runs_csv.exists():
        _, k = _write(card((W, H), results_lines(runs_csv), 6.0), out, (W, H), vw)
        n += k
    vw.release()
    print(f"{n} frames ({n / FPS:.0f} s) -> {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", type=Path, nargs="?")
    ap.add_argument("out", type=Path, nargs="?")
    ap.add_argument("--grab", type=Path, help="subscribe to the recording camera and save frames here")
    ap.add_argument("--title", default="")
    ap.add_argument("--compile", type=Path, help="presentation video of several runs -> this file")
    ap.add_argument("--part", nargs=2, action="append", metavar=("RUN_DIR", "TITLE"), default=[])
    ap.add_argument("--results", type=Path, help="runs.csv of gz_experiments (results card)")
    ap.add_argument("--clip", type=Path, action="append", default=[],
                    help="existing video inserted after the title card (e.g. search_animation output)")
    args, _ = ap.parse_known_args(argv)
    if args.grab:
        return grab(args.grab)
    if args.compile:
        return compile_video(args.compile, [(Path(d), t) for d, t in args.part], args.results, args.clip)
    return compose(args.run_dir, args.out, args.title)


if __name__ == "__main__":
    raise SystemExit(main())
