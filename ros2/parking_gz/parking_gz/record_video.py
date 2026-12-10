"""Videos of a run: the 3D scene (recording camera) and, below it, "the car's view" (lidar map).

1) While the run goes (park.launch.py record:=<dir>), grab the camera frames with their sim time:
       ros2 run parking_gz record_video --grab <frames dir>
   (gz renders a camera only while someone subscribes; this process is that subscriber)
2) Afterwards compose the video:
       ros2 run parking_gz record_video <frames dir> <out.mp4> --title "..." \
           [--snapshots <dir> --trace <run trace json>]
   With snapshots (lidar_mapper, PARKING_MAPPER_SNAPSHOTS=<dir>) and the run trace (parking_node,
   ~/parking_gz_results/runs/*.json) a second panel shows the occupancy map the car has built
   (grey unknown, white free, black obstacle), the live scan of every lidar, the planned path,
   the car and the goal, and flags re-plans / emergency stops -- all at the frame's sim time.
"""

from __future__ import annotations

import argparse
import bisect
import json
import signal
import time
from pathlib import Path

import cv2
import numpy as np

# BGR colours
SENSOR_COLOURS = {"roof": (255, 200, 0), "fl": (0, 140, 255), "fr": (0, 140, 255), "rl": (220, 60, 220),
                  "rr": (220, 60, 220)}
FPS = 15.0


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


# ------------------------------------------------------------------ 2) composing
def _frames(d: Path) -> tuple[list[float], list[Path]]:
    files = sorted(d.glob("*.jpg"), key=lambda f: float(f.stem))
    return [float(f.stem) for f in files], files


def _label(img, text: str, org, scale=0.65, colour=(255, 255, 255), bg=(0, 0, 0)) -> None:
    (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    x, y = org
    cv2.rectangle(img, (x - 6, y - h - 8), (x + w + 6, y + 8), bg, -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 2, cv2.LINE_AA)


class MapPanel:
    """Draws one snapshot (+ plan / events from the trace) into a W-pixel-wide panel."""

    def __init__(self, snap_dir: Path, trace: dict | None, width: int):
        self.files = sorted(snap_dir.glob("snap_*.npz"), key=lambda f: float(f.stem[5:]))
        self.times = [float(f.stem[5:]) for f in self.files]
        first = np.load(self.files[0])
        x0, y0, x1, y1 = first["bounds"]
        self.view = (x0 - 3.0, y0 - 3.0, x1 + 3.0, y1 + 3.0)
        self.s = width / (self.view[2] - self.view[0])  # px per metre
        self.w, self.h = width, int(round((self.view[3] - self.view[1]) * self.s / 2) * 2)
        self.trace = trace or {}
        self.plans = sorted(self.trace.get("plans", []), key=lambda p: p.get("t", 0.0))
        self.plan_t = [p.get("t", 0.0) for p in self.plans]
        self.events = self.trace.get("events", [])
        self._cache = (None, None)
        from parking_gz.common import add_repo_to_path
        add_repo_to_path()
        from src.vehicle.footprint import vehicle_polygon
        from src.vehicle.params import DEFAULT_PARAMS
        self.footprint = lambda pose: np.array(vehicle_polygon(tuple(pose), DEFAULT_PARAMS).exterior.coords)

    def px(self, xy: np.ndarray) -> np.ndarray:
        x0, y0, x1, y1 = self.view
        return np.column_stack([(xy[:, 0] - x0) * self.s, (y1 - xy[:, 1]) * self.s]).astype(np.int32)

    def _dots(self, img: np.ndarray, uv: np.ndarray, col: np.ndarray, r: int) -> None:
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        u, v = uv[ok, 0], uv[ok, 1]
        for du in range(-r, r + 1):
            for dv in range(-r, r + 1):
                img[np.clip(v + dv, 0, self.h - 1), np.clip(u + du, 0, self.w - 1)] = col

    def _base(self, snap) -> np.ndarray:
        occ = snap["occ"]
        rgb = np.empty(occ.shape + (3,), np.uint8)
        rgb[:] = 95  # unknown
        known = occ >= 0
        g = np.clip(235 - occ.astype(np.float32) * 2.2, 15, 235).astype(np.uint8)
        rgb[known] = g[known][:, None]
        img = np.flipud(rgb)  # row 0 = highest y
        ox, oy = snap["origin"]
        res = float(snap["res"])
        x0, y0, x1, y1 = self.view
        H, W = occ.shape
        # map the snapshot raster (origin, res) onto the panel view
        M = np.float32([[res * self.s, 0, (ox - x0) * self.s], [0, res * self.s, (y1 - (oy + H * res)) * self.s]])
        return cv2.warpAffine(img, M, (self.w, self.h), flags=cv2.INTER_NEAREST, borderValue=(95, 95, 95))

    def draw(self, t: float) -> np.ndarray:
        k = bisect.bisect_right(self.times, t) - 1
        if k < 0:
            return np.full((self.h, self.w, 3), 95, np.uint8)
        if self._cache[0] != k:
            snap = np.load(self.files[k])
            self._cache = (k, (snap, self._base(snap)))
        snap, base = self._cache[1]
        img = base.copy()
        names = [str(n) for n in snap["sensors"]]
        pts = snap["pts"]
        for i, name in enumerate(names):
            p = pts[pts[:, 3] == i]
            col = np.array(SENSOR_COLOURS.get(name, (0, 255, 255)), np.uint8)
            ground = p[:, 2] == 0
            self._dots(img, self.px(p[ground, :2]), (col * 0.6).astype(np.uint8), 0)  # ground: faint pixels
            self._dots(img, self.px(p[~ground, :2]), col, 1)  # obstacles: 3x3 dots
        if self.trace.get("goal"):
            cv2.polylines(img, [self.px(self.footprint(self.trace["goal"]))], True, (0, 220, 255), 2, cv2.LINE_AA)
        j = bisect.bisect_right(self.plan_t, t) - 1
        if j >= 0:
            path = np.array(self.plans[j]["path"])[:, :2]
            cv2.polylines(img, [self.px(path)], False, (60, 200, 60), 2, cv2.LINE_AA)
        fp = self.px(self.footprint(snap["pose"]))
        over = img.copy()
        cv2.fillPoly(over, [fp], (40, 40, 220))
        img = cv2.addWeighted(over, 0.6, img, 0.4, 0)
        cv2.polylines(img, [fp], True, (20, 20, 160), 2, cv2.LINE_AA)
        # the recording camera looks from the far (+y) side: turn the map the same way round
        img = np.ascontiguousarray(cv2.rotate(img, cv2.ROTATE_180))
        recent = [e for e in self.events if 0.0 <= t - e[0] <= 1.5]
        if recent:
            msg = "ACIL DURMA" if recent[-1][1] == "estop" else "YOL KAPANDI -> YENIDEN PLANLAMA"
            _label(img, msg, (self.w // 2 - 180, 40), 0.8, (255, 255, 255), (0, 0, 200))
        _label(img, "Aracin gozunden: LiDAR haritasi (gri bilinmiyor, beyaz bos, siyah engel)", (14, self.h - 16), 0.55)
        x = self.w - 420
        for text, col in (("tavan LiDAR", SENSOR_COLOURS["roof"]), ("on kose", SENSOR_COLOURS["fl"]),
                          ("arka kose", SENSOR_COLOURS["rl"]), ("plan", (60, 200, 60))):
            cv2.circle(img, (x, 28), 7, col, -1)
            cv2.putText(img, text, (x + 12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(img, text, (x + 12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
            x += 105
        return img


def compose(frames_dir: Path, out: Path, title: str, snap_dir: Path | None, trace_path: Path | None) -> int:
    times, files = _frames(frames_dir)
    if not files:
        print(f"no frames in {frames_dir}")
        return 1
    first = cv2.imread(str(files[0]))
    h, w = first.shape[:2]
    panel = None
    if snap_dir is not None and any(snap_dir.glob("snap_*.npz")):
        trace = json.loads(trace_path.read_text()) if trace_path and trace_path.exists() else None
        panel = MapPanel(snap_dir, trace, w)
    H = h + (panel.h if panel else 0)
    out.parent.mkdir(parents=True, exist_ok=True)
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (w, H))
    t0, t1 = times[0], times[-1]
    n = 0
    t = t0
    while t <= t1 + 1e-6:
        k = bisect.bisect_right(times, t) - 1
        cam = cv2.imread(str(files[max(k, 0)]))
        _label(cam, f"{title}   t = {t - t0:5.1f} s" if title else f"t = {t - t0:5.1f} s", (14, 30), 0.7)
        frame = np.vstack([cam, panel.draw(t)]) if panel else cam
        vw.write(frame)
        n += 1
        t = t0 + n / FPS
    vw.release()
    print(f"{n} frames ({n / FPS:.0f} s, sim {t0:.1f}-{t1:.1f} s) -> {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames", type=Path, nargs="?")
    ap.add_argument("out", type=Path, nargs="?")
    ap.add_argument("--grab", type=Path, help="subscribe to the recording camera and save frames here")
    ap.add_argument("--title", default="")
    ap.add_argument("--snapshots", type=Path)
    ap.add_argument("--trace", type=Path)
    args, _ = ap.parse_known_args(argv)
    if args.grab:
        return grab(args.grab)
    return compose(args.frames, args.out, args.title, args.snapshots, args.trace)


if __name__ == "__main__":
    raise SystemExit(main())
