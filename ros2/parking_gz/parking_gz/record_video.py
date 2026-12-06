"""Turn the frames of the recording camera (park.launch.py record:=<dir>) into an MP4.

    ros2 run parking_gz record_video <frames dir> <out.mp4> [--fps 15] [--title "..."]
Frames are ordered by modification time (the camera writes them as the simulation runs).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--title", default="")
    args, _ = ap.parse_known_args(argv)
    files = sorted(args.frames.glob("*.png"), key=lambda f: f.stat().st_mtime)
    if not files:
        print(f"no frames in {args.frames}")
        return 1
    first = cv2.imread(str(files[0]))
    h, w = first.shape[:2]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    vw = cv2.VideoWriter(str(args.out), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h))
    for k, f in enumerate(files):
        img = cv2.imread(str(f))
        if img is None:
            continue
        t = k / args.fps
        label = f"{args.title}   t = {t:5.1f} s" if args.title else f"t = {t:5.1f} s"
        cv2.rectangle(img, (0, 0), (w, 36), (0, 0, 0), -1)
        cv2.putText(img, label, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        vw.write(img)
    vw.release()
    print(f"{len(files)} frames -> {args.out} ({len(files) / args.fps:.0f} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
