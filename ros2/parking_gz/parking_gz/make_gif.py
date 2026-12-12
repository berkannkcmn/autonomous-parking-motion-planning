"""Small README GIF from a composed video: sped up, scaled down, adaptive palette.

    ros2 run parking_gz make_gif <video.mp4> <out.gif> [--width 480] [--speed 4] [--fps 8] [--colors 64]
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
from PIL import Image


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("video", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--fps", type=float, default=8.0)
    ap.add_argument("--colors", type=int, default=64)
    args, _ = ap.parse_known_args(argv)
    cap = cv2.VideoCapture(str(args.video))
    src_fps = cap.get(cv2.CAP_PROP_FPS) or 15.0
    step = max(1, round(src_fps * args.speed / args.fps))
    frames, k = [], 0
    while True:
        ok, img = cap.read()
        if not ok:
            break
        if k % step == 0:
            h = int(img.shape[0] * args.width / img.shape[1]) // 2 * 2
            img = cv2.resize(img, (args.width, h), interpolation=cv2.INTER_AREA)
            frames.append(Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)))
        k += 1
    pal = frames[len(frames) // 2].quantize(colors=args.colors, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    q[0].save(args.out, save_all=True, append_images=q[1:], duration=int(1000 / args.fps), loop=0, optimize=True)
    print(f"{len(q)} frames -> {args.out} ({args.out.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
