#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""avi_dump.py -- dump frames of a Seekfree Assistant MJPEG AVI as PNG + contact sheet.

Reuses the RIFF walker in avi_frames.py.  Writes
  <out>/fXXXX.png        3x nearest-neighbour frames (564x360)
  <out>/sheet_XX.png     contact sheet of 10x10 frames
and prints the frame index / mean brightness table used to pick the interesting
windows.

Usage:
    python tools/avi_dump.py video.avi --out data/xxx --every 15 --scale 3
"""
import argparse
import io
import os
import sys

from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from avi_frames import header, iter_frames  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("avi")
    ap.add_argument("--out", required=True)
    ap.add_argument("--every", type=int, default=15)
    ap.add_argument("--scale", type=int, default=3)
    ap.add_argument("--tile", type=int, default=100, help="frames per sheet (10x10)")
    a = ap.parse_args()

    data = open(a.avi, "rb").read()
    info = header(data)
    frames = list(iter_frames(data))
    print("header:", info, "decoded:", len(frames))
    if not frames:
        return 1
    os.makedirs(a.out, exist_ok=True)

    ims = []
    means = []
    for idx in range(0, len(frames), max(1, a.every)):
        im = Image.open(io.BytesIO(frames[idx])).convert("L")
        ims.append((idx, im))
        means.append((idx, sum(im.getdata()) / (im.width * im.height)))
    print("kept", len(ims), "frames", ims[0][1].size)
    with open(os.path.join(a.out, "frames.txt"), "w", encoding="utf-8") as f:
        for idx, m in means:
            f.write("%d\t%.1f\n" % (idx, m))

    # per-frame PNG
    s = a.scale
    for idx, im in ims:
        im.resize((im.width * s, im.height * s), Image.NEAREST).save(
            os.path.join(a.out, "f%04d.png" % idx))

    # contact sheets
    tw = 10
    th = 10
    cw, ch = 188 * s, 120 * s
    for sheet_i in range(0, len(ims), tw * th):
        chunk = ims[sheet_i:sheet_i + tw * th]
        cols = min(tw, len(chunk))
        rows = (len(chunk) + cols - 1) // cols
        canvas = Image.new("L", (cols * cw, rows * ch), 40)
        for k, (idx, im) in enumerate(chunk):
            x = (k % cols) * cw
            y = (k // cols) * ch
            canvas.paste(im.resize((cw, ch), Image.NEAREST), (x, y))
            d = ImageDraw.Draw(canvas)
            d.text((x + 4, y + 4), str(idx), fill=0)
            d.rectangle([x, y, x + cw - 1, y + ch - 1], outline=0)
        path = os.path.join(a.out, "sheet_%02d.png" % (sheet_i // (tw * th)))
        canvas.save(path)
        print("wrote", path, canvas.size)
    return 0


if __name__ == "__main__":
    sys.exit(main())
