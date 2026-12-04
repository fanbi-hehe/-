#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""avi_clean.py -- decode a Seekfree Assistant MJPEG AVI and strip the PC-drawn
overlay back to a clean 8-bit grayscale frame.

Why this exists
---------------
The Assistant records the *composited* camera widget, so the boundary / midline /
lookahead-row / open-band primitives the board sends are burned into the video as
COLOUR pixels on an otherwise grayscale image.  Those lines sit exactly on the
edges and rows we want to measure, so they must be removed before the offline
track pipeline sees the frame.

How
---
The MT9V03X is monochrome, so any pixel with real chroma is overlay (JPEG noise
stays within a couple of luma levels).  Overlay colours used by link_wifi.c:
    left edge  green  (0,255,0)      right edge blue   (0,0,255)
    mid meas   white  (255,255,255)  mid est    yellow (255,255,0)
    mid elem   red    (255,0,0)      band       (123,191,123)
    lookahead  red    (255,0,0)
=> mask = (max(rgb) - min(rgb) > CHROMA_MIN), dilated by DILATE px, then each masked
pixel is replaced by the average of the nearest clean pixel above and below it in
the same column (vertical interpolation follows the ground-texture gradient;
horizontal fallback for the rare fully-masked column).

Usage
-----
    python tools/avi_clean.py video.avi --out data/xxx --every 5
    python tools/avi_clean.py video.avi --out data/xxx --list-only
Writes <out>/f%04d.png (3x nearest), <out>/clean_%04d.pgm (raw 188x120 8-bit),
<out>/sheet_%02d.png (10x10 contact sheet with frame index), <out>/frames.txt
(index, mean, mask%).
"""
import argparse
import io
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from avi_frames import header, iter_frames  # noqa: E402

CHROMA_MIN = 12      # max(rgb)-min(rgb) above this = overlay
DILATE = 1           # grow the mask by N px to swallow JPEG ringing


def decode(rgb):
    """Return (gray float32 HxW, overlay mask bool HxW)."""
    a = rgb.astype(np.int32)          # int16 overflows: 255*299 > 32767
    g = (a[:, :, 0] * 299 + a[:, :, 1] * 587 + a[:, :, 2] * 114) // 1000
    chroma = a.max(axis=2) - a.min(axis=2)
    m = chroma > CHROMA_MIN
    if DILATE > 0 and m.any():
        grown = m.copy()
        for dy in range(-DILATE, DILATE + 1):
            for dx in range(-DILATE, DILATE + 1):
                if dx == 0 and dy == 0:
                    continue
                grown |= np.roll(np.roll(m, dy, axis=0), dx, axis=1)
        m = grown
    return g.astype(np.float32), m


def inpaint_vertical(g, m):
    """Vertical neighbour interpolation for masked pixels; horizontal fallback."""
    if not m.any():
        return g
    h, w = g.shape
    out = g.copy()
    ys, xs = np.where(m)
    for y, x in zip(ys, xs):
        up = y - 1
        while up >= 0 and m[up, x]:
            up -= 1
        dn = y + 1
        while dn < h and m[dn, x]:
            dn += 1
        if up >= 0 and dn < h:
            out[y, x] = 0.5 * (g[up, x] + g[dn, x])
        elif up >= 0:
            out[y, x] = g[up, x]
        elif dn < h:
            out[y, x] = g[dn, x]
        else:
            xl = x - 1
            while xl >= 0 and m[y, xl]:
                xl -= 1
            xr = x + 1
            while xr < w and m[y, xr]:
                xr += 1
            vals = [g[y, q] for q in (xl, xr) if 0 <= q < w]
            out[y, x] = float(np.mean(vals)) if vals else 0.0
    return out


def save_pgm(path, img8):
    h, w = img8.shape
    with open(path, "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h))
        f.write(img8.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("avi")
    ap.add_argument("--out")
    ap.add_argument("--every", type=int, default=5)
    ap.add_argument("--png-scale", type=int, default=3)
    ap.add_argument("--cols", type=int, default=8)
    ap.add_argument("--rows", type=int, default=6)
    ap.add_argument("--list-only", action="store_true")
    a = ap.parse_args()

    data = open(a.avi, "rb").read()
    info = header(data)
    frames = list(iter_frames(data))
    print("header:", info, "decoded:", len(frames))
    if not frames or a.list_only:
        return 0

    os.makedirs(a.out, exist_ok=True)
    s = a.png_scale
    ims = []
    rows = []
    for idx in range(0, len(frames), max(1, a.every)):
        try:
            rgb = np.asarray(Image.open(io.BytesIO(frames[idx])).convert("RGB"))
        except Exception as exc:          # truncated jpeg at the end of a file
            print("frame %d decode failed: %s" % (idx, exc))
            continue
        g, m = decode(rgb)
        clean = inpaint_vertical(g, m)
        clean8 = np.clip(clean + 0.5, 0, 255).astype(np.uint8)
        ims.append((idx, Image.fromarray(clean8, "L")))
        rows.append((idx, float(clean8.mean()), 100.0 * m.mean()))
        if a.out:
            save_pgm(os.path.join(a.out, "clean_%04d.pgm" % idx), clean8)

    with open(os.path.join(a.out, "frames.txt"), "w", encoding="utf-8") as f:
        for idx, mean, mpct in rows:
            f.write("%d\t%.1f\t%.2f\n" % (idx, mean, mpct))
    print("kept %d frames, overlay mask median %.2f%%"
          % (len(rows), float(np.median([r[2] for r in rows])) if rows else 0.0))

    for idx, im in ims:
        im.resize((im.width * s, im.height * s), Image.NEAREST).save(
            os.path.join(a.out, "f%04d.png" % idx))

    tw = a.cols
    th = a.rows
    cw, ch = ims[0][1].width * s, ims[0][1].height * s
    for sheet_i in range(0, len(ims), tw * th):
        chunk = ims[sheet_i:sheet_i + tw * th]
        cols = min(tw, len(chunk))
        nrows = (len(chunk) + cols - 1) // cols
        canvas = Image.new("L", (cols * cw, nrows * ch), 40)
        d = ImageDraw.Draw(canvas)
        for k, (idx, im) in enumerate(chunk):
            x, y = (k % cols) * cw, (k // cols) * ch
            canvas.paste(im.resize((cw, ch), Image.NEAREST), (x, y))
            d.text((x + 4, y + 4), str(idx), fill=0)
            d.rectangle([x, y, x + cw - 1, y + ch - 1], outline=0)
        path = os.path.join(a.out, "sheet_%02d.png" % (sheet_i // (tw * th)))
        canvas.save(path)
        print("wrote", path, canvas.size)
    return 0


if __name__ == "__main__":
    sys.exit(main())
