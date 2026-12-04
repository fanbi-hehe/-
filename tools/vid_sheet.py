#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vid_sheet.py -- small focused contact sheets from a decoded frame directory.

The big 8x6 sheets are for overview; this one puts a chosen list of frames on a
3x2 canvas at a readable 3x zoom, labelled by frame index, so one image read is
enough to judge the geometry.

Usage:
    python tools/vid_sheet.py data/xxx --frames 0,6,12,18,24,30 --out data/xxx/u1.png
"""
import argparse
import os
import re
import sys

from PIL import Image, ImageDraw


def find_frames(folder):
    out = {}
    for name in os.listdir(folder):
        m = re.search(r"f(\d+)\.png$", name)
        if m:
            out[int(m.group(1))] = os.path.join(folder, name)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--frames", required=True, help="comma separated frame indices")
    ap.add_argument("--out", required=True)
    ap.add_argument("--scale", type=int, default=3)
    ap.add_argument("--cols", type=int, default=3)
    a = ap.parse_args()

    frames = find_frames(a.folder)
    idx = [int(x) for x in a.frames.split(",") if x.strip()]
    missing = [i for i in idx if i not in frames]
    if missing:
        print("missing frames:", missing)
        return 1

    s = a.scale
    tile_w = tile_h = None
    tiles = []
    for i in idx:
        im = Image.open(frames[i]).convert("L")
        tile_w, tile_h = im.width, im.height
        tiles.append((i, im))
    cw, ch = tile_w * s, tile_h * s
    cols = a.cols
    rows = (len(tiles) + cols - 1) // cols
    canvas = Image.new("L", (cols * cw, rows * ch), 30)
    d = ImageDraw.Draw(canvas)
    for k, (i, im) in enumerate(tiles):
        x, y = (k % cols) * cw, (k // cols) * ch
        canvas.paste(im.resize((cw, ch), Image.NEAREST), (x, y))
        d.rectangle([x, y, x + cw - 1, y + ch - 1], outline=0)
        d.text((x + 5, y + 5), str(i), fill=0)
    canvas.save(a.out)
    print("wrote", a.out, canvas.size)
    return 0


if __name__ == "__main__":
    sys.exit(main())
