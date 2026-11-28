"""One-shot inspection of a dumped .pgm frame.

Prints header/layout checks, brightness/contrast stats, the Otsu threshold,
vignetting, the per-row white runs (the same search the firmware does) and a
first guess at the horizon row, which directly gives the camera pitch.

Usage:
    python tools/inspect_frame.py <frame.pgm> [--f 64.4] [--h 200]
"""

import argparse
import os
import sys

import numpy as np
from PIL import Image

W, H = 188, 120


def read_pgm(path):
    with open(path, "rb") as fh:
        data = fh.read()
    # P5\n<w> <h>\n255\n
    parts = data.split(b"\n", 3)
    if parts[0].strip() != b"P5":
        raise ValueError("not a binary PGM")
    w, h = (int(v) for v in parts[1].split())
    maxv = int(parts[2])
    if maxv != 255:
        raise ValueError(f"unsupported maxval {maxv}")
    px = np.frombuffer(parts[3], dtype=np.uint8)
    if px.size != w * h:
        raise ValueError(f"payload {px.size} != {w}x{h}")
    return px.reshape(h, w)


def otsu(img):
    hist = np.bincount(img.ravel(), minlength=256).astype(np.float64)
    total = hist.sum()
    omega = np.cumsum(hist)
    mu = np.cumsum(hist * np.arange(256))
    mu_t = mu[-1]
    with np.errstate(divide="ignore", invalid="ignore"):
        sigma_b = (mu_t * omega - mu) ** 2 / (omega * (total - omega))
    sigma_b = np.nan_to_num(sigma_b)
    return int(np.argmax(sigma_b))


def row_runs(row, thr):
    """Return (left, right) of the longest white run, or None."""
    white = row > thr
    best = None
    i = 0
    n = len(row)
    while i < n:
        if not white[i]:
            i += 1
            continue
        j = i
        while j < n and white[j]:
            j += 1
        if best is None or (j - i) > (best[1] - best[0]):
            best = (i, j - 1)
        i = j
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pgm")
    ap.add_argument("--f", type=float, default=64.4, help="focal length in pixels")
    ap.add_argument("--h", type=float, default=200.0, help="lens height, mm")
    ap.add_argument("--rows", default="", help="extra rows to print, e.g. 40,50,60,70,80,90")
    args = ap.parse_args()

    img = read_pgm(args.pgm)
    h, w = img.shape
    print(f"file      {args.pgm}")
    print(f"size      {w}x{h}  ({os.path.getsize(args.pgm)} bytes)")
    print(f"range     min={img.min()} max={img.max()} mean={img.mean():.1f} std={img.std():.1f}")
    print(f"dead col  x={w-1} max={img[:, -1].max()}  (expect 0)")

    thr = otsu(img)
    print(f"otsu      {thr}")
    for lo, hi in ((0, 60), (60, 120), (120, 180), (180, 230), (230, 256)):
        pct = 100.0 * ((img >= lo) & (img < hi)).sum() / img.size
        print(f"  {lo:3d}-{hi-1:3d}  {pct:5.1f}%")

    # vignetting: 20x20 centre block vs four corners
    c = img[40:80, 74:114].mean()
    corners = [img[:20, :20].mean(), img[:20, -20:].mean(),
               img[-20:, :20].mean(), img[-20:, -20:].mean()]
    print(f"vignette  centre={c:.1f} corners=" + " ".join(f"{v:.1f}" for v in corners))

    print("\nrow   white%  left right  width   mid   dev")
    rows = list(range(0, 120, 5))
    if args.rows:
        rows = sorted(set(rows) | {int(v) for v in args.rows.split(",") if v})
    for y in rows:
        run = row_runs(img[y], thr)
        wpct = 100.0 * (img[y] > thr).sum() / w
        if run is None:
            print(f"{y:3d}  {wpct:5.1f}     -     -      -     -     -")
            continue
        l, r = run
        mid = (l + r) / 2.0
        print(f"{y:3d}  {wpct:5.1f}  {l:4d} {r:5d} {r-l+1:6d} {mid:6.1f} {mid-w/2:+6.1f}")

    # horizon: first row from the top whose mean brightness jumps = far edge of ground
    rowmean = img.mean(axis=1)
    print("\nrow mean (top 40)")
    print("  " + " ".join(f"{v:3.0f}" for v in rowmean[:40]))

    print("\n--- pitch estimate ---")
    print(f"f = {args.f} px, lens height = {args.h} mm")
    print("pitch theta = atan((59.5 - y_horizon) / f);  row y -> distance d = h/tan(theta+atan((y-59.5)/f))")
    for y in (30, 32, 34, 36, 38, 40, 42):
        print(f"  if horizon at y={y:3d} -> theta={np.degrees(np.arctan((59.5-y)/args.f)):5.1f} deg")


if __name__ == "__main__":
    sys.exit(main())
