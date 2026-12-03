#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cam_align.py -- measure camera yaw (and pitch) from the image alone.

Why: "摄像头是不是又歪了" is the question you cannot answer by looking at `dev`,
because `dev` is `mid(row 59) - 94` and the P loop drives that to zero by
steering.  A yawed camera therefore hides itself: the car just drives with a
permanent lateral offset.

The trick: every straight world line converges at the vanishing point of its
direction.  So the TRACK centreline's vanishing point sits at

    vp_x = mid(y) extrapolated to row v_vp
         = x_center + f * tan(yaw)

and `x_center` is 94 for this camera.  vp_x is independent of where the car
is laterally, so it measures yaw only:

    yaw_deg = atan((vp_x - 94) * (w_world / (W_px * f)))  -- reported as px

100 px of track width maps to w(y) px, so 1 px of image ~ (track_mm/100) mm at
the rows we fit; we report the offset in image px and in mm of lateral shift at
the 403 mm lookahead row, which is the number that matters for the car.

Only straight, fully-visible, double-edge rows are used: `mid(y)` must fit a
line with small residual, both edges inside the image, width inside 40..186.

Usage:
    python tools/cam_align.py data/20261202_直道/frames/*.pgm
    python tools/cam_align.py "%TEMP%/avi1335/*.pgm"
"""
import argparse
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_track as rt  # noqa: E402


def profile(img, thr):
    """Continuity-tracked run per row, near (y big) to far (y small)."""
    prev_mid = rt.TRACK_W // 2
    prev = None
    rows = []
    for y in range(108, 27, -1):
        runs = rt.row_runs(img[y], thr)
        if not runs:
            continue
        pick = None
        for a, b in runs:
            if a <= prev_mid <= b:
                pick = (a, b)
                break
        if pick is None and prev is not None:
            best, pick = -1e9, None
            for a, b in runs:
                ov = min(b, prev[1]) - max(a, prev[0])
                if ov > best:
                    best, pick = ov, (a, b)
            if best < -rt.BREAK_TOL:
                pick = None
        if pick is None:
            widest, pick = -1, None
            for a, b in runs:
                if b - a > widest:
                    widest, pick = b - a, (a, b)
        if pick is None:
            continue
        prev = pick
        prev_mid = (pick[0] + pick[1]) // 2
        rows.append((y, pick[0], pick[1], prev_mid, pick[1] - pick[0]))
    return rows


def render(path, out_png, scale=4):
    """Draw the measured centreline + the 94 px axis on one frame."""
    from PIL import Image, ImageDraw
    img = rt.read_pgm(path)
    if img is None:
        return False
    thr = rt.otsu(img)[0]
    rows = profile(img, thr)
    ok = [r for r in rows if r[1] > 0 and r[2] < rt.TRACK_W - 1 and 40 <= r[4] <= 186]
    if len(ok) < 10:
        ok = rows
    if not ok:
        return False
    y = np.array([r[0] for r in ok], float)
    m = np.array([r[3] for r in ok], float)
    q, p = np.polyfit(y, m, 1)

    im = Image.fromarray(img, "L").convert("RGB").resize(
        (img.shape[1] * scale, img.shape[0] * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)
    for r in ok:
        d.ellipse([r[1] * scale - 1, r[0] * scale - 1, r[1] * scale + 1, r[0] * scale + 1],
                  fill=(0, 255, 0))
        d.ellipse([r[2] * scale - 1, r[0] * scale - 1, r[2] * scale + 1, r[0] * scale + 1],
                  fill=(0, 255, 0))
    for yy in range(28, 110, 2):
        xx = int(round(p + q * yy))
        d.point([xx * scale, yy * scale], fill=(255, 0, 0))
    d.line([94 * scale, 0, 94 * scale, img.shape[0] * scale], fill=(0, 200, 255))
    d.line([0, 59 * scale, img.shape[1] * scale, 59 * scale], fill=(255, 220, 0))
    im.save(out_png)
    return True



def measure(path):
    img = rt.read_pgm(path)
    if img is None:
        return None
    thr = rt.otsu(img)[0]
    rows = profile(img, thr)
    # both edges really inside the image, sane width
    ok = [r for r in rows
          if r[1] > 0 and r[2] < rt.TRACK_W - 1 and 40 <= r[4] <= 186]
    if len(ok) < 22:
        return None
    if max(r[0] for r in ok) - min(r[0] for r in ok) < 32:
        return None                      # too short a lever arm to extrapolate
    y = np.array([r[0] for r in ok], float)
    w = np.array([r[4] for r in ok], float)
    m = np.array([r[3] for r in ok], float)

    # width model w = a*(y - v_vp)
    a_f, b_f = np.polyfit(y, w, 1)
    if a_f <= 0.05:
        return None
    v_vp = -b_f / a_f

    # centreline mid = p + q*y, must actually be a straight line
    q_coef, p_coef = np.polyfit(y, m, 1)
    resid = float(np.sqrt(np.mean((m - (p_coef + q_coef * y)) ** 2)))
    vp_x = p_coef + q_coef * v_vp
    return {
        "a": a_f, "v_vp": v_vp, "n": len(ok), "resid": resid,
        "vp_x": vp_x, "slope": q_coef,
        "mid59": p_coef + q_coef * 59.0,
    }


def summarize(files, label, max_resid=1.2):
    vals = []
    for f in files:
        r = measure(f)
        if r is None:
            continue
        if r["resid"] > max_resid:      # curved / broken -> not a straight test
            continue
        vals.append(r)
    if not vals:
        print(f"{label}: no usable straight frame ({len(files)} tried)")
        return None
    g = lambda k: np.array([v[k] for v in vals])
    vp, a, vv = g("vp_x"), g("a"), g("v_vp")
    print(f"{label}: {len(vals)}/{len(files)} straight frames")
    print(f"    vp_x    median {np.median(vp):6.1f} px   (ideal 94.0)   "
          f"IQR {np.percentile(vp, 25):.0f}..{np.percentile(vp, 75):.0f}")
    print(f"    a       median {np.median(a):6.3f}       v_vp median {np.median(vv):+5.1f}")
    print(f"    mid@59  median {np.median(g('mid59')):6.1f}   resid median {np.median(g('resid')):.2f} px")
    return dict(vp=float(np.median(vp)), a=float(np.median(a)), vvp=float(np.median(vv)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--max-resid", type=float, default=1.2,
                    help="reject frames whose centreline is not straight (px)")
    ap.add_argument("--png", help="render the first usable frame to this PNG")
    a = ap.parse_args()
    files = []
    sep = []
    for p in a.paths:
        hit = sorted(glob.glob(p))
        if hit:
            files.extend(hit)
            sep.append((p, len(hit)))
    if not files:
        print("no files", file=sys.stderr)
        return 1

    # one summary per argument (so several videos compare side by side)
    i = 0
    for pat, n in sep:
        summarize(files[i:i + n], os.path.basename(pat.rstrip("*/\\")) or pat, a.max_resid)
        i += n
    if a.png:
        ok = False
        for f in files:
            r = measure(f)
            if r and r["resid"] <= a.max_resid:
                ok = render(f, a.png)
                print(f"rendered {f} -> {a.png}")
                break
        if not ok:
            print("no usable frame to render", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
