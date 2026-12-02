#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fit_a.py —— 用实拍帧复核宽度模型 w(y) = a*(y - v_vp)。

为什么：代码里 a=1390、v_vp=-27 是 2026-11-29 单帧拟合值，但元素帧反算普遍在 1.5~1.8；
直道验收的 w_fit 只有 66%（闸门 80%）。宽度模型偏了，单边补线、开口判据、十字跨度门槛全都偏。

做法：只取“双边实测、不贴边、宽度 40~186 px”的行，最小二乘拟合 w = a*y + b，
      v_vp = -b/a；做一次 3σ 剔除后再拟合；输出 a、v_vp、R²、可用行数、建议值。

用法：
  python tools/fit_a.py data/20261129_v544/frame_now/frame_164399.pgm
  python tools/fit_a.py data/20261129_v544/**/frame_*.pgm
"""
import argparse
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_track as rt  # noqa: E402


def main_run(img, thr, y, prev_mid, prev):
    runs = rt.row_runs(img[y], thr)
    if not runs:
        return None
    for a, b in runs:
        if a <= prev_mid <= b:
            return (a, b)
    if prev is not None:
        best = -1e9
        pick = None
        for a, b in runs:
            ov = min(b, prev[1]) - max(a, prev[0])
            if ov > best:
                best, pick = ov, (a, b)
        if best >= -rt.BREAK_TOL:
            return pick
    widest, pick = -1, None
    for a, b in runs:
        if b - a > widest:
            widest, pick = b - a, (a, b)
    return pick


def collect_widths(path, lo=20, hi=70):
    img = rt.read_pgm(path)
    thr = rt.otsu(img)[0]
    ys, ws = [], []
    prev, prev_mid = None, rt.TRACK_W // 2
    for y in range(110, 19, -1):
        pick = main_run(img, thr, y, prev_mid, prev)
        if pick is None:
            continue
        prev = pick
        prev_mid = (pick[0] + pick[1]) // 2
        l, r = pick
        if lo <= y <= hi and l > 2 and r < rt.TRACK_W - 3 and 40 <= r - l <= 186:
            ys.append(y)
            ws.append(r - l)
    return np.array(ys, float), np.array(ws, float)


def fit_once(ys, ws):
    A = np.vstack([ys, np.ones(len(ys))]).T
    (a, b), *_ = np.linalg.lstsq(A, ws, rcond=None)
    pred = A @ np.array([a, b])
    ss_res = float(((ws - pred) ** 2).sum())
    ss_tot = float(((ws - ws.mean()) ** 2).sum())
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return a, b, r2, pred


def fit(path):
    ys, ws = collect_widths(path)
    if len(ys) < 8:
        return None
    a, b, r2, pred = fit_once(ys, ws)
    # 剔一次离群（>8 px 或 >15%）
    keep = np.abs(ws - pred) <= np.maximum(8.0, ws * 0.15)
    if keep.sum() >= 8:
        a, b, r2, pred = fit_once(ys[keep], ws[keep])
        n = int(keep.sum())
    else:
        n = len(ys)
    if abs(a) < 0.05:
        return None
    return {"a": a, "v_vp": -b / a, "r2": r2, "n": n}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    args = ap.parse_args()
    paths = []
    for f in args.files:
        paths.extend(sorted(glob.glob(f)) or [f])

    ok = []
    print("file                                a      v_vp    R2     n")
    for p in paths:
        r = fit(p)
        if r is None:
            print(f"{os.path.basename(p):35s}  (有效行太少/拟合失败)")
            continue
        ok.append(r)
        print(f"{os.path.basename(p):35s}  {r['a']:.2f}  {r['v_vp']:6.1f}  {r['r2']:.3f}  {r['n']:2d}")

    if not ok:
        return
    good = [r for r in ok if r["r2"] >= 0.95]
    pool = good if good else ok
    a = float(np.median([r["a"] for r in pool]))
    v = float(np.median([r["v_vp"] for r in pool]))
    print("\n建议（取 R2>=0.95 帧的中位数，n=%d）：" % len(pool))
    print(f"  TRACK_W_A_DEFAULT  = {int(round(a * 1000))}   (当前 1390)")
    print(f"  TRACK_W_VVP        = {int(round(v))}          (当前 -27)")
    print("  对照当前模型：w(y) = 1.390*(y+27)")
    for y in (30, 40, 50, 59, 70, 80):
        print(f"    y={y:3d}: 当前模型 {1.390*(y+27):6.1f} px   新拟合 {a*(y-v):6.1f} px")
    print("\n注意：元素/弯道帧的横向截线是弦长，会把 a 偏高；最好用一张直道帧复核。")


if __name__ == "__main__":
    main()
