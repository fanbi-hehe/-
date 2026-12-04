#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""raw_probe.py -- per-frame RAW-RUN structural features (元素检测的观测层原型).

为什么单独一层：`track_geom_scan()` / `track_cross_scan()` 都只看"每行一条主白段"，
而十字/环岛真正可分的信号是 **一行里出现多条白段（中间夹暗块）** 和 **单侧整片贴边**。
这里直接从原始灰度图逐行切白段，输出这些结构量，配合 `track_port` 的现有光测量一起看。

特征（每帧）：
  runs2_far / runs2_near : y<FAR_SPLIT / y>=FAR_SPLIT 行里"有内部暗缝(宽>=GAP_MIN)"的行数
  gapw_far / gapw_near   : 内部暗缝最大宽度
  gap_cx_far             : 最宽内部暗缝的中心 x（<94 偏左 / >94 偏右）
  clip_l / clip_r        : 左/右贴边行数（主白段）
  wide130 / wide150      : 主白段宽 >=130% / >=150% 模型宽的行数（band 内）
  white_frac             : 整幅白像素比例
以及 track_port 的 open_rows/open_pct/open_white/open_near/open_side/w_fit/la_src/
path_state/dev/ret 十字诊断。

用法：
  python tools/raw_probe.py "data/xxx/clean_*.pgm" --csv out.csv
  python tools/raw_probe.py "data/xxx/clean_*.pgm" --frames 10,20,30   # 只看几帧的逐行散点
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_port as tp  # noqa: E402

W, H = 188, 120
A_MILLI, VVP = 1390, -27
FAR_SPLIT = 66          # y < FAR_SPLIT 算"远处"
GAP_MIN = 4             # 内部暗缝最小宽度（px）才算"夹块"
BAND_LO, BAND_HI = 20, 110
CLIP_BAND_LO, CLIP_BAND_HI = 20, 80    # 贴边只在这段算：y>81 几何必然全白
MULTI_BAND_LO, MULTI_BAND_HI = 10, 80
MIN_SIDE_PX = 12                       # 内部暗缝两侧白段都要够宽，排除画面边缘


def model_w(y):
    return max(2.0, A_MILLI * max(y - VVP, 20) / 1000.0)


def row_runs(row, thr, merge=8, maxruns=8):
    runs = []
    x = 0
    while x < W:
        while x < W and row[x] < thr:
            x += 1
        if x >= W:
            break
        st = x
        while x < W and row[x] >= thr:
            x += 1
        runs.append([st, x - 1])
        if len(runs) >= maxruns:
            break
    out = []
    for st, en in runs:
        if out and st - out[-1][1] - 1 <= merge:
            out[-1][1] = en
        else:
            out.append([st, en])
    return out


def analyse(img, port):
    fr = port.process(img)
    thr = fr.thr
    fn = dict(
        thr=thr, mean=fr.mean, overexposed=fr.overexposed,
        open_rows=fr.open_rows, open_pct=fr.open_pct, open_run=fr.open_run,
        open_near=fr.open_near, open_white=fr.open_white, open_side=fr.open_side,
        w_fit=fr.w_fit, la_src=fr.la_src, path_state=fr.path_state, dev=fr.dev,
        geom_lane=fr.geom_lane_rows, geom_full=fr.geom_full_rows,
        geom_clip_l=fr.geom_clip_l_run, geom_clip_r=fr.geom_clip_r_run,
        geom_lost_l=fr.geom_lost_l_run, geom_lost_r=fr.geom_lost_r_run,
        geom_break_l=fr.geom_break_l, geom_break_r=fr.geom_break_r,
        geom_cor_l_row=fr.geom_corner_l_row, geom_cor_l_col=fr.geom_corner_l_col,
        geom_cor_r_row=fr.geom_corner_r_row, geom_cor_r_col=fr.geom_corner_r_col,
        cross_gap_len=fr.cross_gap_len, cross_gap_lo=fr.cross_gap_lo,
        cross_entry_ok=fr.cross_entry_ok, cross_type=fr.cross_type,
    )

    n_white = 0
    runs2_far = runs2_near = 0
    gapw_far = gapw_near = 0
    gap_cx_far = -1
    gap_best = 0
    wide130 = wide150 = 0
    clip_l = clip_r = 0
    clip_l_band = clip_r_band = 0
    lost_l_band = lost_r_band = 0
    multi_band = 0
    area = 0
    for y in range(0, H):
        row = img[y]
        n_white += int(np.count_nonzero(row >= thr))
        runs = row_runs(row, thr, merge=0)          # 原始段，不合并，才能看到细暗缝
        if not runs:
            continue
        area += 1
        l, r = runs[0][0], runs[-1][1]
        if l <= 1:
            clip_l += 1
        if r >= W - 2:
            clip_r += 1
        if CLIP_BAND_LO <= y <= CLIP_BAND_HI:
            if l <= 1:
                clip_l_band += 1
            if r >= W - 2:
                clip_r_band += 1
            if fr.left_src[y] != tp.EDGE_MEASURED:
                lost_l_band += 1
            if fr.right_src[y] != tp.EDGE_MEASURED:
                lost_r_band += 1
        # 内部暗缝：相邻两段之间、且两侧都在画面内、两侧白段都够宽
        best_gap = 0
        best_cx = -1
        for k in range(len(runs) - 1):
            w0 = runs[k][1] - runs[k][0] + 1
            w1 = runs[k + 1][1] - runs[k + 1][0] + 1
            g0 = runs[k][1] + 1
            g1 = runs[k + 1][0] - 1
            gw = g1 - g0 + 1
            if (gw >= GAP_MIN and g0 > 2 and g1 < W - 3 and gw > best_gap
                    and w0 >= MIN_SIDE_PX and w1 >= MIN_SIDE_PX):
                best_gap = gw
                best_cx = (g0 + g1) // 2
        if best_gap:
            if y < FAR_SPLIT:
                runs2_far += 1
                if best_gap > gapw_far:
                    gapw_far = best_gap
                if best_gap >= gap_best:
                    gap_best = best_gap
                    gap_cx_far = best_cx
            else:
                runs2_near += 1
                gapw_near = max(gapw_near, best_gap)
        if MULTI_BAND_LO <= y <= MULTI_BAND_HI:
            good = [q for q in runs if q[1] - q[0] + 1 >= MIN_SIDE_PX]
            if len(good) >= 2:
                multi_band += 1
        if BAND_LO <= y <= BAND_HI:
            m = model_w(y)
            if r - l >= 1.30 * m:
                wide130 += 1
            if r - l >= 1.50 * m:
                wide150 += 1
    fn.update(
        white_frac=round(n_white / float(W * H), 3),
        runs2_far=runs2_far, runs2_near=runs2_near,
        gapw_far=gapw_far, gapw_near=gapw_near, gap_cx_far=gap_cx_far,
        clip_l=clip_l, clip_r=clip_r,
        clip_l_band=clip_l_band, clip_r_band=clip_r_band, multi_band=multi_band,
        lost_l_band=lost_l_band, lost_r_band=lost_r_band,
        wide130=wide130, wide150=wide150,
    )
    return fn, fr


def load_paths(patterns):
    files = []
    for p in patterns:
        hit = sorted(glob.glob(p))
        if not hit and os.path.isfile(p):
            hit = [p]
        files.extend(hit)
    return files


def frame_of(path):
    import re
    m = re.findall(r"\d+", os.path.basename(path))
    return int(m[0]) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("patterns", nargs="+")
    ap.add_argument("--csv")
    ap.add_argument("--tick-step", type=int, default=80)
    ap.add_argument("--frames", help="comma list: dump per-row runs for these frame indices")
    a = ap.parse_args()

    files = load_paths(a.patterns)
    if not files:
        print("no frames", file=sys.stderr)
        return 1
    want = set(int(x) for x in a.frames.split(",")) if a.frames else set()
    port = tp.TrackPort()
    rows = []
    for k, path in enumerate(files):
        img = tp.read_pgm(path) if path.lower().endswith(".pgm") else tp.read_png(path)
        if img is None:
            print("skip", path)
            continue
        idx = frame_of(path)
        if idx is None:
            idx = k
        fn, fr = analyse(img, port)
        fn["frame"] = idx
        rows.append(fn)
        if idx in want:
            print("\n=== frame %d  thr=%d mean=%d" % (idx, fn["thr"], fn["mean"]))
            for y in range(H - 1, -1, -2):
                runs = row_runs(img[y], fn["thr"], merge=0)
                print(" y=%3d " % y + " ".join("%d-%d" % (s, e) for s, e in runs))
        if (k + 1) % 100 == 0:
            print("  ... %d/%d" % (k + 1, len(files)))
    if not rows:
        return 1

    cols = ["frame", "thr", "mean", "overexposed", "white_frac", "open_rows",
            "open_pct", "open_run", "open_near", "open_white", "open_side",
            "w_fit", "la_src", "path_state", "dev",
            "runs2_far", "runs2_near", "gapw_far", "gapw_near", "gap_cx_far",
            "clip_l", "clip_r", "clip_l_band", "clip_r_band", "lost_l_band", "lost_r_band", "multi_band", "wide130", "wide150",
            "geom_lane", "geom_full", "geom_clip_l", "geom_clip_r",
            "geom_lost_l", "geom_lost_r", "geom_break_l", "geom_break_r",
            "geom_cor_l_row", "geom_cor_l_col", "geom_cor_r_row", "geom_cor_r_col",
            "cross_gap_len", "cross_gap_lo", "cross_entry_ok", "cross_type"]
    short = ["f", "thr", "mean", "ovr", "wfr", "oR", "oPct", "oRun", "oNr", "oW", "oSd",
             "wfit", "la", "path", "dev", "r2f", "r2n", "gwF", "gwN", "gxF",
             "clL", "clR", "clbL", "clbR", "lsbL", "lsbR", "mB", "w130", "w150", "gLane", "gFull", "gclL", "gclR",
             "glsL", "glsR", "brL", "brR", "corLr", "corLc", "corRr", "corRc",
             "xgLen", "xgLo", "xEnt", "xTy"]
    print("\n" + " ".join("%5s" % s for s in short))
    for r in rows:
        print(" ".join("%5s" % str(r[c])[:5] for c in cols))

    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows([{k: r.get(k) for k in cols} for r in rows])
        print("wrote", a.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
