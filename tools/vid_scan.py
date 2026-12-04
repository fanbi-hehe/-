#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vid_scan.py -- 把一批帧喂给 track_port（固件观测链的 Python 复刻），导出逐帧观测。

用途：拿录像/抽帧做十字、环岛算法的离线调参。**只读**图像，不碰固件。

用法
----
    # 目录 / glob 都行（PGM、PNG 均支持；文件名里的数字当帧号）
    python tools/vid_scan.py data/20261203_xxx/ --csv out.csv --npz out.npz
    python tools/vid_scan.py "data/20261203_xxx/*.pgm" --sheet sheet.png
    python tools/vid_scan.py data/20261203_xxx/ --every 2 --tick-step 80

输出
----
* ``--npz``: 逐行数组 (F,120) uint8：left/right/mid/left_src/right_src/mid_src/
  edge_valid/mid_fixed/mid_filled；标量 (F,) 数组：thr/mean/open_*/w_fit/... /
  geom_*/cross_*/ring_*/path_*/dev/...；另含 ``frame_idx``。
* ``--csv``: 同一批标量，**按列名**（v0 约定：不按下标取）。
* 控制台: 帧数、``open_rows>0`` 的连续段、geom 拐点/断点非零的帧段、
  ``path_state != NORMAL`` 的段、阈值分布。
* ``--sheet``: ``open_rows`` 峰值附近的帧拼 3x 放大联系表，方便目视对照。

帧顺序
------
按文件名里**第一组**数字排序（``v0000.pgm`` / ``clean_0015.pgm`` /
``f_152184.pgm`` / ``frame_0067_mean214_3x.png`` 都能正确取号）；没有数字则按
输入顺序 + 排序下标。固件有帧间状态（path_state / dev 限幅 / 大津法
bin_pct），所以**顺序必须是真实行驶顺序**，否则路径状态机会被喂乱；一次
只喂一条连续序列（不同视频的帧号混在一起排会乱）。
"""

from __future__ import annotations

import argparse
import csv
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_port as tp  # noqa: E402

EXTS = (".pgm", ".png", ".bmp", ".jpg", ".jpeg")

ROW_KEYS = ("left", "right", "mid", "left_src", "right_src", "mid_src",
            "edge_valid", "mid_fixed", "mid_filled")
# 标量字段：CSV/NPZ 都按这些列名输出
SCALAR_KEYS = (
    "thr", "mean", "dark_pct", "overexposed",
    "open_rows", "open_near", "open_run", "open_pct", "open_white", "open_side",
    "geom_lane_rows", "geom_full_rows", "geom_clip_l_run", "geom_clip_r_run",
    "geom_lost_l_run", "geom_lost_r_run", "geom_break_l", "geom_break_r",
    "geom_corner_l_row", "geom_corner_l_col", "geom_corner_r_row", "geom_corner_r_col",
    "geom_valley_row", "geom_valley_w", "geom_open_side", "geom_run_max",
    "w_fit", "w_resid", "w_a_milli", "w_valid", "w_est",
    "cross_phase", "cross_type", "cross_gap_lo", "cross_gap_len", "cross_gap_hi",
    "cross_ok_below", "cross_entry_ok", "cross_exit_found", "cross_exit_row",
    "cross_slope", "cross_path_rows",
    "cross_x_entry", "cross_y_entry", "cross_x_exit", "cross_y_exit",
    "cross_slope_entry", "cross_slope_exit",
    "ring_phase", "ring_gap_len_l", "ring_gap_len_r", "ring_gap_open_l", "ring_gap_open_r",
    "ring_up_row_l", "ring_up_row_r",
    "la_src", "curv_d2", "curv_ok", "curv_n",
    "dev", "dev_norm", "dev_raw", "trend", "lost_flag", "narrow_flag", "obstacle_side",
    "lookahead_row", "whiteout_rows", "whiteout_run_max", "measured_rows",
    "control_valid", "far_rows", "near_rows", "path_state", "path_confidence",
    "path_hold_ms",
)
BIN_KEYS = ("bin_pct_0", "bin_pct_1", "bin_pct_2", "bin_pct_3", "bin_pct_4")


# =====================================================================================================================
# 输入收集
# =====================================================================================================================
def collect(paths, every=1):
    """把目录/glob/文件展开成 [(frame_idx, path), ...]，按帧号排序。"""
    files = []
    for p in paths:
        hits = sorted(glob.glob(p))
        if not hits and os.path.isfile(p):
            hits = [p]
        if not hits and os.path.isdir(p):
            hits = []
            for root, _dirs, names in os.walk(p):
                for n in names:
                    if n.lower().endswith(EXTS):
                        hits.append(os.path.join(root, n))
        for h in hits:
            if h.lower().endswith(EXTS):
                files.append(h)
    if not files:
        return []

    keyed = []
    for i, f in enumerate(files):
        idx = tp.frame_index(f)
        keyed.append((idx if idx is not None else 10 ** 9 + i, i, f))
    keyed.sort(key=lambda t: (t[0], t[2]))
    keyed = keyed[::max(1, every)]
    out = []
    for order, (_idx, _i, f) in enumerate(keyed):
        idx = tp.frame_index(f)
        out.append((idx if idx is not None else order, f))
    return out


# =====================================================================================================================
# 扫描
# =====================================================================================================================
def scan(frames, tick_step=20.0, verbose=True):
    port = tp.TrackPort()
    rows = {k: [] for k in ROW_KEYS}
    scalars = {k: [] for k in SCALAR_KEYS}
    bin_pct = []
    idxs = []

    for n, (idx, path) in enumerate(frames):
        img = tp.load_frame(path)
        f = port.process(img, tick_ms=int(round(n * tick_step)))
        for k in ROW_KEYS:
            rows[k].append(getattr(f, k))
        for k in SCALAR_KEYS:
            scalars[k].append(int(getattr(f, k)))
        bin_pct.append([int(v) for v in f.bin_pct])
        idxs.append(int(idx))
        if verbose and (n + 1) % 100 == 0:
            print("  ... %d/%d frames" % (n + 1, len(frames)))

    out = {
        "frame_idx": np.asarray(idxs, np.int32),
        "bin_pct": np.asarray(bin_pct, np.int16),
    }
    for k in ROW_KEYS:
        out[k] = np.stack(rows[k]).astype(np.uint8)
    for k in SCALAR_KEYS:
        out[k] = np.asarray(scalars[k], np.int32)
    return out


# =====================================================================================================================
# 输出
# =====================================================================================================================
def save_npz(out, path):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    np.savez_compressed(path, **out)
    print("wrote %s (%.1f KB)" % (path, os.path.getsize(path) / 1024.0))


def save_csv(out, path):
    cols = ["frame_idx"] + list(SCALAR_KEYS)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols + list(BIN_KEYS))
        n = len(out["frame_idx"])
        for i in range(n):
            row = [int(out["frame_idx"][i])] + [int(out[k][i]) for k in SCALAR_KEYS]
            row += [int(out["bin_pct"][i][j]) for j in range(5)]
            w.writerow(row)
    print("wrote %s (%d rows)" % (path, len(out["frame_idx"])))


def ranges(mask, idxs):
    """把布尔序列压成 [(start_pos, end_pos, start_idx, end_idx)]。"""
    out = []
    n = len(mask)
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1
        out.append((i, j, int(idxs[i]), int(idxs[j])))
        i = j + 1
    return out


def print_ranges(title, mask, idxs, max_show=12):
    rs = ranges(mask, idxs)
    tot = int(np.sum(mask))
    print("%s: %d 帧 / %d 段" % (title, tot, len(rs)))
    for k, (a, b, ia, ib) in enumerate(rs[:max_show]):
        print("    #%d..#%d  (frame %d..%d, %d 帧)" % (a, b, ia, ib, b - a + 1))
    if len(rs) > max_show:
        print("    ... 其余 %d 段省略" % (len(rs) - max_show))
    return rs


def print_report(out, files):
    idxs = out["frame_idx"]
    n = len(idxs)
    print("=" * 78)
    print("帧数: %d   帧号: %d..%d" % (n, int(idxs[0]), int(idxs[-1])) if n else "帧数: 0")
    if not n:
        return
    thr = out["thr"]
    print("阈值: min %d / p5 %d / 中位 %d / p95 %d / max %d"
          % (thr.min(), int(np.percentile(thr, 5)), int(np.median(thr)),
             int(np.percentile(thr, 95)), thr.max()))
    edges = [0, 100, 150, 190, 215, 256]
    hist = np.histogram(thr, bins=edges)[0]
    print("阈值分布: " + "  ".join("[%d,%d):%d" % (edges[i], edges[i + 1] - 1, hist[i])
                                  for i in range(5)))
    print("亮度 mean: 中位 %d / max %d；过曝帧 %d (%.1f%%)"
          % (int(np.median(out["mean"])), out["mean"].max(),
             int(np.sum(out["overexposed"])), 100.0 * np.mean(out["overexposed"])))
    print("w_fit: 中位 %d / max %d；w_resid: 中位 %d"
          % (int(np.median(out["w_fit"])), out["w_fit"].max(),
             int(np.median(out["w_resid"]))))
    print("path_state: NORMAL %d (%.1f%%), 其它: %s"
          % (int(np.sum(out["path_state"] == 1)),
             100.0 * np.mean(out["path_state"] == 1),
             {int(v): int(c) for v, c in zip(*np.unique(out["path_state"], return_counts=True))}))
    print("-" * 78)

    print_ranges("open_rows > 0", out["open_rows"] > 0, idxs)
    print("-" * 78)
    geo = (out["geom_corner_l_row"] > 0) | (out["geom_corner_r_row"] > 0)
    print_ranges("geom 出现拐点 (corner_l/r_row>0)", geo, idxs)
    brk = (out["geom_break_l"] > 0) | (out["geom_break_r"] > 0)
    rs = print_ranges("geom 出现断点 (break_l/r>0)", brk, idxs)
    if rs:
        # 断点帧里最值得看的几个：断点总数大的
        score = out["geom_break_l"].astype(int) + out["geom_break_r"].astype(int)
        top = np.argsort(score)[::-1][:5]
        print("    断点最多的 5 帧: " + ", ".join(
            "frame %d (L%d/R%d)" % (int(idxs[i]), int(out["geom_break_l"][i]),
                                    int(out["geom_break_r"][i])) for i in top if score[i] > 0))
    print("-" * 78)
    print_ranges("path_state != NORMAL(1)", out["path_state"] != 1, idxs, max_show=8)
    print("-" * 78)
    if out["cross_gap_len"].max() > 0:
        print("cross: gap_len max %d (帧 %s)" % (
            int(out["cross_gap_len"].max()),
            ", ".join(str(int(idxs[i])) for i in np.argsort(out["cross_gap_len"])[::-1][:5]
                      if out["cross_gap_len"][i] > 0)))
        print("       gap_lo 非 255 的帧数 %d；entry_ok %d；type=1/2 %d/%d"
              % (int(np.sum(out["cross_gap_lo"] != 255)), int(np.sum(out["cross_entry_ok"])),
                 int(np.sum(out["cross_type"] == 1)), int(np.sum(out["cross_type"] == 2))))
    else:
        print("cross: 全程没有找到开口段 (gap_len 恒 0)")
    if out["ring_gap_len_l"].max() > 0 or out["ring_gap_len_r"].max() > 0:
        print("ring(诊断): 左开口 max %d 帧数 %d；右开口 max %d 帧数 %d"
              % (int(out["ring_gap_len_l"].max()), int(np.sum(out["ring_gap_len_l"] > 0)),
                 int(out["ring_gap_len_r"].max()), int(np.sum(out["ring_gap_len_r"] > 0))))
    print("=" * 78)


def make_sheet(frames, out, path, scale=3, peak_n=3, span=2, max_tiles=12):
    """open_rows 峰值附近若干帧拼联系表。"""
    from PIL import Image, ImageDraw

    n = len(frames)
    order = np.argsort(out["open_rows"])[::-1]
    picks = []
    for i in order[:peak_n]:
        if out["open_rows"][i] <= 0:
            break
        for d in range(-span, span + 1):
            p = int(i) + d
            if 0 <= p < n and p not in picks:
                picks.append(p)
    if not picks:
        picks = list(range(min(n, max_tiles)))
    picks = sorted(picks)[:max_tiles]

    imgs = []
    for p in picks:
        idx, fpath = frames[p]
        img = tp.load_frame(fpath)
        im = Image.fromarray(img, "L").resize(
            (tp.TRACK_W * scale, tp.TRACK_H * scale), Image.NEAREST)
        imgs.append((p, idx, im))

    cols = min(4, len(imgs))
    rows = (len(imgs) + cols - 1) // cols
    cw, ch = tp.TRACK_W * scale, tp.TRACK_H * scale + 14
    canvas = Image.new("L", (cols * cw, rows * ch), 30)
    d = ImageDraw.Draw(canvas)
    for k, (p, idx, im) in enumerate(imgs):
        x, y = (k % cols) * cw, (k // cols) * ch
        canvas.paste(im, (x, y + 14))
        d.text((x + 3, y + 1),
               "f%d open=%d dev=%+d path=%d" % (
                   idx, int(out["open_rows"][p]), int(out["dev"][p]),
                   int(out["path_state"][p])), fill=230)
    canvas.save(path)
    print("wrote %s %s" % (path, canvas.size))


# =====================================================================================================================
# main
# =====================================================================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description="track_port 批量帧扫描（离线元素算法调参）")
    ap.add_argument("paths", nargs="*", help="目录 / glob / 单个帧文件")
    ap.add_argument("--glob", dest="globpat", action="append",
                    help="额外的 glob（可多次）")
    ap.add_argument("--every", type=int, default=1, help="每 N 帧取 1 帧")
    ap.add_argument("--tick-step", type=float, default=20.0,
                    help="每帧推进的毫秒数（默认 20 = 50fps 视觉帧）")
    ap.add_argument("--npz", help="逐帧数组 + 标量 保存到 .npz")
    ap.add_argument("--csv", help="标量表保存到 .csv（按列名）")
    ap.add_argument("--sheet", help="open_rows 峰值附近帧的联系表 PNG")
    ap.add_argument("--sheet-scale", type=int, default=3)
    ap.add_argument("--limit", type=int, default=0, help="只处理前 N 帧（调试用）")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)

    pats = list(a.paths)
    if a.globpat:
        pats += list(a.globpat)
    if not pats:
        ap.error("至少给一个目录/glob/文件")
    frames = collect(pats, every=a.every)
    if a.limit:
        frames = frames[:a.limit]
    if not frames:
        print("没有找到帧文件（支持 %s）" % ", ".join(EXTS))
        return 1

    print("输入: %d 帧（例: %s）" % (len(frames), frames[0][1]))
    out = scan(frames, tick_step=a.tick_step, verbose=not a.quiet)
    if not a.quiet:
        print_report(out, frames)
    if a.npz:
        save_npz(out, a.npz)
    if a.csv:
        save_csv(out, a.csv)
    if a.sheet:
        make_sheet(frames, out, a.sheet, scale=a.sheet_scale)
    return 0


if __name__ == "__main__":
    sys.exit(main())
