#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
replay_track.py —— 把 v5.4.2 的视觉流水线原样搬到 PC 上跑，用来离线对比宽度模型。

它做三件事：
  1. 忠实复刻 code/track.c 的处理链（大津法 -> 逐行白段 -> 由近及远跟踪 -> 单边补线
     -> 行间限幅 -> 中值平滑 -> 均匀化 -> 丢线统计 -> 偏差），逐帧输出中间量和 dev。
  2. 在同一批帧上做 e_single 实验：对"左右边界都实测"的行，人为丢掉一侧，
     分别用 v5.4.2 的全局 w_est 和仿射模型 w(y)=a*y+b 补中线，和真值比。
  3. 出 CSV / Markdown 报告 / 叠加对比图。

注意：本工具只复刻"观测层"。固件里的 HOLD / WFOL / 丢线状态机依赖历史，
不属于单帧可观测量，这里不模拟——观测无效时直接记为 None。

用法：
  python tools/replay_track.py                         # 跑 data/ 下全部 pgm
  python tools/replay_track.py --img <one.pgm> --plot  # 单帧出对比图
"""

import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np

# ============================ 常量：与 code/track.h 一一对应 ============================
TRACK_W = 188
TRACK_H = 120
ROI_TOP = 0
MID_STEP = 6
UNIFORM_NUM = 20
LOOKAHEAD_ROW = 60
LOOKAHEAD_MIN = 25
LOOKAHEAD_MAX = 95
MIN_WIDTH = 25
MAX_WIDTH = 150
MAX_RUNS = 8
BREAK_TOL = 30
SLOPE_LIMIT = 3
LOST_ROWS = 5
THR_MIN = 50
THR_MAX = 235
THR_MANUAL = 0
DARK_LEVEL = 120
OVER_MEAN = 225
OVER_THR = 230
OVER_DARK_PCT = 2
WHITEOUT_ROW_PCT = 95
CONTROL_BAND_HALF = 2
CONTROL_MIN_ROWS = 2

# 中线来源（与 track.h 的 track_mid_src_enum 一致）
MID_INVALID = 0
MID_BOTH = 1
MID_SINGLE = 2
MID_EXTRAPOLATED = 3
MID_WHITEOUT = 4

EDGE_INVALID = 0
EDGE_MEASURED = 1
EDGE_CLIPPED = 2
EDGE_EXTRAPOLATED = 3

SRC_NAME = {0: "INVALID", 1: "BOTH", 2: "SINGLE", 3: "EXTRA", 4: "WHITEOUT"}
EDGE_NAME = {0: "INV", 1: "MEAS", 2: "CLIP", 3: "EXTR"}


def c_div(a, b):
    """C 语言整数除法：向零截断（Python 的 // 是向下取整）。"""
    if b == 0:
        return 0
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b >= 0) else -q


def read_pgm(path):
    """读 P5 灰度图；不是 P5 或尺寸不对就返回 None。"""
    with open(path, "rb") as f:
        data = f.read()
    m = re.match(rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s", data)
    if not m:
        return None
    w, h, mx = int(m.group(1)), int(m.group(2)), int(m.group(3))
    dtype = np.uint16 if mx > 255 else np.uint8
    need = w * h * (2 if mx > 255 else 1)
    buf = data[m.end():m.end() + need]
    if len(buf) < need:
        return None
    img = np.frombuffer(buf, dtype=dtype)[: w * h].reshape(h, w)
    return img.astype(np.uint8)


def otsu(img):
    """复刻 track_otsu()：返回 (threshold, mean, dark_pct)。"""
    hist = np.bincount(img.ravel(), minlength=256).astype(np.int64)
    total = int(hist.sum())
    if total <= 0:
        return THR_MIN, 0, 0
    t_arr = np.arange(256, dtype=np.float64)
    ssum = float((t_arr * hist).sum())
    mean = int(ssum / total + 0.5)
    dark = int(hist[:DARK_LEVEL].sum())
    dark_pct = int(dark * 100 // total)

    best = -1.0
    best_thr = 100
    w_b = 0.0
    sum_b = 0.0
    for t in range(256):
        w_b += float(hist[t])
        if w_b <= 0.0:
            continue
        w_f = float(total) - w_b
        if w_f <= 0.0:
            break
        sum_b += float(t) * float(hist[t])
        m_b = sum_b / w_b
        m_f = (ssum - sum_b) / w_f
        between = w_b * w_f * (m_b - m_f) * (m_b - m_f)
        if between > best:
            best = between
            best_thr = t

    best_thr = max(THR_MIN, min(THR_MAX, best_thr))
    return best_thr, mean, dark_pct


def row_runs(row, thr):
    """复刻 track_row_runs()：返回 [(st, en), ...]，最多 MAX_RUNS 段。"""
    white = row >= thr
    d = np.diff(np.concatenate(([0], white.astype(np.int8), [0])))
    st = np.where(d == 1)[0]
    en = np.where(d == -1)[0] - 1
    out = list(zip(st.tolist(), en.tolist()))
    return out[:MAX_RUNS]


def row_white_pct(row, thr):
    return int((row >= thr).sum() * 100 // TRACK_W)


class TrackFrame:
    """一帧的全部中间量。字段名与 track.c 的全局变量对应。"""

    def __init__(self):
        self.threshold = 0
        self.mean = 0
        self.dark_pct = 0
        self.overexposed = 0
        self.left = [0] * TRACK_H
        self.right = [TRACK_W - 1] * TRACK_H
        self.mid = [TRACK_W // 2] * TRACK_H
        self.mid_fixed = [TRACK_W // 2] * TRACK_H
        self.half_width = [TRACK_W // 2] * TRACK_H
        self.edge_valid = [0] * TRACK_H
        self.left_src = [EDGE_INVALID] * TRACK_H
        self.right_src = [EDGE_INVALID] * TRACK_H
        self.mid_src = [MID_INVALID] * TRACK_H
        self.w_est = 0
        # 观测层结果
        self.lookahead_row = LOOKAHEAD_ROW
        self.control_valid = 0
        self.measured_rows = 0
        self.whiteout_rows = 0
        self.dev = None
        self.trend = None
        self.norm = None
        self.la_src = MID_INVALID


def mid_observed(fr, y):
    return (fr.edge_valid[y] != 0) and fr.mid_src[y] in (MID_BOTH, MID_SINGLE)


# ============================ 逐帧处理链 ============================
def do_edges(fr, img, thr):
    """复刻 track_edges()：由近及远逐行跟踪。"""
    have_prev = False
    prev_l, prev_r = 0, TRACK_W - 1
    prev_mid = TRACK_W // 2
    slope_l = slope_r = 0
    last_y = 0

    for y in range(TRACK_H - 1, ROI_TOP - 1, -1):
        row = img[y]
        runs = row_runs(row, thr)
        found = False
        pick = 0

        if runs:
            if not have_prev:
                for i, (a, b) in enumerate(runs):
                    if a <= TRACK_W // 2 <= b:
                        pick, found = i, True
                        break
                if not found:
                    widest = 0
                    for i, (a, b) in enumerate(runs):
                        if (b - a) >= widest:
                            widest, pick, found = b - a, i, True
            else:
                best_ov = -1000
                for i, (a, b) in enumerate(runs):
                    if a <= prev_mid <= b:
                        pick, found = i, True
                        break
                if not found:
                    for i, (a, b) in enumerate(runs):
                        ov = min(b, prev_r) - max(a, prev_l)
                        if ov > best_ov:
                            best_ov, pick = ov, i
                    if best_ov >= -BREAK_TOL:
                        found = True

        whiteout_row = False
        if found:
            l, r = runs[pick]
            if l <= 1 and r >= TRACK_W - 2 and row_white_pct(row, thr) >= WHITEOUT_ROW_PCT:
                found = False
                whiteout_row = True

        if found:
            l, r = runs[pick]
            left_clipped = l <= 1
            right_clipped = r >= TRACK_W - 2

            if (not have_prev) or (last_y <= y):
                slope_l = slope_r = 0
            else:
                dy = last_y - y
                dl = c_div(l - prev_l, dy)
                dr = c_div(r - prev_r, dy)
                slope_l = max(-SLOPE_LIMIT, min(SLOPE_LIMIT, dl))
                slope_r = max(-SLOPE_LIMIT, min(SLOPE_LIMIT, dr))

            prev_l, prev_r = l, r
            prev_mid = (l + r) // 2
            last_y = y
            have_prev = True

            fr.left[y] = prev_l
            fr.right[y] = prev_r
            fr.mid[y] = (prev_l + prev_r) // 2
            fr.left_src[y] = EDGE_CLIPPED if left_clipped else EDGE_MEASURED
            fr.right_src[y] = EDGE_CLIPPED if right_clipped else EDGE_MEASURED
            fr.mid_src[y] = MID_SINGLE if (left_clipped or right_clipped) else MID_BOTH
            fr.edge_valid[y] = 1
        else:
            if not have_prev:
                fr.left[y], fr.right[y] = 0, TRACK_W - 1
                fr.mid[y] = TRACK_W // 2
                fr.mid_src[y] = MID_WHITEOUT if whiteout_row else MID_INVALID
                fr.left_src[y] = fr.right_src[y] = EDGE_INVALID
                continue

            dy = last_y - y
            el = prev_l + slope_l * dy
            er = prev_r + slope_r * dy
            el = max(0, min(TRACK_W - 2, el))
            er = max(1, min(TRACK_W - 1, er))
            if el >= er:
                el, er = prev_l, prev_r
            fr.left[y], fr.right[y] = el, er
            fr.mid[y] = (el + er) // 2
            fr.left_src[y] = fr.right_src[y] = EDGE_EXTRAPOLATED
            fr.mid_src[y] = MID_WHITEOUT if whiteout_row else MID_EXTRAPOLATED
            fr.edge_valid[y] = 0
            prev_mid = fr.mid[y]


def calc_w_est(fr, max_width=MAX_WIDTH):
    """复刻 track_complete() 第一趟：只看双边实测行的最大宽度。"""
    w_est = 0
    for y in range(TRACK_H - 1, ROI_TOP - 1, -1):
        if fr.mid_src[y] == MID_BOTH:
            w = fr.right[y] - fr.left[y]
            if MIN_WIDTH <= w <= max_width and w > w_est:
                w_est = w
    if w_est == 0:
        w_est = TRACK_W // 2
    return w_est


def do_complete(fr):
    """复刻 track_complete() 第二趟：用 w_est 补单边。"""
    fr.w_est = calc_w_est(fr)
    hw = fr.w_est >> 1
    for y in range(TRACK_H - 1, ROI_TOP - 1, -1):
        fr.half_width[y] = hw
        l, r = fr.left[y], fr.right[y]
        if fr.mid_src[y] in (MID_WHITEOUT, MID_EXTRAPOLATED):
            fr.mid_fixed[y] = fr.mid[y]
        elif fr.left_src[y] == EDGE_CLIPPED and fr.right_src[y] == EDGE_MEASURED:
            m = r - hw
            fr.mid_fixed[y] = 0 if m < 0 else m
            fr.mid_src[y] = MID_SINGLE
        elif fr.right_src[y] == EDGE_CLIPPED and fr.left_src[y] == EDGE_MEASURED:
            m = l + hw
            fr.mid_fixed[y] = (TRACK_W - 1) if m > TRACK_W - 1 else m
            fr.mid_src[y] = MID_SINGLE
        else:
            fr.mid_fixed[y] = fr.mid[y]


def do_limit_slew(fr):
    for y in range(TRACK_H - 2, ROI_TOP - 1, -1):
        cur = fr.mid_fixed[y]
        below = fr.mid_fixed[y + 1]
        delta = cur - below
        if delta > MID_STEP:
            cur = below + MID_STEP
        elif delta < -MID_STEP:
            cur = below - MID_STEP
        fr.mid_fixed[y] = max(0, min(TRACK_W - 1, cur))


def do_smooth_mid(fr):
    buf = list(fr.mid_fixed)
    for y in range(ROI_TOP + 1, TRACK_H - 1):
        a, b, c = buf[y - 1], buf[y], buf[y + 1]
        if (a <= b <= c) or (c <= b <= a):
            m = b
        elif (b <= a <= c) or (c <= a <= b):
            m = a
        else:
            m = c
        fr.mid_fixed[y] = m


def count_lost(fr):
    la = max(ROI_TOP, min(TRACK_H - 1, fr.lookahead_row))
    valid_rows = white_rows = white_run = white_max = 0
    for y in range(LOOKAHEAD_MIN, TRACK_H):
        if mid_observed(fr, y):
            valid_rows += 1
        if fr.mid_src[y] == MID_WHITEOUT:
            white_rows += 1
            white_run += 1
            white_max = max(white_max, white_run)
        else:
            white_run = 0
    far_rows = sum(1 for y in range(la - CONTROL_BAND_HALF, la + CONTROL_BAND_HALF + 1)
                   if ROI_TOP <= y < TRACK_H and mid_observed(fr, y))
    near = min(TRACK_H - 1, la + 25)
    near_rows = sum(1 for y in range(near - CONTROL_BAND_HALF, near + CONTROL_BAND_HALF + 1)
                    if ROI_TOP <= y < TRACK_H and mid_observed(fr, y))
    fr.measured_rows = valid_rows
    fr.whiteout_rows = white_rows
    fr.control_valid = int(valid_rows >= LOST_ROWS and far_rows >= CONTROL_MIN_ROWS
                           and near_rows >= CONTROL_MIN_ROWS and not fr.overexposed)


def sample_mid(fr, center):
    """复刻 track_sample_mid()：返回 (mid, half_width, src) 或 None。"""
    for d in range(0, CONTROL_BAND_HALF + 1):
        for y in ((center + d, center - d) if d else (center,)):
            if ROI_TOP <= y < TRACK_H and mid_observed(fr, y):
                return fr.mid_fixed[y], fr.half_width[y], fr.mid_src[y]
    return None


def do_deviation(fr):
    la = max(ROI_TOP, min(TRACK_H - 1, fr.lookahead_row))
    near = min(TRACK_H - 1, la + 25)
    if not fr.control_valid:
        return
    far = sample_mid(fr, la)
    if far is None:
        return
    far_mid, hw, src = far
    near_s = sample_mid(fr, near)
    if near_s is None:
        return
    near_mid = near_s[0]
    dev = far_mid - TRACK_W // 2
    trend = far_mid - near_mid
    hw = max(1, hw)
    norm = int(dev * 100 / hw)
    fr.dev = dev
    fr.trend = trend
    fr.norm = max(-100, min(100, norm))
    fr.la_src = src


def run_old(img, lookahead=LOOKAHEAD_ROW):
    """完整跑一帧 v5.4.2 逻辑，返回 TrackFrame。"""
    fr = TrackFrame()
    fr.lookahead_row = lookahead
    thr, mean, dark = otsu(img)
    fr.threshold, fr.mean, fr.dark_pct = thr, mean, dark
    if THR_MANUAL:
        fr.threshold = THR_MANUAL
    fr.overexposed = int(mean >= OVER_MEAN and fr.threshold >= OVER_THR and dark < OVER_DARK_PCT)
    do_edges(fr, img, fr.threshold)
    do_complete(fr)
    do_limit_slew(fr)
    do_smooth_mid(fr)
    count_lost(fr)
    do_deviation(fr)
    return fr


# ============================ 仿射宽度模型 ============================
def fit_affine(fr, thresh_resid=4, rel_resid=0.20, min_pts=8):
    """
    在双边实测且未贴边的行上拟合 w(y) = a*y + b。

    先用 Theil-Sen（成对斜率中位数）抗离群，再用最小二乘精修，
    最后按残差剔掉污染行重拟合。返回 dict 或 None。
    """
    pts = []
    for y in range(TRACK_H):
        if fr.mid_src[y] != MID_BOTH:
            continue
        if fr.left_src[y] != EDGE_MEASURED or fr.right_src[y] != EDGE_MEASURED:
            continue
        w = fr.right[y] - fr.left[y]
        if 10 <= w <= TRACK_W - 2:
            pts.append((float(y), float(w)))
    if len(pts) < min_pts:
        return None

    ys = np.array([p[0] for p in pts])
    ws = np.array([p[1] for p in pts])

    # Theil-Sen: 只用行距 >= 20 的点对，抑制相邻行噪声
    slopes = []
    for i in range(len(ys)):
        for j in range(i + 1, len(ys)):
            dy = ys[j] - ys[i]
            if abs(dy) >= 20:
                slopes.append((ws[j] - ws[i]) / dy)
    if not slopes:
        return None
    a = float(np.median(slopes))
    b = float(np.median(ws - a * ys))

    keep = np.ones(len(ys), dtype=bool)
    for _ in range(3):
        resid = np.abs(ws - (a * ys + b))
        tol = np.maximum(thresh_resid, rel_resid * ws)
        new_keep = resid <= tol
        if new_keep.sum() < min_pts or np.array_equal(new_keep, keep):
            keep = new_keep if new_keep.sum() >= min_pts else keep
            break
        keep = new_keep
        A = np.vstack([ys[keep], np.ones(keep.sum())]).T
        (a, b), *_ = np.linalg.lstsq(A, ws[keep], rcond=None)
        a, b = float(a), float(b)

    pred = a * ys[keep] + b
    ss_res = float(((ws[keep] - pred) ** 2).sum())
    ss_tot = float(((ws[keep] - ws[keep].mean()) ** 2).sum())
    return {
        "a": a,
        "b": b,
        "n": int(keep.sum()),
        "r2": (1.0 - ss_res / ss_tot) if ss_tot > 1e-9 else 0.0,
        "v_vp": (-b / a) if abs(a) > 1e-9 else float("nan"),
        "y_range": (float(ys[keep].min()), float(ys[keep].max())),
    }


def affine_width(fit, y):
    """w(y) = a*y + b，下限 2 px。"""
    return max(2.0, fit["a"] * y + fit["b"])


# ============================ e_single 实验 ============================

def make_lost_variant(fr, side, rows):
    """
    构造"遗失一侧"的帧：把这些行的 side 边标成 CLIPPED，并重算 mid_src。
    side: 'left' / 'right'；rows: 可迭代行号
    """
    import copy
    v = copy.deepcopy(fr)
    for y in rows:
        if side == "left" and v.left_src[y] == EDGE_MEASURED:
            v.left_src[y] = EDGE_CLIPPED
            v.mid_src[y] = MID_SINGLE
        elif side == "right" and v.right_src[y] == EDGE_MEASURED:
            v.right_src[y] = EDGE_CLIPPED
            v.mid_src[y] = MID_SINGLE
    return v


def w_of(y, a, v_vp):
    """仿射宽度模型：w(y) = a*(y - v_vp)，下限 2 px。"""
    return max(2.0, a * (y - v_vp))


def mid_split(fr, y, side, a, v_vp):
    """用仿射模型补出的中线。"""
    w = w_of(y, a, v_vp)
    if side == "left":
        return fr.right[y] - w / 2.0
    return fr.left[y] + w / 2.0


def e_single_records(fr, la):
    """
    在双边实测行上记录：真值、v5.4.2 两种场景下的补线结果。
      kind='all' : 整帧丢一侧 -> w_est 退化（复现 telemetry 里 38% 的 94 兜底）
      kind='la'  : 只在 LA 带丢一侧 -> w_est 正常（复现 62%）
    """
    rows = [y for y in range(TRACK_H) if fr.mid_src[y] == MID_BOTH]
    out = []
    for side in ("left", "right"):
        v_all = make_lost_variant(fr, side, rows)
        do_complete(v_all)
        v_la = make_lost_variant(fr, side, [y for y in rows if abs(y - la) <= CONTROL_BAND_HALF])
        do_complete(v_la)
        for y in rows:
            truth = (fr.left[y] + fr.right[y]) / 2.0
            out.append((y, side, "all", truth, v_all.mid_fixed[y]))
            if abs(y - la) <= CONTROL_BAND_HALF:
                out.append((y, side, "la", truth, v_la.mid_fixed[y]))
    return out



def _stats(pairs):
    eo = np.array([p[0] for p in pairs])
    en = np.array([p[1] for p in pairs])
    return {"n": len(pairs),
            "old_med": float(np.median(eo)), "old_p90": float(np.percentile(eo, 90)),
            "new_med": float(np.median(en)), "new_p90": float(np.percentile(en, 90)),
            "new_max": float(en.max())}


def eval_mode(records, frames, pick):
    """
    records: [(frame_key, y, side, kind, truth, m_old)]
    frames:  {frame_key: {"fr":.., "a":.., "v":.., "r2":.., "group":..}}
    pick:    函数 (key, info) -> (a, v_vp) 或 None（跳过）
    返回 {"all"|"la": stats}
    """
    buckets = {"all": [], "la": []}
    for key, y, side, kind, truth, m_old in records:
        info = frames[key]
        av = pick(key, info)
        if av is None:
            continue
        a, v_vp = av
        fr = info["fr"]
        buckets[kind].append((abs(m_old - truth), abs(mid_split(fr, y, side, a, v_vp) - truth)))
    return {k: _stats(v) for k, v in buckets.items() if v}


def band_table(records, frames, pick):
    bands = {}
    for key, y, side, kind, truth, m_old in records:
        if kind != "all":
            continue
        av = pick(key, frames[key])
        if av is None:
            continue
        a, v_vp = av
        bands.setdefault(y // 20, []).append(
            (abs(m_old - truth), abs(mid_split(frames[key]["fr"], y, side, a, v_vp) - truth)))
    return [{"band": f"{b * 20:3d}-{b * 20 + 19:3d}", **_stats(v)} for b, v in sorted(bands.items())]


# ============================ 绘图 ============================
def plot_overlay(img, fr, a, v_vp, path, la=LOOKAHEAD_ROW, side="left"):
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return False

    rows = [y for y in range(TRACK_H) if fr.mid_src[y] == MID_BOTH]
    v_all = make_lost_variant(fr, side, rows)
    do_complete(v_all)

    base = np.stack([img] * 3, axis=-1).astype(np.uint8)
    canvas = np.concatenate([base, base], axis=1)
    S = 3
    im = Image.fromarray(canvas).resize((TRACK_W * 2 * S, TRACK_H * S), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    x0 = TRACK_W * S

    for y in rows:
        l, r = fr.left[y], fr.right[y]
        truth = (l + r) // 2
        for off, col in ((0, None), (x0, None)):
            pass
        dr.point((l * S, y * S), fill=(0, 255, 0))
        dr.point((r * S, y * S), fill=(0, 160, 255))
        dr.point((x0 + l * S, y * S), fill=(0, 255, 0))
        dr.point((x0 + r * S, y * S), fill=(0, 160, 255))
        dr.point((x0 + truth * S, y * S), fill=(255, 255, 255))
        dr.point((x0 + v_all.mid_fixed[y] * S, y * S), fill=(255, 60, 60))
        dr.point((x0 + int(round(mid_split(fr, y, side, a, v_vp))) * S, y * S), fill=(255, 220, 0))

    y = la * S
    dr.line([(0, y), (TRACK_W * 2 * S, y)], fill=(90, 90, 90))

    os.makedirs(os.path.dirname(path), exist_ok=True)
    im.save(path)
    return True


def find_frames(root):
    return sorted(glob.glob(os.path.join(root, "**", "*.pgm"), recursive=True))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(os.path.dirname(__file__), "..", "data"))
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "out"))
    ap.add_argument("--img", default=None)
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--lookahead", type=int, default=LOOKAHEAD_ROW)
    ap.add_argument("--sens", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    if args.img:
        img = read_pgm(args.img)
        fr = run_old(img, args.lookahead)
        fit = fit_affine(fr)
        print(f"{args.img}")
        print(f"  thr={fr.threshold} mean={fr.mean} dark={fr.dark_pct} overexp={fr.overexposed}")
        print(f"  dev={fr.dev} trend={fr.trend} w_est={fr.w_est} la_src={SRC_NAME[fr.la_src]} "
              f"both={sum(1 for y in range(TRACK_H) if fr.mid_src[y] == MID_BOTH)}")
        if fit:
            print(f"  fit: a={fit['a']:.3f} v_vp={fit['v_vp']:.1f} R2={fit['r2']:.3f} n={fit['n']}")
        if args.plot and fit:
            p = os.path.join(args.out, "overlay_" + os.path.splitext(os.path.basename(args.img))[0] + ".png")
            plot_overlay(img, fr, fit["a"], fit["v_vp"], p, args.lookahead)
            print("  plot ->", p)
        return

    files = find_frames(args.data)
    print(f"找到 {len(files)} 帧 pgm")

    per_frame, frames, records = [], {}, []
    for path in files:
        img = read_pgm(path)
        if img is None or img.shape != (TRACK_H, TRACK_W):
            continue
        fr = run_old(img, args.lookahead)
        fit = fit_affine(fr)
        key = os.path.relpath(path, args.data)
        group = os.path.basename(os.path.dirname(path))
        n_both = sum(1 for y in range(TRACK_H) if fr.mid_src[y] == MID_BOTH)
        per_frame.append({
            "frame": key, "thr": fr.threshold, "mean": fr.mean,
            "dev": "" if fr.dev is None else fr.dev,
            "trend": "" if fr.trend is None else fr.trend,
            "w_est": fr.w_est, "la_src": SRC_NAME[fr.la_src],
            "n_both": n_both,
            "n_single": sum(1 for y in range(TRACK_H) if fr.mid_src[y] == MID_SINGLE),
            "fit_a": "" if not fit else round(fit["a"], 3),
            "fit_vvp": "" if not fit else round(fit["v_vp"], 1),
            "fit_r2": "" if not fit else round(fit["r2"], 3),
            "fit_n": "" if not fit else fit["n"],
        })
        if fit and n_both >= 12:
            frames[key] = {"fr": fr, "a": fit["a"], "v": fit["v_vp"],
                           "r2": fit["r2"], "group": group}
            records.extend([(key,) + r for r in e_single_records(fr, args.lookahead)])
            if args.plot and n_both >= 35 and fit["r2"] >= 0.9:
                p = os.path.join(args.out, "overlay_" + os.path.splitext(key.replace(os.sep, "_"))[0] + ".png")
                plot_overlay(img, fr, fit["a"], fit["v_vp"], p, args.lookahead)

    with open(os.path.join(args.out, "replay_per_frame.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(per_frame[0].keys()))
        w.writeheader()
        w.writerows(per_frame)

    # ---- 先验：同目录内留一法（模拟"一次上车标定一次 a"）----
    by_group = {}
    for k, v in frames.items():
        by_group.setdefault(v["group"], []).append(k)

    # v_vp 固定为正交常量（只由俯角决定），只用中位数逐帧估 a —— 这是固件里真正能落地的形式
    v_const = float(np.median([v["v"] for v in frames.values() if v["r2"] >= 0.9])) \
        if any(v["r2"] >= 0.9 for v in frames.values()) else -30.0
    for k, info in frames.items():
        ratios = []
        for y in range(TRACK_H):
            if info["fr"].mid_src[y] != MID_BOTH:
                continue
            w = info["fr"].right[y] - info["fr"].left[y]
            if 10 <= w <= TRACK_W - 2 and (y - v_const) >= 20:
                ratios.append(w / (y - v_const))
        info["a_fixed"] = float(np.median(ratios)) if ratios else None
        info["r_vp"] = v_const

    def loo_prior(key):
        others = [frames[o]["a"] for o in by_group[frames[key]["group"]] if o != key]
        if not others:
            return None
        a = float(np.median(others))
        v = float(np.median([frames[o]["v"] for o in by_group[frames[key]["group"]] if o != key]))
        return a, v

    all_ok = [v["a"] for v in frames.values() if v["r2"] >= 0.9 and 0.3 < v["a"] < 4.0]
    a_g = float(np.median(all_ok)) if all_ok else 1.6
    v_g = float(np.median([v["v"] for v in frames.values() if v["r2"] >= 0.9])) if all_ok else -30.0

    def pick_self(key, info):
        return info["a"], info["v"]

    def pick_loo(key, info):
        return loo_prior(key) or (a_g, v_g)

    def pick_global(key, info):
        return a_g, v_g

    def pick_self_gated(key, info):
        return (info["a"], info["v"]) if info["r2"] >= 0.9 else (a_g, v_g)

    def pick_vp_fixed(key, info):
        if info.get("a_fixed") is None:
            return None
        return info["a_fixed"], info["r_vp"]

    def mk_scale(s):
        return lambda key, info: (info["a"] * s, info["v"])

    modes = [
        ("self fit（oracle）", pick_self),
        ("v_vp 固定 + 逐帧中位估 a", pick_vp_fixed),
        ("同场景留一先验", pick_loo),
        ("self fit（R2<0.9 回退先验）", pick_self_gated),
        ("全局先验 a=%.2f v=%.1f" % (a_g, v_g), pick_global),
        ("a×0.9", mk_scale(0.9)),
        ("a×1.1", mk_scale(1.1)),
        ("a×0.8", mk_scale(0.8)),
        ("a×1.2", mk_scale(1.2)),
    ]

    lines = ["# v5.4.2 视觉流水线回放 + 宽度模型对比", "",
             f"- 可用帧 {len(per_frame)}，其中双边行 ≥12、可拟合 {len(frames)} 帧",
             f"- 前瞻行 {args.lookahead}；e_single 样本 {len(records)}",
             f"- 全局先验 a={a_g:.3f} v_vp={v_g:.1f}", "",
             "## 1. 逐帧结果", "",
             "| 帧 | thr | dev | trend | w_est | la_src | 双边 | 单边 | a | v_vp | R² |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in per_frame:
        lines.append(f"| {os.path.basename(r['frame'])} | {r['thr']} | {r['dev']} | {r['trend']} | "
                     f"{r['w_est']} | {r['la_src']} | {r['n_both']} | {r['n_single']} | "
                     f"{r['fit_a']} | {r['fit_vvp']} | {r['fit_r2']} |")

    lines += ["", "## 2. e_single：单边补线误差（px，相对双边真值）", "",
              "| 模型 | 场景 | n | old 中位 | old p90 | new 中位 | new p90 | new max |",
              "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    rows_out = []
    for name, pick in modes:
        if name.startswith("a×0.8") or name.startswith("a×1.2"):
            if not args.sens:
                continue
        st = eval_mode(records, frames, pick)
        for kind in ("all", "la"):
            if kind not in st:
                continue
            s = st[kind]
            scen = "整帧丢一侧" if kind == "all" else "仅LA带丢一侧"
            lines.append(f"| {name} | {scen} | {s['n']} | {s['old_med']:.1f} | {s['old_p90']:.1f} | "
                         f"{s['new_med']:.1f} | {s['new_p90']:.1f} | {s['new_max']:.1f} |")
            rows_out.append((name, scen, s))

    lines += ["", "## 3. 误差随行号分布（整帧丢一侧，oracle 拟合）", "",
              "| 行带 | n | old 中位 | new 中位 | new p90 |", "| --- | --- | --- | --- | --- |"]
    for b in band_table(records, frames, pick_self):
        lines.append(f"| {b['band']} | {b['n']} | {b['old_med']:.1f} | {b['new_med']:.1f} | {b['new_p90']:.1f} |")

    # ---- 按场景分组（同一套安装/同一条赛道内 a 才可迁移）----
    lines += ["", "## 4. 按场景分组（整帧丢一侧，v_vp 固定 + 逐帧估 a）", "",
              "| 场景 | 帧数 | a 范围 | old 中位 | new 中位 | old p90 | new p90 |",
              "| --- | --- | --- | --- | --- | --- | --- |"]
    groups = {}
    for key, y, side, kind, truth, m_old in records:
        if kind != "all":
            continue
        info = frames[key]
        if info.get("a_fixed") is None:
            continue
        groups.setdefault(info["group"], []).append(
            (abs(m_old - truth), abs(mid_split(info["fr"], y, side, info["a_fixed"], info["r_vp"]) - truth)))
    for g, vals in sorted(groups.items()):
        a_vals = [info["a"] for key, info in frames.items() if info["group"] == g]
        s = _stats(vals)
        lines.append(f"| {g} | {len([k for k, i in frames.items() if i['group'] == g])} | "
                     f"{min(a_vals):.2f}~{max(a_vals):.2f} | {s['old_med']:.1f} | {s['new_med']:.1f} | "
                     f"{s['old_p90']:.1f} | {s['new_p90']:.1f} |")

    md_path = os.path.join(args.out, "replay_summary.md")
    with open(md_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")

    print(f"\nCSV -> {os.path.join(args.out, 'replay_per_frame.csv')}\nMD  -> {md_path}")
    print(f"\n{'模型':30s} {'场景':14s} {'n':>5s} {'old中位':>8s} {'old p90':>8s} {'new中位':>8s} {'new p90':>8s}")
    for name, scen, s in rows_out:
        print(f"{name:30s} {scen:14s} {s['n']:5d} {s['old_med']:8.1f} {s['old_p90']:8.1f} "
              f"{s['new_med']:8.1f} {s['new_p90']:8.1f}")


if __name__ == "__main__":
    main()
