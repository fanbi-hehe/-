#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sim_width_model.py —— 把 track.c 里新写的宽度模型（含状态机）逐帧跑一遍，验证它能否达到离线分析给出的精度。

它对照的是 code/track.c 里的：
    track_width_model()  +  track_complete() 的 w(y) 计算
整数运算、截断方向、确认/棘轮/低通阈值都与 C 一致。

用法：python tools/sim_width_model.py
"""

import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_track as R  # noqa: E402

# ---- 与 code/track.h 完全一致 ----
A_DEFAULT = 1700
A_ABS_MIN = 300
A_ABS_MAX = 4000
RATCHET_LO = 50
RATCHET_HI = 200
LP_DEN = 8
CONFIRM = 3
V_VP = -30
SPAN_MIN = 20
ROW_MIN = 10
FIT_MIN_ROWS = 10
FIT_MIN_PCT = 80
W_MIN_PX = 3
# V5.4.4: 开口帧不学 a（与 track.h 的 TRACK_W_SKIP_OPEN_ROWS / track.c 的闸门一致）
SKIP_OPEN_ROWS = 8
OPEN_ROW_LO, OPEN_ROW_HI, OPEN_NEAR_ROW, OPEN_WIDE_PCT = 15, 64, 40, 125


def open_rows_of(fr, a_milli):
    """V5.4.4 track_geometry_scan()，只取 rows 一项（闸门只需要它）。"""
    rows = 0
    for y in range(OPEN_ROW_HI, OPEN_ROW_LO - 1, -1):
        mw = a_milli * (y - V_VP) // 1000
        if fr.mid_src[y] == R.MID_WHITEOUT:
            rows += 1
        elif fr.edge_valid[y] and mw > 0:
            span = fr.right[y] - fr.left[y]
            if min(250, span * 100 // mw) >= OPEN_WIDE_PCT:
                rows += 1
    return rows


class WidthModel:
    """v5.4.3 track_width_model() 的等价实现。"""

    def __init__(self):
        self.a = A_DEFAULT
        self.valid = 0
        self.pending = 0
        self.hits = 0
        self.fit = 0

    def update(self, fr):
        self.fit = 0
        ratios = []
        rows = []
        for y in range(R.TRACK_H):
            if fr.mid_src[y] != R.MID_BOTH:
                continue
            if fr.left_src[y] != R.EDGE_MEASURED or fr.right_src[y] != R.EDGE_MEASURED:
                continue
            w = fr.right[y] - fr.left[y]
            span = y - V_VP
            if w < ROW_MIN or w > R.TRACK_W - 2:
                continue
            if span < SPAN_MIN:
                continue
            ratios.append(w * 1000 // span)
            rows.append((y, w, span))

        self.fit = 0
        n = len(ratios)
        if n < FIT_MIN_ROWS:
            return

        a_fit = int(np.median(ratios))

        good = 0
        for y, w, span in rows:
            w_model = a_fit * span // 1000
            tol = max(4, w >> 3)
            if abs(w - w_model) <= tol:
                good += 1
        self.fit = good * 100 // n
        if self.fit < FIT_MIN_PCT:
            return

        # V5.4.4: 开口帧不学 a（w_fit 照常记）
        if open_rows_of(fr, self.a) >= SKIP_OPEN_ROWS:
            return

        if self.valid:
            if a_fit < self.a * RATCHET_LO // 100 or a_fit > self.a * RATCHET_HI // 100:
                return
            self.a = (self.a * (LP_DEN - 1) + a_fit) // LP_DEN
        elif A_ABS_MIN <= a_fit <= A_ABS_MAX:
            if self.hits > 0 and self.pending * 85 // 100 <= a_fit <= self.pending * 115 // 100:
                self.hits += 1
                self.pending = (self.pending * 3 + a_fit) // 4
            else:
                self.pending = a_fit
                self.hits = 1
            if self.hits >= CONFIRM:
                self.a = self.pending
                self.valid = 1
                self.hits = 0
        else:
            self.hits = 0

    def width(self, y):
        span = max(SPAN_MIN, y - V_VP)
        w = self.a * span // 1000
        return max(W_MIN_PX, min(R.TRACK_W - 2, w))


def e_single_new(fr, a_model, la):
    """用'固件实际会用的 a' 做一次单边补线误差统计。返回 [(kind, err_old, err_new)]"""
    rows = [y for y in range(R.TRACK_H) if fr.mid_src[y] == R.MID_BOTH]
    out = []
    for side in ("left", "right"):
        v_all = R.make_lost_variant(fr, side, rows)
        R.do_complete(v_all)
        for y in rows:
            truth = (fr.left[y] + fr.right[y]) / 2.0
            w = a_model.width(y)
            if side == "left":
                m_new = fr.right[y] - w / 2.0
            else:
                m_new = fr.left[y] + w / 2.0
            out.append(("all", abs(v_all.mid_fixed[y] - truth), abs(m_new - truth)))
    return out


def main():
    data = os.path.join(os.path.dirname(__file__), "..", "data")
    files = sorted(glob.glob(os.path.join(data, "**", "*.pgm"), recursive=True))

    groups = {}
    for p in files:
        groups.setdefault(os.path.dirname(p), []).append(p)

    all_err = []
    learned_err = []
    print(f"{'场景':22s} {'帧':>3s} {'首帧a':>7s} {'末帧a':>7s} {'valid':>5s} {'平均fit':>7s} {'old中位':>8s} {'new中位':>8s}")
    for g, paths in sorted(groups.items()):
        m = WidthModel()
        errs = []
        a_first = None
        fits = []
        for p in sorted(paths):
            img = R.read_pgm(p)
            if img is None or img.shape != (R.TRACK_H, R.TRACK_W):
                continue
            fr = R.run_old(img)
            m.update(fr)
            if a_first is None:
                a_first = m.a
            fits.append(m.fit)
            errs.extend(e_single_new(fr, m, R.LOOKAHEAD_ROW))
        if not errs:
            print(f"{os.path.basename(g):22s} {len(paths):3d}  -- 无可用帧 --")
            continue
        eo = np.array([e[1] for e in errs])
        en = np.array([e[2] for e in errs])
        print(f"{os.path.basename(g):22s} {len(paths):3d} {a_first:7d} {m.a:7d} {m.valid:5d} "
              f"{np.mean(fits):7.0f} {np.median(eo):8.1f} {np.median(en):8.1f}")
        all_err.extend(errs)
        if m.valid:                      # 闸门通过学习、a 已由实帧确定的场景
            learned_err.extend(errs)

    for label, errs in (("全部场景", all_err), ("仅闸门通过的场景", learned_err)):
        if not errs:
            continue
        eo = np.array([e[1] for e in errs])
        en = np.array([e[2] for e in errs])
        print(f"\n{label}: 样本 {len(eo)}")
        print(f"  old  中位 {np.median(eo):5.1f} px   p90 {np.percentile(eo, 90):5.1f} px")
        print(f"  new  中位 {np.median(en):5.1f} px   p90 {np.percentile(en, 90):5.1f} px")


if __name__ == "__main__":
    main()
