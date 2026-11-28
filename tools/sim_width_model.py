#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sim_width_model.py —— 把 track.c 里新写的宽度模型（含状态机）逐帧跑一遍，验证它能否达到离线分析给出的精度。

它对照的是 code/track.c 里的：
    track_width_model()  +  track_complete() 的 w(y) 计算
整数运算、截断方向、确认/棘轮/低通阈值都与 C 一致。

用法：python tools/sim_width_model.py
"""

import argparse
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
TRACK_W_MODEL_MAX = 480        # track.h: TRACK_W_MODEL_MAX
# V5.4.4: 开口帧不学 a（与 track.h 的 TRACK_W_SKIP_OPEN_ROWS / track.c 的闸门一致）
SKIP_OPEN_ROWS = 8
OPEN_ROW_LO, OPEN_ROW_HI, OPEN_NEAR_ROW, OPEN_WIDE_PCT = 15, 64, 40, 125

# data/20261128_环岛与十字/README.md 明确写了这两帧不是环岛样本
#   (1410782: 亮度骤降到均值 137、结构完全不同; 1417259: 车已被移出/抬起)
# 它们各有 214 / 86 个"双边实测"行, 样本量大得能左右整组统计(仿射误差 50~58 px),
# 留着会把环岛那组的中位数/P90 结论带偏, 所以默认排除并单独说明。
SKIP_FRAMES = {"1410782", "1417259"}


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
        # V5.4.4: 上限只作存储守卫(与 track.h 的 TRACK_W_MODEL_MAX 一致), 不再是画面宽 TRACK_W-2。
        # 近处行的模型宽本来就该超过画面宽(y=95 约 213, y=119 约 253)。
        return max(W_MIN_PX, min(TRACK_W_MODEL_MAX, w))


def e_single_new(fr, a_milli, la):
    """用给定的 a*1000 做一次单边补线误差统计。返回 [(kind, err_old, err_new)]。

    只在"左右都实测且未贴边"的行上做: 这些行的真值 (left+right)/2 才成立。
    """
    rows = [y for y in range(R.TRACK_H) if fr.mid_src[y] == R.MID_BOTH]
    out = []
    for side in ("left", "right"):
        v_all = R.make_lost_variant(fr, side, rows)
        R.do_complete(v_all)
        for y in rows:
            truth = (fr.left[y] + fr.right[y]) / 2.0
            w = max(W_MIN_PX, min(TRACK_W_MODEL_MAX, a_milli * max(SPAN_MIN, y - V_VP) // 1000))
            if side == "left":
                m_new = fr.right[y] - w / 2.0
            else:
                m_new = fr.left[y] + w / 2.0
            out.append(("all", abs(v_all.mid_fixed[y] - truth), abs(m_new - truth)))
    return out


def stats(errs):
    eo = np.array([e[1] for e in errs])
    en = np.array([e[2] for e in errs])
    return (len(eo), np.median(eo), np.percentile(eo, 90),
            np.median(en), np.percentile(en, 90))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", type=int, default=1700,
                    help="各场景都先把这个 a 当已知(模拟'已标定'), 再另外跑一遍自学模式")
    args = ap.parse_args()

    data = os.path.join(os.path.dirname(__file__), "..", "data")
    files = sorted(glob.glob(os.path.join(data, "**", "*.pgm"), recursive=True))

    groups = {}
    for p in files:
        groups.setdefault(os.path.dirname(p), []).append(p)

    # 两栏一起报, 因为这是两个不同的问题:
    #   A. a 已知(标定过 / 上一帧保持) —— 仿射模型本身有多准, 对应 e_single 实验
    #   B. a 由状态机自学     —— 从没标定的车上, 固件实际会拿到什么
    # 以前只报 A, 会被误读成"固件已经能到 2.8 px"; 只报 B, 又会被误读成"模型没用"。
    print(f"{'场景':20s} {'帧':>3s} {'样本':>6s} | "
          f"{'a=' + str(args.a):>9s} {'new中位':>8s} {'newP90':>7s} | "
          f"{'末帧a':>6s} {'valid':>5s} {'new中位':>8s} {'newP90':>7s}")
    drive_errs_fixed = []
    drive_errs_learn = []
    for g, paths in sorted(groups.items()):
        fixed_errs = []
        learned_errs = []
        m = WidthModel()
        fits = []
        for p in sorted(paths):
            img = R.read_pgm(p)
            if img is None or img.shape != (R.TRACK_H, R.TRACK_W):
                continue
            if os.path.basename(p)[6:-4] in SKIP_FRAMES:
                continue                                   # 数据 README 已判定不是样本, 见文件头
            fr = R.run_old(img)
            fixed_errs.extend(e_single_new(fr, args.a, R.LOOKAHEAD_ROW))
            m.update(fr)
            fits.append(m.fit)
            learned_errs.extend(e_single_new(fr, m.a, R.LOOKAHEAD_ROW))
        name = os.path.basename(g)
        if not fixed_errs:
            print(f"{name:20s} {len(paths):3d}  -- 帧里没有双边实测行, 无法评估 --")
            continue
        n, om, op, fm, fp = stats(fixed_errs)
        _, _, _, lm, lp = stats(learned_errs)
        print(f"{name:20s} {len(paths):3d} {n:6d} | {om:9.1f} {fm:8.1f} {fp:7.1f} | "
              f"{m.a:6d} {m.valid:5d} {lm:8.1f} {lp:7.1f}")
        if name in ("十字", "环岛"):
            drive_errs_fixed.extend(fixed_errs)
            drive_errs_learn.extend(learned_errs)

    if drive_errs_fixed:
        n, om, op, fm, fp = stats(drive_errs_fixed)
        _, _, _, lm, lp = stats(drive_errs_learn)
        print(f"\n元素场景(十字+环岛, 已跳过 {','.join(sorted(SKIP_FRAMES))}) 样本 {n}")
        print(f"  a 已知 {args.a}:  old 中位 {om:5.1f}  仿射 中位 {fm:5.1f}  p90 {fp:5.1f}")
        print(f"  a 自学    :  old 中位 {om:5.1f}  仿射 中位 {lm:5.1f}  p90 {lp:5.1f}")
        print("  两行相同 = 这 36 帧里状态机从未确认 a, 固件实际一直在用默认 1700。")


if __name__ == "__main__":
    main()
