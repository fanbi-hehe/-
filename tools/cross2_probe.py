#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cross2_probe.py —— 十字检测器原型（先离线调阈值，再落 C）。

算法来自同平台开源实现（LiuSoso2007/TC264-ZongZuanFeng-Camera-Car 的十字）：
  自底向上扫边界 -> 连续稳定行 -> 左边界右跳 / 右边界左跳 -> 跳变上方一行无跳变
  -> 左右配对（行差小）-> 出候选。
本脚本在现有 pgm 帧上跑它，打印每帧“检出/未检出 + 候选行 + 拒绝原因”，
用来定参数，不碰固件。

用法：python tools/cross2_probe.py
"""
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_track as rt  # noqa: E402

# ---- 可调参数（与固件宏一一对应）----
SCAN_HI = 112          # 自底向上扫描起始行（近端）
SCAN_LO = 20           # 扫描结束行（远端）
STABLE_ROWS = 4        # 跳变前需要的连续稳定行数
STABLE_TOL = 1         # 稳定行允许的列差
JUMP_PX = 3            # 边界跳变最小列差
UPPER_QUIET = 1        # 跳变上方 1 行内不得有跳变
PAIR_ROW_DIFF = 8      # 左右候选最大行差
MIN_SPAN_PX = 120      # 候选处左右边界最小跨度（像素）
MIN_WIDTH_PCT = 105    # 或：跨度 ≥ 模型宽 × 该百分比

MODEL = {
    "20cm": (1.70, -30),
    "28cm": (1.39, -27),
}


def model_w(y, a, v_vp):
    return max(2.0, a * (y - v_vp))


def detect(fr, a, v_vp, verbose=False):
    """返回 (hit, info)。info 里带候选行/拒绝原因。"""
    left, right = fr.left, fr.right
    valid = lambda y: fr.edge_valid[y] == 1

    # 有效行按 y 降序（底->顶）
    ys = [y for y in range(SCAN_HI, SCAN_LO - 1, -1) if valid(y)]
    if len(ys) < STABLE_ROWS + 3:
        return False, {"why": "有效行太少 %d" % len(ys)}

    stable = 0
    left_c = right_c = None
    reason = []
    prev = None
    for y in ys:
        if prev is None:
            prev = y
            stable = 1
            continue
        dl = abs(left[y] - left[prev])
        dr = abs(right[y] - right[prev])
        if dl <= STABLE_TOL and dr <= STABLE_TOL:
            stable += 1
            prev = y
            continue
        # 有跳变：要求跳变前已稳定够行
        if stable < STABLE_ROWS:
            reason.append("y=%d 跳变但只稳定 %d 行" % (y, stable))
            stable = 0
            prev = y
            continue
        # 跳变上方一行必须安静（否则是噪声/斜线连续变化）
        up = y - 1
        quiet_up = (not valid(up)) or (
            abs(left[up] - left[y]) <= STABLE_TOL and abs(right[up] - right[y]) <= STABLE_TOL)
        if not quiet_up:
            reason.append("y=%d 上方也在跳" % y)
            stable = 0
            prev = y
            continue
        if left[y] - left[prev] >= JUMP_PX:
            left_c = y
        if right[prev] - right[y] >= JUMP_PX:
            right_c = y
        stable = 0
        prev = y
        if left_c is not None and right_c is not None:
            break

    if left_c is None and right_c is None:
        return False, {"why": "无跳变候选; " + "; ".join(reason[:3])}
    if left_c is None or right_c is None:
        return False, {"why": "只有单侧候选 L=%s R=%s" % (left_c, right_c)}
    if abs(left_c - right_c) > PAIR_ROW_DIFF:
        return False, {"why": "左右候选行差 %d" % abs(left_c - right_c)}

    y = min(left_c, right_c)
    span = right[y] - left[y]
    m = model_w(y, a, v_vp)
    ok_span = (span >= MIN_SPAN_PX) or (span >= m * MIN_WIDTH_PCT / 100.0)
    if not ok_span:
        return False, {"why": "y=%d 跨度 %d < 门槛(模型 %.0f)" % (y, span, m)}
    return True, {"row": y, "span": span, "model": round(m, 1),
                  "ratio": round(span / m, 2), "left_c": left_c, "right_c": right_c}


def groups():
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")
    return [
        ("十字", os.path.join(base, "20261128_环岛与十字", "十字", "*.pgm"), "20cm"),
        ("环岛", os.path.join(base, "20261128_环岛与十字", "环岛", "*.pgm"), "20cm"),
        ("白场", os.path.join(base, "20261127_白场七帧", "*.pgm"), "20cm"),
        ("标定靶", os.path.join(base, "20261128_20cm标定", "frames", "*.pgm"), "20cm"),
        ("标靶环", os.path.join(base, "20261128_20cm标定", "roundabout", "*.pgm"), "20cm"),
        ("28cm", os.path.join(base, "20261129_v544", "*", "*.pgm"), "28cm"),
    ]


def main():
    tot = hit = 0
    for label, pattern, rig in groups():
        a, v = MODEL[rig]
        print("\n== %s (%s) ==" % (label, rig))
        for path in sorted(glob.glob(pattern)):
            img = rt.read_pgm(path)
            thr = rt.otsu(img)[0]
            fr = rt.TrackFrame()
            rt.do_edges(fr, img, thr)
            ok, info = detect(fr, a, v)
            tot += 1
            hit += 1 if ok else 0
            tag = "HIT " if ok else "miss"
            print("  %s %-20s %s" % (tag, os.path.basename(path), info))
    print("\n总命中 %d / %d" % (hit, tot))


if __name__ == "__main__":
    main()
