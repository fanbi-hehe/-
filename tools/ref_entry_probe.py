#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ref_entry_probe.py -- 把 LiuSoso2007(TC264) 参考实现的**环岛入口判据**换算到
我们的 188x120 原图上逐帧跑一遍，验证"参考算法在我们的录像上会不会在正确的位置触发"。

参考实现是 94x60（188x120 的 2x2 压缩），所以：
  行号 x2（扫描 7..40 -> 14..80，行 50 -> 100，丢线统计 10..35 -> 20..70，
          对侧贴边 15..30 -> 30..60）
  列阈值 x2（断点 1 -> 2 px，贴边 margin 3 -> 6 px，谷底 at_edge 4 -> 8 px）
  丢线行数阈值 x2（8 压缩行 -> 16 原图行）
断点计数（"跳变次数"）**不乘 2**：它是事件次数，不是长度；用 3。

输出：每帧 left_jump/right_jump/other_lost/home_lost/row100_edge，
      以及按参考判据算出的"左环候选 / 右环候选"。

用法：
  python tools/ref_entry_probe.py "data/xxx/clean_*.pgm" --fps 11
"""
import argparse
import glob
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_port as tp  # noqa: E402

W, H = 188, 120
MEASURED = tp.EDGE_MEASURED

# ---- 参考原值(94x60) -> 我们的 188x120 换算 ----
JUMP_THRESHOLD = 2          # 参考 RING_JUMP_THRESHOLD=1 -> x2
JUMP_SCAN_MIN_ROW = 14      # 7 -> x2
JUMP_SCAN_MAX_ROW = 80      # 40 -> x2
HOMESIDE_MIN_ROW = 20       # 10 -> x2
HOMESIDE_MAX_ROW = 70       # 35 -> x2
HOMESIDE_LOST_THRESH = 16   # 8 -> x2
JUMP_MIN_COUNT = 3          # 事件次数，不换算（参考值 3）
JUMP_OTHER_MAX = 1          # 参考 RING_JUMP_OTHER_MAX=1
EDGE_CHECK_MIN_ROW = 30     # 15 -> x2
EDGE_CHECK_MAX_ROW = 60     # 30 -> x2
EDGE_MARGIN = 6             # 3 -> x2
ROW50 = 100                 # 参考第 50 行 -> 100


def frame_of(path):
    m = re.findall(r"\d+", os.path.basename(path))
    return int(m[0]) if m else None


def jump_count(left_src, right_src, left, right, direction):
    """参考 Ring_Check_Border_Jump 的逐行移植。direction=1 左环(看左边线) / 2 右环。"""
    count = 0
    other_lost = 0
    prev_col = -1
    for row in range(JUMP_SCAN_MAX_ROW, JUMP_SCAN_MIN_ROW - 1, -1):
        src = left_src if direction == 1 else right_src
        oth = right_src if direction == 1 else left_src
        col = left if direction == 1 else right
        if src[row] != MEASURED:
            if prev_col >= 0 and src[row + 1] == MEASURED:
                curr = int(col[row + 1])
                if abs(curr - prev_col) > JUMP_THRESHOLD:
                    count += 1
                    if oth[row + 1] != MEASURED:
                        other_lost += 1
            prev_col = -1
            continue
        curr = int(col[row])
        if prev_col >= 0 and abs(curr - prev_col) > JUMP_THRESHOLD:
            count += 1
            if oth[row] != MEASURED:
                other_lost += 1
        prev_col = curr
    return count, other_lost


def edge_too_much(left_src, right_src, left, right, direction):
    """参考 Ring_OtherSide_Too_Much_Edge：对侧贴边/丢线行数 > 阈值。"""
    rows = 0
    for row in range(EDGE_CHECK_MIN_ROW, EDGE_CHECK_MAX_ROW + 1):
        if direction == 1:
            bad = (right_src[row] != MEASURED) or (int(right[row]) >= W - EDGE_MARGIN)
        else:
            bad = (left_src[row] != MEASURED) or (int(left[row]) <= EDGE_MARGIN)
        if bad:
            rows += 1
    return rows > 6


def home_lost(left_src, right_src, direction):
    src = left_src if direction == 1 else right_src
    return int(sum(1 for row in range(HOMESIDE_MIN_ROW, HOMESIDE_MAX_ROW + 1)
                   if src[row] != MEASURED))


def miss_lines(left_src, right_src):
    """近似 ImageStatus.Miss_Left/Right_lines：从底部往上的连续丢线行数。"""
    miss_l = miss_r = 0
    for row in range(H - 1, -1, -1):
        if left_src[row] != MEASURED:
            miss_l += 1
        else:
            break
    for row in range(H - 1, -1, -1):
        if right_src[row] != MEASURED:
            miss_r += 1
        else:
            break
    return miss_l, miss_r


def row50_edge(left_src, right_src, left, right, direction):
    if direction == 1:
        return (left_src[ROW50] != MEASURED) or (int(left[ROW50]) <= 8)
    return (right_src[ROW50] != MEASURED) or (int(right[ROW50]) >= W - 10)


def analyse(img, port):
    fr = port.process(img)
    out = dict(
        thr=fr.thr, mean=fr.mean, w_fit=fr.w_fit,
        path=fr.path_state, open_rows=fr.open_rows, open_white=fr.open_white,
        open_side=fr.open_side, la_src=fr.la_src, dev=fr.dev,
    )
    lj, lj_other = jump_count(fr.left_src, fr.right_src, fr.left, fr.right, 1)
    rj, rj_other = jump_count(fr.left_src, fr.right_src, fr.left, fr.right, 2)
    ml, mr = miss_lines(fr.left_src, fr.right_src)
    out.update(
        left_jump=lj, right_jump=rj, left_jump_other=lj_other, right_jump_other=rj_other,
        home_lost_l=home_lost(fr.left_src, fr.right_src, 1),
        home_lost_r=home_lost(fr.left_src, fr.right_src, 2),
        other_edge_l=1 if edge_too_much(fr.left_src, fr.right_src, fr.left, fr.right, 1) else 0,
        other_edge_r=1 if edge_too_much(fr.left_src, fr.right_src, fr.left, fr.right, 2) else 0,
        row100_edge_l=1 if row50_edge(fr.left_src, fr.right_src, fr.left, fr.right, 1) else 0,
        row100_edge_r=1 if row50_edge(fr.left_src, fr.right_src, fr.left, fr.right, 2) else 0,
        miss_l=ml, miss_r=mr,
    )
    # 参考初判（左环 / 右环），guard 阈值同样 x2（30->60, 16->32? 这里保留原值 30/16 的 x2 近似）
    cand_l = (out["left_jump"] >= JUMP_MIN_COUNT
              and out["right_jump"] + out["left_jump_other"] <= JUMP_OTHER_MAX
              and not out["other_edge_l"]
              and out["home_lost_l"] >= HOMESIDE_LOST_THRESH
              and out["miss_r"] <= 60)
    cand_r = (out["right_jump"] >= JUMP_MIN_COUNT
              and out["left_jump"] + out["right_jump_other"] <= JUMP_OTHER_MAX
              and not out["other_edge_r"]
              and out["home_lost_r"] >= HOMESIDE_LOST_THRESH
              and out["miss_l"] <= 32)
    out["cand_L"] = 1 if cand_l else 0
    out["cand_R"] = 1 if cand_r else 0
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("patterns", nargs="+")
    ap.add_argument("--fps", type=float, default=11.0)
    ap.add_argument("--step", type=int, default=2, help="打印步长")
    a = ap.parse_args()

    files = []
    for p in a.patterns:
        files.extend(sorted(glob.glob(p)))
    if not files:
        print("no frames", file=sys.stderr)
        return 1
    port = tp.TrackPort()
    rows = []
    for k, path in enumerate(files):
        img = tp.read_pgm(path)
        if img is None:
            continue
        idx = frame_of(path)
        r = analyse(img, port)
        r["frame"] = idx if idx is not None else k
        rows.append(r)
        if (k + 1) % 100 == 0:
            print("  ... %d/%d" % (k + 1, len(files)))

    cols = ["frame", "w_fit", "path", "open_rows", "open_white", "open_side",
            "left_jump", "right_jump", "left_jump_other", "right_jump_other",
            "home_lost_l", "home_lost_r", "other_edge_l", "other_edge_r",
            "row100_edge_l", "row100_edge_r", "cand_L", "cand_R"]
    short = ["f", "wfit", "path", "oR", "oW", "oSd", "jL", "jR", "oL", "oR_",
             "hlL", "hlR", "eL", "eR", "r100L", "r100R", "cL", "cR"]
    print("\n" + " ".join("%6s" % s for s in short))
    for i, r in enumerate(rows):
        if i % a.step:
            continue
        print(" ".join("%6s" % str(r[c])[:6] for c in cols))

    # 候选窗口
    for key in ("cand_L", "cand_R"):
        ws = []
        start = None
        for i, r in enumerate(rows):
            if r[key] and start is None:
                start = i
            if not r[key] and start is not None:
                ws.append((start, i - 1))
                start = None
        if start is not None:
            ws.append((start, len(rows) - 1))
        ws = [w for w in ws if w[1] - w[0] >= 1]
        desc = ["f%s..%s (%.1f~%.1f s)" % (rows[i0].get("frame"), rows[i1].get("frame"),
                                            i0 / a.fps, i1 / a.fps) for i0, i1 in ws]
        print("\n%s 候选窗口: %s" % (key, desc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
