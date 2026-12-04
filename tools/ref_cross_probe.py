#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ref_cross_probe.py -- 把 LiuSoso2007(TC264) 参考实现的**十字拐点检测**换算到
我们的 188x120 原图上逐帧跑一遍。

参考：Camera.c `Cross_Find_Corners()`（94x60）：
  从 row 53 向上扫到 row 9；看左右边线列；"连续稳定 >=5 行(±1 列)"后
  左边界右跳 >=3 列 / 右边界左跳 >=3 列，且上方 1 行无跳变 -> 拐点；
  左右拐点行差 <=10，且 1 <= left_col < right_col <= LCDW-2 -> 十字。
补线：底边两角 (0, SCAN_BASE_ROW) / (LCDW-1, SCAN_BASE_ROW) 分别连到左右拐点，
      再把每行 Center 重算为 (Left+Right)/2。

换算：行 x2、列跳变 x2、稳定行 x2、上方确认行 x2、行差 x2。

用法：
  python tools/ref_cross_probe.py "data/xxx/clean_*.pgm" --fps 12
  python tools/ref_cross_probe.py ... --stable 5   # 覆盖稳定行数
"""
import argparse
import glob
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_port as tp  # noqa: E402

W, H = 188, 120
MEASURED = tp.EDGE_MEASURED

BOTTOM_ROW = 106
TOP_ROW = 18
STABLE_MIN_ROWS = 10        # 5 x2
COL_TOL = 2                 # 1 x2
JUMP_MIN_COLS = 6           # 3 x2
UPPER_CONFIRM = 2           # 1 x2
MAX_ROW_DIFF = 20           # 10 x2


def upper_no_jump(left, right, src, row, check_left):
    if row < UPPER_CONFIRM:
        return False
    border = (left if check_left else right)[row]
    s = (left if check_left else right)  # noqa: F841
    for off in range(1, UPPER_CONFIRM + 1):
        prev = (left if check_left else right)[row - off + 1]
        cur = (left if check_left else right)[row - off]
        if abs(int(cur) - int(prev)) >= JUMP_MIN_COLS:
            return False
    return True


def find_corners(left, right, left_src, right_src):
    l_row = l_col = r_row = r_col = -1
    l_stable_col = r_stable_col = 0
    l_rows = r_rows = 0
    l_found = r_found = False
    for row in range(BOTTOM_ROW, TOP_ROW - 1, -1):
        if not l_found:
            ok = left_src[row] == MEASURED
            border = int(left[row])
            if not ok:
                l_rows = 0
            else:
                if l_rows == 0:
                    l_stable_col = border
                    l_rows = 1
                else:
                    delta = border - l_stable_col
                    if l_rows >= STABLE_MIN_ROWS and delta >= JUMP_MIN_COLS:
                        if upper_no_jump(left, right, left_src, row, True):
                            l_row, l_col = row, border
                            l_found = True
                    elif -COL_TOL <= delta <= COL_TOL:
                        l_stable_col = (l_stable_col * l_rows + border) // (l_rows + 1)
                        l_rows += 1
                    else:
                        l_stable_col = border
                        l_rows = 1
        if not r_found:
            ok = right_src[row] == MEASURED
            border = int(right[row])
            if not ok:
                r_rows = 0
            else:
                if r_rows == 0:
                    r_stable_col = border
                    r_rows = 1
                else:
                    delta = border - r_stable_col
                    if r_rows >= STABLE_MIN_ROWS and delta <= -JUMP_MIN_COLS:
                        if upper_no_jump(left, right, right_src, row, False):
                            r_row, r_col = row, border
                            r_found = True
                    elif -COL_TOL <= delta <= COL_TOL:
                        r_stable_col = (r_stable_col * r_rows + border) // (r_rows + 1)
                        r_rows += 1
                    else:
                        r_stable_col = border
                        r_rows = 1
        if l_found and r_found:
            break
    if l_found and r_found:
        if (abs(l_row - r_row) > MAX_ROW_DIFF or l_col < 1
                or r_col > W - 2 or l_col >= r_col):
            return -1, -1, -1, -1, False
        return l_row, l_col, r_row, r_col, True
    return l_row, l_col, r_row, r_col, False


def frame_of(path):
    m = re.findall(r"\d+", os.path.basename(path))
    return int(m[0]) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("patterns", nargs="+")
    ap.add_argument("--fps", type=float, default=12.0)
    ap.add_argument("--step", type=int, default=2)
    ap.add_argument("--stable", type=int, default=10)
    ap.add_argument("--jump", type=int, default=6)
    a = ap.parse_args()
    global STABLE_MIN_ROWS, JUMP_MIN_COLS
    STABLE_MIN_ROWS = a.stable
    JUMP_MIN_COLS = a.jump

    files = []
    for p in a.patterns:
        files.extend(sorted(glob.glob(p)))
    port = tp.TrackPort()
    rows = []
    for k, path in enumerate(files):
        img = tp.read_pgm(path)
        if img is None:
            continue
        fr = port.process(img)
        lr, lc, rr, rc, hit = find_corners(fr.left, fr.right, fr.left_src, fr.right_src)
        idx = frame_of(path)
        rows.append(dict(frame=idx if idx is not None else k, hit=1 if hit else 0,
                         lr=lr, lc=lc, rr=rr, rc=rc, w_fit=fr.w_fit,
                         open_rows=fr.open_rows, path=fr.path_state))
        if (k + 1) % 100 == 0:
            print("  ... %d/%d" % (k + 1, len(files)))

    print("  frame  hit  L(row,col)   R(row,col)  wfit oR path")
    for i, r in enumerate(rows):
        if i % a.step:
            continue
        print("%7s  %2d  (%3d,%3d)   (%3d,%3d)  %4d %2d %2d" % (
            r["frame"], r["hit"], r["lr"], r["lc"], r["rr"], r["rc"],
            r["w_fit"], r["open_rows"], r["path"]))

    ws = []
    start = None
    for i, r in enumerate(rows):
        if r["hit"] and start is None:
            start = i
        if not r["hit"] and start is not None:
            ws.append((start, i - 1))
            start = None
    if start is not None:
        ws.append((start, len(rows) - 1))
    desc = ["f%s..%s (%.1f~%.1f s)" % (rows[i0]["frame"], rows[i1]["frame"],
                                        i0 / a.fps, i1 / a.fps) for i0, i1 in ws]
    print("\n十字拐点命中窗口: %s" % desc)
    print("总命中 %d / %d 帧" % (sum(r["hit"] for r in rows), len(rows)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
