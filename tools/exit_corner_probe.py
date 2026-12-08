#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""exit_corner_probe.py -- 用 csim 导出的逐行边线，离线复现环岛"出环角点"判据。

为什么需要
----------
环岛卡在 INSIDE 出不来时，实车日志只有 RX（切相位那一刻）才有角点，卡住时全是 R 行，
看不出到底是"图里根本没有这个拐角"还是"拐角有但另一条判据没过"。
`tools/csim_harness.c.txt` 把每帧 track_left/track_right/src 全列导到 CSV 的 edges 列，
本工具就按 element_ref.c 里 Ring_Find_Exit1_Corners() 的**逐行同一套循环**重算一遍，
并给每个条件打失败原因码。

用法
----
    # 1) 先跑离线回归（会顺带把边线写进 CSV）
    python tools/csim.py --frames "frames/xxx/002[4-8]*.pgm" --csv out.csv
    # 2) 再看出环角点为什么找不到
    python tools/exit_corner_probe.py out.csv --dir 1            # 左环
    python tools/exit_corner_probe.py out.csv --dir 1 --phases 4,5,6 --detail

读法
----
    c1 = Ring_Find_Exit1_Corners() 第一段：边线在扫描行里"先收后放"的拐点
    c2 = 第二段：图像左右边缘处"上黑下白"的图案（出环口与背景的分界）
    INSIDE -> EXIT1 要求 c1、c2 **同一帧都成立**（EREF_EXIT_POINT_HOLD = 1）。
    c1 失败原因码：
        0 找到        1 没有一个合法列      2 一直没收过（边线单调）
        3 收到了但没收够/被列阈值否掉      4 其它

已知偏差
--------
导出的是**该帧处理完之后**的边线，而环岛状态机里的扫描发生在补线写入之前；
element_ref.c 里 Ring_DrawAndUpdate() 会写 track_left/track_right（约 940/958/1056/1074 行），
所以逐帧对比固件内部的扫描结果会差 ±1 帧（实测 236 帧里只差 1 帧）。
用于"整段命中多少次"的统计足够，别拿它当逐帧精确复现。

实测参考（2026-12-07 17:33 左环卡死 vs 17:34:45 左环成功）：
    卡死窗口 365 帧：c1 命中 0 次（127 帧"无合法列"、238 帧"边线单调"），同帧 c1+c2 = 0；
    成功窗口 89 帧：c1 命中 1 次，同帧 c1+c2 = 0（固件靠缓存 1 帧 + c2 命中才过闸）。
"""
import argparse
import csv
import os
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# 和 element_ref.h 对齐（改固件常量时这里也要跟着改）
EXIT1_SCAN_HI = 110
EXIT1_SCAN_LO = 30
EXIT2_SCAN_HI = 90
EXIT2_COL_SPAN = 16
EXIT1_LEFT_COL_MAX = 120      # dir=2 右环: prev_col < 120
EXIT1_RIGHT_COL_MIN = 66      # dir=1 左环: prev_col > 66
W = 188

PHASE = {0: "IDLE", 1: "CONFIRM", 2: "APPROACH", 3: "ENTRY",
         4: "INSIDE", 5: "EXIT1", 6: "EXIT2", 7: "RECOVERY"}


def read_pgm(path):
    """P5 灰度 PGM -> bytes(188*120)；失败返回 None。"""
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError:
        return None
    # 极简头解析：P5 <w> <h> <max>\n<data>
    fields = []
    i = 2
    while len(fields) < 3 and i < len(data):
        while i < len(data) and data[i] in b" \t\r\n":
            i += 1
        if data[i:i + 1] == b"#":
            while i < len(data) and data[i] not in b"\r\n":
                i += 1
            continue
        j = i
        while j < len(data) and data[j] not in b" \t\r\n":
            j += 1
        fields.append(int(data[i:j]))
        i = j
    i += 1                                        # 跳过分隔空白
    w, h = fields[0], fields[1]
    body = data[i:i + w * h]
    if w != W or len(body) != w * h:
        return None
    return body


def parse_edges(text):
    """'row:l:r:ls:rs;...' -> (left, right) 两个长度 120 的 list。"""
    left = [0] * 120
    right = [0] * 120
    for item in text.split(";"):
        if not item:
            continue
        p = item.split(":")
        if len(p) != 5:
            continue
        r = int(p[0])
        if 0 <= r < 120:
            left[r] = int(p[1])
            right[r] = int(p[2])
    return left, right


def find_corner1(left, right, direction):
    """复现 Ring_Find_Exit1_Corners() 第一段。返回 (row, col, reason)。

    reason 3 = 找到过"先收后放"但 prev_col 没通过列阈值——固件此时**不 break**，
    继续往上扫，后面可能还能量到一个合格的拐点，所以这里也只记标记、不提前返回。
    """
    prev_col = -1
    increasing_seen = 0
    rejected = 0
    for row in range(EXIT1_SCAN_HI, EXIT1_SCAN_LO - 1, -1):
        col = left[row] if direction == 2 else right[row]
        if col < 1 or col >= (W - 1):
            continue
        if prev_col >= 0:
            if direction == 2:
                if col > prev_col + 2:
                    increasing_seen = 1
                if increasing_seen and col < prev_col - 2:
                    if prev_col < EXIT1_LEFT_COL_MAX:
                        return row + 1, prev_col, 0
                    rejected = 1
            else:
                if col < prev_col - 2:
                    increasing_seen = 1
                if increasing_seen and col > prev_col + 2:
                    if prev_col > EXIT1_RIGHT_COL_MIN:
                        return row + 1, prev_col, 0
                    rejected = 1
        prev_col = col
    return -1, -1, (3 if rejected else (2 if increasing_seen else 1))


def find_corner2(img, thr, direction):
    """复现 Ring_Find_Exit1_Corners() 第二段（上黑下白）。"""
    if img is None:
        return -1, -1
    for row in range(EXIT2_SCAN_HI, 1, -1):
        if direction == 2:
            cols = range(W - 1, W - 1 - EXIT2_COL_SPAN, -1)
        else:
            cols = range(0, EXIT2_COL_SPAN)
        for col in cols:
            if (img[row * W + col] <= thr
                    and img[(row + 1) * W + col] > thr
                    and img[(row + 2) * W + col] > thr):
                return row, col
    return -1, -1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--dir", type=int, required=True, choices=(1, 2),
                    help="1=左环 2=右环（和 element_ref_ring_dir() 一致）")
    ap.add_argument("--phases", default="4,5,6",
                    help="只统计这些环岛相位的帧，默认 4,5,6（INSIDE/EXIT1/EXIT2）")
    ap.add_argument("--detail", action="store_true", help="逐帧打印")
    ap.add_argument("--max-rows", type=int, default=60,
                    help="--detail 时最多打印多少帧（默认 60）")
    a = ap.parse_args()

    want = set(int(x) for x in a.phases.split(",") if x)
    rows = list(csv.DictReader(open(a.csv, encoding="gbk", errors="replace")))
    if not rows:
        rows = list(csv.DictReader(open(a.csv, encoding="utf-8", errors="replace")))
    if not rows:
        print("空 CSV")
        return 1

    stat = {}
    both_frames = []
    n_detail = 0
    for idx, r in enumerate(rows):
        try:
            ph = int(r["ring_ph"])
        except (KeyError, ValueError):
            continue
        if want and ph not in want:
            continue
        left, right = parse_edges(r.get("edges") or "")
        c1r, c1c, why = find_corner1(left, right, a.dir)
        thr = int(r["thr"])
        img = read_pgm(r["frame"])
        c2r, c2c = find_corner2(img, thr, a.dir)
        key = (why, 1 if c2r >= 0 else 0)
        stat[key] = stat.get(key, 0) + 1
        if c1r >= 0 and c2r >= 0:
            both_frames.append((idx, ph, c1r, c1c, c2r, c2c))
        if a.detail and n_detail < a.max_rows:
            n_detail += 1
            print("f%-4s %-7s c1=%-8s c2=%-8s bl/br=%s/%s open=%s wfit=%s" % (
                os.path.basename(r["frame"]).split("_")[0], PHASE.get(ph, ph),
                ("%d,%d" % (c1r, c1c)) if c1r >= 0 else ("失败(%d)" % why),
                ("%d,%d" % (c2r, c2c)) if c2r >= 0 else "失败",
                r.get("bl"), r.get("br"), r.get("open_rows"), r.get("w_fit")))

    total = sum(stat.values())
    print("\n== %s  dir=%d  统计帧数 %d" % (a.csv, a.dir, total))
    print("   c1原因码 x c2: %s" % ", ".join(
        "c1=%d%s,c2=%d:%d帧" % (k[0], {0: "找到", 1: "无合法列", 2: "边线单调", 3: "列阈值否掉",
                                      4: "其它"}.get(k[0], "?"),
                                k[1], v) for k, v in sorted(stat.items())))
    print("   同一帧 c1+c2 都成立: %d 帧" % len(both_frames))
    for f in both_frames[:10]:
        print("      idx=%d %s c1=(%d,%d) c2=(%d,%d)" % (
            f[0], PHASE.get(f[1], f[1]), f[2], f[3], f[4], f[5]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
