#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""geom_probe.py —— 元素层重构 P0：在现有实拍帧上验证“结构特征”是否可分。

不碰固件、不碰控制。只做一件事：
  对每帧跑一遍 replay_track 的观测链（大津 -> 逐行白段 -> 由近及远跟踪），
  统计 4 类结构特征，看 十字 / 环岛 / 直道(白场/标定) 能不能被区分。

特征（全部来自 track.c 已有的中间量，换到固件只是加几十行）：
  lostL/lostR : 单侧连续“非实测”行数（贴边/外推），反映开口
  jumpL/jumpR : 相邻有效行边界列差 |dcol|>3 的次数，反映拐点/断点
  ratio_max/p90 : band 20~100 内 实测宽/模型宽，反映“几何失效”
  open125/open150 : 宽 >= 125%/150% 模型的行数
  border_rows : 边界贴边(<=2 或 >=185)的行数
  white_rows  : 整行全白行数

用法：
  python tools/geom_probe.py
  python tools/geom_probe.py --csv out.csv
"""
import argparse
import glob
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_track as rt  # noqa: E402

# 机位：2026-11-28 的数据是 20 cm；11-29 之后是 28 cm
MODEL_20CM = (1.70, -30)
MODEL_28CM = (1.39, -27)

BAND_LO, BAND_HI = 20, 100     # 只在这个行区间算宽度比（两端都不失真）
EDGE_LO, EDGE_HI = 5, 118      # 结构特征扫描行


def model_w(y, a, v_vp):
    return max(2.0, a * (y - v_vp))


def analyse_frame(path, a, v_vp):
    img = rt.read_pgm(path)
    thr = rt.otsu(img)[0]
    fr = rt.TrackFrame()
    rt.do_edges(fr, img, thr)

    left, right = fr.left, fr.right
    meas = [1 if (fr.edge_valid[y] == 1 and fr.left_src[y] == rt.EDGE_MEASURED
                  and fr.right_src[y] == rt.EDGE_MEASURED) else 0
            for y in range(rt.TRACK_H)]

    def lost_max(side_src):
        best = cur = 0
        for y in range(EDGE_HI, EDGE_LO - 1, -1):
            if side_src[y] == rt.EDGE_MEASURED:
                cur = 0
            else:
                cur += 1
                best = max(best, cur)
        return best

    def jumps(cols, src):
        n = 0
        prev = None
        for y in range(EDGE_LO, EDGE_HI + 1):
            if fr.edge_valid[y] != 1:
                prev = None
                continue
            if prev is not None and abs(cols[y] - prev) > 3:
                n += 1
            prev = cols[y]
        return n

    ratios = []
    open125 = open150 = 0
    for y in range(BAND_LO, BAND_HI + 1):
        if not meas[y]:
            continue
        w = right[y] - left[y]
        m = model_w(y, a, v_vp)
        if w <= 0:
            continue
        ratios.append(w / m)
        if w >= 1.25 * m:
            open125 += 1
        if w >= 1.50 * m:
            open150 += 1

    border = sum(1 for y in range(EDGE_LO, EDGE_HI + 1)
                 if left[y] <= 2 or right[y] >= rt.TRACK_W - 3)
    white = sum(1 for y in range(EDGE_LO, EDGE_HI + 1)
                if left[y] <= 1 and right[y] >= rt.TRACK_W - 2
                and rt.row_white_pct(img[y], thr) >= rt.WHITEOUT_ROW_PCT)

    ratios.sort()
    p90 = ratios[int(0.9 * (len(ratios) - 1))] if ratios else 0.0

    return {
        "file": os.path.basename(path),
        "thr": thr,
        "meas": sum(meas),
        "lostL": lost_max(fr.left_src),
        "lostR": lost_max(fr.right_src),
        "jumpL": jumps(left, fr.left_src),
        "jumpR": jumps(right, fr.right_src),
        "ratio_max": round(max(ratios), 2) if ratios else 0.0,
        "ratio_p90": round(p90, 2),
        "open125": open125,
        "open150": open150,
        "border": border,
        "white": white,
    }


def collect():
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")
    groups = [
        ("十字", os.path.join(base, "20261128_环岛与十字", "十字", "*.pgm"), MODEL_20CM),
        ("环岛", os.path.join(base, "20261128_环岛与十字", "环岛", "*.pgm"), MODEL_20CM),
        ("白场", os.path.join(base, "20261127_白场七帧", "*.pgm"), MODEL_20CM),
        ("标定靶", os.path.join(base, "20261128_20cm标定", "frames", "*.pgm"), MODEL_20CM),
        ("标靶环", os.path.join(base, "20261128_20cm标定", "roundabout", "*.pgm"), MODEL_20CM),
        ("28cm杂帧", os.path.join(base, "20261129_v544", "*", "*.pgm"), MODEL_28CM),
    ]
    out = []
    for label, pattern, (a, v) in groups:
        for path in sorted(glob.glob(pattern)):
            r = analyse_frame(path, a, v)
            r["label"] = label
            out.append(r)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", help="write features to this CSV")
    args = ap.parse_args()

    rows = collect()
    cols = ["label", "file", "thr", "meas", "lostL", "lostR", "jumpL", "jumpR",
            "ratio_max", "ratio_p90", "open125", "open150", "border", "white"]
    width = {c: max(len(c), max(len(str(r[c])) for r in rows)) for c in cols}
    print("  ".join(c.ljust(width[c]) for c in cols))
    for r in rows:
        print("  ".join(str(r[c]).ljust(width[c]) for c in cols))

    print("\n分组均值：")
    for label in dict.fromkeys(r["label"] for r in rows):
        rs = [r for r in rows if r["label"] == label]
        n = len(rs)
        def m(key):
            return sum(r[key] for r in rs) / n
        print(f"  {label:6s} n={n:2d}  meas={m('meas'):5.1f}  "
              f"lost={m('lostL'):5.1f}/{m('lostR'):5.1f}  "
              f"jump={m('jumpL'):4.1f}/{m('jumpR'):4.1f}  "
              f"ratio_max={m('ratio_max'):4.2f}  open125={m('open125'):4.1f}")

    if args.csv:
        import csv
        with open(args.csv, "w", newline="", encoding="utf-8-sig") as fh:
            w = csv.DictWriter(fh, fieldnames=cols)
            w.writeheader()
            w.writerows(rows)
        print(f"\n(saved {args.csv})")


if __name__ == "__main__":
    main()
