#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直道震荡 / 弯道 / 发车瞬态 的量化对比（一次性工具）"""
import csv
import glob
import os
import sys
from collections import Counter

FILES = sorted(glob.glob(r"C:\car\reworkelement-v2\znc2-20261202\data\20261202_基线\*.csv"))


def gv(r, k, d=0.0):
    v = r.get(k)
    if v in (None, ""):
        return d
    try:
        return float(v)
    except ValueError:
        return d


def stats(xs):
    if not xs:
        return (0, 0, 0, 0)
    n = len(xs)
    mean = sum(xs) / n
    var = sum((x - mean) ** 2 for x in xs) / n
    s = sorted(xs)
    return (mean, var ** 0.5, s[int(0.95 * (n - 1))], s[-1])


def report(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    n = len(rows)
    st = [r for r in rows if abs(gv(r, "curv_d2")) <= 4]
    cv = [r for r in rows if abs(gv(r, "curv_d2")) > 4]
    name = os.path.basename(path)
    print(f"\n=== {name}  {n} 帧 ===")

    def block(tag, rs):
        if len(rs) < 10:
            print(f"  {tag}: 帧太少({len(rs)})")
            return
        dev = [gv(r, "dev") for r in rs]
        turn = [gv(r, "turn_milli") for r in rs]
        la = [gv(r, "lookahead_row") for r in rs]
        d2 = [gv(r, "curv_d2") for r in rs]
        ddev = [dev[i] - dev[i - 1] for i in range(1, len(dev)) if abs(dev[i]) < 90 and abs(dev[i - 1]) < 90]
        dmean, dstd, dp95, dmax = stats([abs(x) for x in ddev])
        sign_chg = sum(1 for i in range(1, len(dev)) if dev[i] * dev[i - 1] < 0)
        turn_chg = sum(1 for i in range(1, len(turn)) if turn[i] * turn[i - 1] < 0)
        la_sw = sum(1 for i in range(1, len(la)) if la[i] != la[i - 1])
        dm, ds, dp, dx = stats(dev)
        secs = len(rs) * 0.02
        print(f"  {tag}: {len(rs)} 帧/{secs:.1f}s")
        print(f"     dev 均值 {dm:+.1f}  p95 {dp:.0f}  峰 {max(abs(x) for x in dev):.0f}"
              f"  单边 {100.0*sum(1 for r in rs if int(gv(r,'la_src'))==2)/len(rs):.1f}%")
        print(f"     逐帧 |Δdev| 均值 {dmean:.1f}  p95 {dp95:.0f}  峰 {dmax:.0f}"
              f"  | dev 过零 {sign_chg} 次（{sign_chg/secs:.1f}/s）")
        print(f"     turn 过零 {turn_chg} 次（{turn_chg/secs:.1f}/s）  峰 {max(abs(x) for x in turn):.0f}"
              f"  | 前瞻切换 {la_sw} 次  取值 {sorted(set(int(x) for x in la))[:6]}")
        print(f"     d2 {min(d2):+.0f}~{max(d2):+.0f}  |d2|>8 占 {100.0*sum(1 for x in d2 if abs(x)>8)/len(d2):.0f}%")

    block("直道", st)
    block("弯道", cv)

    # 发车瞬态：前 50 帧
    print("  --- 发车瞬态（前 25 帧，每 5 帧抽 1）---")
    print("   t_ms base  dev  LA  d2 src path conf wfit")
    for i, r in enumerate(rows[:25:5]):
        print("  %6.0f %4.1f %4.0f %3.0f %3.0f  %d   %d  %3.0f  %3.0f" % (
            gv(r, "t_ms"), gv(r, "base_out_x10") / 10, gv(r, "dev"), gv(r, "lookahead_row"),
            gv(r, "curv_d2"), int(gv(r, "la_src")), int(gv(r, "path_state")),
            gv(r, "confidence"), gv(r, "w_fit")))


if __name__ == "__main__":
    for f in FILES:
        report(f)
