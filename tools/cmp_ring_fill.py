#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmp_ring_fill.py -- A/B 同一个环岛帧集：补线"从 CONFIRM 起"(现在) vs "从 ENTRY 起"(HEAD)。

只关心一件事：进环那几帧，基础律拿到的 dev / trend / trend_lag 差多少
（老律 turn = 0.0020*dev + 0.0014*trend_lag，所以 trend_lag 是毫米级的偏差）。

用法：
  python tools/cmp_ring_fill.py --frames "data/20261203_2051/leftring/*.pgm" --span 5:45
"""
import argparse
import csv
import glob
import io
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import ring_regress


def build(proj):
    exe, tmp = ring_regress.build_engine(proj)
    return exe, tmp


def run(exe, tmp, files, out):
    return ring_regress.run_engine(exe, tmp, files, out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--span", default="5:45", help="打印哪几帧 a:b")
    a = ap.parse_args()
    lo, hi = [int(x) for x in a.span.split(":")]

    files = sorted(glob.glob(a.frames))
    if not files:
        raise SystemExit("没有帧")

    # 参考版 = HEAD（补线从 ENTRY 起）
    wt = tempfile.mkdtemp(prefix="cmp_")
    subprocess.run(["git", "worktree", "add", "--detach", wt, "HEAD"],
                   cwd=PROJ, check=True, capture_output=True, text=True,
                   encoding="utf-8", errors="replace")
    try:
        exeA, tmpA = build(PROJ)   # 现在（补线从 CONFIRM 起）
        exeB, tmpB = build(wt)     # 参考（补线从 ENTRY 起）
        rA = run(exeA, tmpA, files, os.path.join(tmpA, "a.csv"))
        rB = run(exeB, tmpB, files, os.path.join(tmpB, "b.csv"))

        print("%-5s %-3s | %-28s | %-28s" % ("f", "ph", "现在(补线CONFIRM起)", "参考(补线ENTRY起)"))
        print("%-5s %-3s | %6s %6s %8s | %6s %6s %8s" % ("", "", "dev", "trend", "trend_lag", "dev", "trend", "trend_lag"))
        for i in range(lo, min(hi, len(rA), len(rB))):
            x, y = rA[i], rB[i]
            print("%-5d %-3s | %6s %6s %8s | %6s %6s %8s" % (
                i + 1, x["ring_ph"], x["dev"], x["trend"], x["trend_lag"],
                y["dev"], y["trend"], y["trend_lag"]))
        # 汇总：进环后 30 帧的 |trend_lag| 均值
        def mean_abs(rows, key, a0, a1):
            v = [abs(int(r[key])) for r in rows[a0:a1]]
            return sum(v) / max(1, len(v))
        print("\n|trend_lag| 均值 (前 %d 帧): 现在 %.1f   参考 %.1f" % (
            min(60, len(rA)), mean_abs(rA, "trend_lag", 0, 60), mean_abs(rB, "trend_lag", 0, 60)))
    finally:
        subprocess.run(["git", "worktree", "remove", "--force", wt], cwd=PROJ,
                       capture_output=True, text=True, encoding="utf-8", errors="replace")
        shutil.rmtree(wt, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
