#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""track_tight_report.py -- 从 osc CSV 量化"跟线紧不紧".

用法:
    python tools/track_tight_report.py logs/osc_xxx.csv [more.csv ...]

只看"车真的在跑"的帧: base>0 且 (|sl|+|sr|)>0 且 path != LOST(0).

输出(全 ASCII, 防控制台乱码):
    segs       跑动段数 / 总跑动时长
    |dev|      mean / p50 / p90 / max      <- 贴线程度, 越小越紧
    |dturn|    mean over frame pairs       <- 转向抖不抖
    gain       turn_milli / dev 的 LS 斜率  <- 等效 P 增益
    sat        |dev|>=CTRL_DEV_USE_MAX(88) 占比  <- 贴边/出线
    slew_hit   |raw-turn| 被 slew 咬住的帧占比
    osc        直道段主频 + 包络衰减(负=收敛)
"""

import argparse
import csv
import math
import statistics as st
import sys

try:
    sys.stdout.reconfigure(errors="replace")
except Exception:
    pass


def fnum(x, d=0.0):
    try:
        v = float(x)
        if v != v:
            return d
        return v
    except Exception:
        return d


def load(path):
    rows = []
    last = None
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        rd = csv.DictReader(f)
        for r in rd:
            pc = int(fnum(r.get("pc_ms")))
            key = (pc,) + tuple(r.get("ch%d" % i) for i in range(16))
            if key == last:
                continue
            last = key
            rec = {"t": pc}
            for i in range(16):
                rec["c%d" % i] = fnum(r.get("ch%d" % i))
            rows.append(rec)
    return rows


def running(rec):
    base = rec["c6"] / 10.0          # base_out x10
    v = abs(rec["c7"]) + abs(rec["c8"])
    path = rec["c14"]
    return (base > 0.0) and (v > 0.05) and (int(path) != 0)


def pct(v, p):
    if not v:
        return 0.0
    s = sorted(v)
    k = int(round((len(s) - 1) * p / 100.0))
    return s[k]


def report(path):
    rows = load(path)
    run = [r for r in rows if running(r)]
    dt = []
    for a, b in zip(rows, rows[1:]):
        d = b["t"] - a["t"]
        if 1 <= d <= 60:
            dt.append(d)
    print("=" * 72)
    print("FILE %s" % path)
    print("rows %d  run_frames %d  dur %.1f s  (dt median %.1f ms)"
          % (len(rows), len(run), (rows[-1]["t"] - rows[0]["t"]) / 1000.0 if rows else 0,
             st.median(dt) if dt else 0))
    if len(run) < 30:
        print("  -> too few RUN frames, skip")
        return
    dev = [abs(r["c0"]) for r in run]
    turn = [r["c2"] for r in run]
    devs = [r["c0"] for r in run]
    dturn = [abs(b["c2"] - a["c2"]) for a, b in zip(run, run[1:])]
    print("  |dev|  mean %5.1f  p50 %5.1f  p90 %5.1f  max %5.1f px"
          % (st.mean(dev), pct(dev, 50), pct(dev, 90), max(dev)))
    print("  |turn| mean %5.1f  p90 %5.1f  max %5.1f milli"
          % (st.mean([abs(x) for x in turn]), pct([abs(x) for x in turn], 90),
             max(abs(x) for x in turn)))
    print("  |dturn| mean %5.2f  p90 %5.1f milli/frame"
          % (st.mean(dturn), pct(dturn, 90)))
    # LS gain turn ~ dev
    n = len(devs)
    md = st.mean(devs)
    mt = st.mean(turn)
    sxy = sum((d - md) * (t - mt) for d, t in zip(devs, turn))
    sxx = sum((d - md) ** 2 for d in devs)
    gain = (sxy / sxx) if sxx > 1e-9 else 0.0
    corr = 0.0
    sdy = math.sqrt(sum((t - mt) ** 2 for t in turn))
    sdx = math.sqrt(sxx)
    if sdx > 1e-9 and sdy > 1e-9:
        corr = sxy / (sdx * sdy)
    print("  gain  turn/dev = %7.2f milli/px  corr %5.2f  "
          "(Kd 20 => 20.0 when no D/trend)" % (gain, corr))
    sat = sum(1 for d in dev if d >= 87.5) / float(len(dev))
    print("  sat   |dev|>=88 : %4.1f %%   (>10%% = 贴边/跑出线)"
          % (sat * 100.0))
    # slew hit: raw (c2 already slew-limited) vs commanded? c2 is post-slew.
    # approximate: compare |turn| jumps with slew cap 0.07*dt/20*1000
    hit = 0
    for a, b in zip(rows, rows[1:]):
        d = b["t"] - a["t"]
        if d < 1 or d > 60:
            continue
        cap = 70.0 * (d / 20.0)
        if abs(b["c2"] - a["c2"]) > cap * 0.95:
            if running(a) and running(b):
                hit += 1
    print("  slew  approx-hit frames %d" % hit)
    # curvature/base
    print("  base  mean %5.1f  p90 %5.1f   path: " % (
        st.mean([r["c6"] / 10.0 for r in run]),
        pct([r["c6"] / 10.0 for r in run], 90)) +
        " ".join("p%d=%d" % (k, sum(1 for r in run if int(r["c14"]) == k))
                 for k in sorted(set(int(r["c14"]) for r in run))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    a = ap.parse_args()
    for p in a.files:
        report(p)


if __name__ == "__main__":
    main()
