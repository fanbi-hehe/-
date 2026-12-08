#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_law_diff.py -- 量化「新基础环转向律」和「13:07 那版环岛转向律」在真实环岛帧上的差别。

为什么要这个：
  12-08 夜间给基础环加了 dev 速率(D)项、trend 改成看前方。环岛的阶段偏置(100/0/100/50
  milli)、出环帧数(EXIT1 10 / EXIT2 15)、补线偏移都是在**没有 D 项 + trend 看后方**那套下
  标定的；如果直接拿新律跑环岛，等于在这套标定上又叠了一份没标过的增量。
  这个脚本把两份律在同一批帧上算出来，按环岛相位统计差多少 milli，用来决定
  CTRL_RING_LEGACY_STEER 该是 1 还是 0。

用法：
  python tools/ring_law_diff.py --frames "data/20261203_2051/leftring/*.pgm"
  python tools/ring_law_diff.py --frames "data/.../*.pgm" --csv out.csv

实现：直接用 csim 引擎跑固件（track.c/element_ref.c/element.c），拿它的 dev/trend/trend_lag
逐帧列，再在 PC 上照抄 control.c 的滤波/速率跟踪器，算两份 target_ratio。
"""
import argparse
import csv as csvmod
import glob
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
sys.path.insert(0, HERE)

# ---- 与 control.h / control.c 完全一致 ----
KD = 0.0020
KT = 0.0008
KFF = 0.0006
ALPHA = 0.50
TRK_A = 0.55
TRK_B = 0.16
RATE_MAX = 120.0
T = 0.25
DT_MS = 20.0

PHASE_NAME = {0: "IDLE", 1: "CONFIRM", 2: "APPROACH", 3: "ENTRY",
              4: "INSIDE", 5: "EXIT1", 6: "EXIT2", 7: "RECOVERY"}


def run(dir_or_glob, out_csv=None):
    import csim
    files = sorted(glob.glob(dir_or_glob))
    if not files:
        raise SystemExit("没有帧: %s" % dir_or_glob)
    tmp = tempfile.mkdtemp(prefix="lawdiff_")
    exe = csim.build(tmp)
    lst = os.path.join(tmp, "frames.lst")
    open(lst, "w", encoding="gbk").write("\n".join(os.path.abspath(f) for f in files))
    out = out_csv or os.path.join(tmp, "out.csv")
    import subprocess
    r = subprocess.run([exe, "@" + lst, out], capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    if r.returncode != 0:
        raise SystemExit("csim 失败: " + r.stdout + r.stderr)
    for enc in ("gbk", "utf-8"):
        try:
            return list(csvmod.DictReader(open(out, encoding=enc)))
        except UnicodeDecodeError:
            continue
    return []


def replay(rows):
    """照抄 control.c 的两条律，返回逐帧 (phase, d_milli)。"""
    dev_f = 0.0
    trend_f = 0.0
    lag_f = 0.0
    pos = 0.0
    rate = 0.0
    vld = 0
    src_last = 0
    term = 0.0
    out = []

    for r in rows:
        dev = int(r["dev"])
        trend = int(r["trend"])
        lag = int(r["trend_lag"])
        src = int(r["la_src"])
        phase = int(r["ring_ph"])
        dt = DT_MS / 1000.0

        # 速率跟踪器
        if (0 == vld) or (src != src_last):
            pos = float(dev)
            rate = 0.0
            src_last = src
            vld = 1
        else:
            pos += rate * dt
            err = dev - pos
            pos += TRK_A * err
            rate += TRK_B * err / dt
            rate = max(-RATE_MAX, min(RATE_MAX, rate))
        raw = KD * T * rate
        term += 0.5 * (raw - term)

        dev_f += ALPHA * (dev - dev_f)
        trend_f += ALPHA * (trend - trend_f)
        lag_f += ALPHA * (lag - lag_f)

        legacy = KD * dev_f + KT * lag_f + KFF * float(lag)
        newlaw = KD * dev_f + term + KT * trend_f + KFF * float(trend)
        out.append((phase, (newlaw - legacy) * 1000.0, legacy * 1000.0,
                    newlaw * 1000.0))
    return out


def stats(v):
    if not v:
        return (0, 0, 0)
    av = [abs(x) for x in v]
    av.sort()
    return (sum(av) / len(av), av[int(0.9 * (len(av) - 1))], av[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--csv")
    a = ap.parse_args()

    rows = run(a.frames, a.csv)
    seq = replay(rows)
    print("\n## %s  (%d 帧)" % (a.frames, len(seq)))
    print("相位        帧数    |新律-旧律| milli (均值/p90/最大)   旧律|ratio| 均值   新律|ratio| 均值")

    by_phase = {}
    for ph, d, lo, ln in seq:
        by_phase.setdefault(ph, []).append((d, lo, ln))
    order = [p for p in (1, 2, 3, 4, 5, 6, 7, 0) if p in by_phase]
    for ph in order:
        vs = by_phase[ph]
        m, p90, mx = stats([v[0] for v in vs])
        lo = sum(abs(v[1]) for v in vs) / len(vs)
        ln = sum(abs(v[2]) for v in vs) / len(vs)
        print("%-10s %5d   %7.1f / %7.1f / %7.1f        %7.1f          %7.1f" % (
            PHASE_NAME.get(ph, str(ph)), len(vs), m, p90, mx, lo, ln))

    rin = [v[1] for v in seq if 0 != v[0]]
    m, p90, mx = stats(rin)
    print("\n环岛窗口(相位 1~7) 合计 %d 帧: |新律-旧律| 均值 %.1f / p90 %.1f / 最大 %.1f milli"
          % (len(rin), m, p90, mx))
    return 0


if __name__ == "__main__":
    sys.exit(main())
