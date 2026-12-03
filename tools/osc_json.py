#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""osc_json.py -- summarize a Seekfree Assistant oscilloscope JSON export.

Why: the WiFi link pushes 16 channels and the Assistant exports them as
`[{"Channel": n, "Points": [...]}, ...]` (no timestamps, fixed 20 ms/sample).
serial_report.py only understands the UART CSV, so this fills the gap for
"how bad was that run" without re-reading the CSV.

Usage:
    python tools/osc_json.py "C:/path/*.txt"
    python tools/osc_json.py a.txt b.txt --quiet

Channels (code/link_wifi.c):
    0 dev  1 trend  2 turn  3 base  4 limit  5 LA  6 d2  7 path
    8 la_src  9 w_est  10 w_fit  11 open_rows  12 el  13 spd_l  14 spd_r  15 dt

Output is ASCII only: the Windows console here is GBK and mangles CJK.
"""
import argparse
import glob
import json
import os
import sys

DT = 0.02  # 20 ms per sample, 50 fps


def load(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        raw = json.load(f)
    ch = {}
    for item in raw:
        c = item.get("Channel")
        pts = item.get("Points") or []
        ch[c] = [float(p) if p is not None else 0.0 for p in pts]
    n = min(len(v) for v in ch.values()) if ch else 0
    return ch, n


def pct(s, p):
    if not s:
        return 0.0
    s = sorted(s)
    return s[min(len(s) - 1, int(p * (len(s) - 1)))]


def blind_events(dev, wfit, src, base, min_len=5):
    """Contiguous runs of (w_fit<60 and single-edge) while running."""
    out = []
    i, n = 0, len(dev)
    while i < n:
        if base[i] > 0.5 and wfit[i] < 60 and src[i] == 2:
            j = i
            while j < n and base[j] > 0.5 and wfit[j] < 60 and src[j] == 2:
                j += 1
            if j - i >= min_len:
                seg = [abs(dev[k]) for k in range(i, j)]
                out.append((i, j, max(seg)))
            i = j
        else:
            i += 1
    return out


def report(path, quiet=False):
    ch, n = load(path)
    name = os.path.basename(path)
    if n < 100:
        print(f"{name}: too few points ({n})")
        return
    dev, turn, base = ch[0], ch[2], ch[3]
    wfit, src, dt = ch[10], ch[8], ch[15]
    run = [i for i in range(n) if base[i] > 0.5]

    print(f"\n=== {name}   {n} pts  {n * DT:.0f}s   running {len(run)} "
          f"({100.0 * len(run) / n:.0f}%)")

    dts = {}
    for v in dt:
        k = int(round(v))
        dts[k] = dts.get(k, 0) + 1
    odd = sum(c for k, c in dts.items() if k >= 25)
    if odd:
        print(f"    frame_dt: {odd} samples >=25ms ({100.0 * odd / n:.2f}%)")

    if not run:
        print("    never moved")
        return

    ad = [abs(dev[i]) for i in run]
    at = [abs(turn[i]) for i in run]
    wf = [wfit[i] for i in run]
    print(f"    |dev|  mean {sum(ad) / len(ad):5.1f}  p95 {pct(ad, .95):5.0f}  max {max(ad):5.0f}")
    print(f"    |turn| mean {sum(at) / len(at):5.1f}  p95 {pct(at, .95):5.0f}  max {max(at):5.0f}"
          f"   turn sign mean {sum(turn[i] for i in run) / len(run):+6.1f}")
    print(f"    w_fit  mean {sum(wf) / len(wf):5.0f}   <60 {100.0 * sum(1 for v in wf if v < 60) / len(wf):5.0f}%"
          f"   single-edge {100.0 * sum(1 for i in run if src[i] == 2) / len(run):5.0f}%")

    k = max(1, len(run) // 4)
    for b in range(4):
        seg = run[b * k:(b + 1) * k] if b < 3 else run[3 * k:]
        if not seg:
            break
        dv = [abs(dev[i]) for i in seg]
        print(f"    Q{b + 1}: |dev|p95 {pct(dv, .95):5.0f}  w_fit {sum(wfit[i] for i in seg) / len(seg):5.0f}"
              f"  src2 {100.0 * sum(1 for i in seg if src[i] == 2) / len(seg):4.0f}%")

    ev = blind_events(dev, wfit, src, base)
    tot = sum(j - i for i, j, _ in ev) * DT
    print(f"    blind events {len(ev)}  total {tot:.1f}s"
          + (f"  |dev| peak {max(p for _, _, p in ev):.0f}" if ev else ""))
    starts = [i for i in range(1, n) if base[i] > 0.5 and base[i - 1] <= 0.5]
    print(f"    start events {len(starts)}", end="")
    if starts and not quiet:
        print("  at [%s] s" % ", ".join(f"{i * DT:.0f}" for i in starts[:12]))
    else:
        print()

    # per launch: does it get worse as the session goes on?
    if len(starts) >= 2 and not quiet:
        bounds = starts + [n]
        print("    launch  t(s)  dur(s)  |dev|p95  |dev|max  turn p95  w_fit  src2%")
        for k, s0 in enumerate(starts):
            s1 = bounds[k + 1]
            seg = [i for i in range(s0, s1) if base[i] > 0.5]
            if len(seg) < 10:
                continue
            dv = [abs(dev[i]) for i in seg]
            tv = [abs(turn[i]) for i in seg]
            print(f"    #{k + 1:<5d} {s0 * DT:5.0f}  {len(seg) * DT:6.1f}  {pct(dv, .95):8.0f}"
                  f"  {max(dv):8.0f}  {pct(tv, .95):8.0f}  {sum(wfit[i] for i in seg) / len(seg):5.0f}"
                  f"  {100.0 * sum(1 for i in seg if src[i] == 2) / len(seg):4.0f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+", help="JSON export(s) or glob pattern(s)")
    ap.add_argument("--quiet", action="store_true", help="do not list start times")
    a = ap.parse_args()
    files = []
    for p in a.paths:
        hit = sorted(glob.glob(p))
        files.extend(hit if hit else [p])
    if not files:
        print("no file matched", file=sys.stderr)
        return 1
    for f in files:
        if not os.path.isfile(f):
            print(f"missing: {f}", file=sys.stderr)
            continue
        report(f, a.quiet)
    return 0


if __name__ == "__main__":
    sys.exit(main())
