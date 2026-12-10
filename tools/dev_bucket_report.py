#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dev_bucket_report.py -- where does |dev| come from?

splits RUN frames by la_src (1=| , 2=single) and |d2| buckets, prints ASCII.
"""
import csv, sys, statistics as st

def fnum(x, d=0.0):
    try:
        v = float(x)
        if v != v: return d
        return v
    except Exception:
        return d

def load(p):
    rows, last = [], None
    with open(p, newline="", encoding="utf-8", errors="replace") as f:
        for r in csv.DictReader(f):
            key = (r.get("pc_ms"),) + tuple(r.get("ch%d" % i) for i in range(16))
            if key == last: continue
            last = key
            rows.append([fnum(r.get("ch%d" % i)) for i in range(16)] + [fnum(r.get("pc_ms"))])
    return rows

def main():
    for p in sys.argv[1:]:
        rows = load(p)
        run = [r for r in rows if r[6] > 0 and (abs(r[7]) + abs(r[8])) > 0.05 and int(r[14]) != 0]
        print("=" * 70)
        print("%s  run=%d" % (p, len(run)))
        if not run: continue
        # la_src split
        for src in (1, 2, 3, 0):
            g = [r for r in run if int(r[11]) == src]
            if not g: continue
            dv = [abs(r[0]) for r in g]
            print("  la_src=%d  n=%5d (%4.1f%%)  |dev| mean %5.1f p50 %5.1f p90 %5.1f  signed mean %+5.1f"
                  % (src, len(g), 100.0 * len(g) / len(run), st.mean(dv),
                     sorted(dv)[len(dv)//2], sorted(dv)[int(len(dv)*0.9)], st.mean([r[0] for r in g])))
        # |d2| buckets
        for lo, hi in ((0, 4), (4, 9), (9, 15), (15, 22), (22, 999)):
            g = [r for r in run if lo <= abs(r[10]) < hi]
            if len(g) < 20: continue
            dv = [abs(r[0]) for r in g]
            print("  |d2| %2d-%3d  n=%5d (%4.1f%%)  |dev| mean %5.1f p90 %5.1f  |turn| mean %5.1f  signed dev %+5.1f"
                  % (lo, hi, len(g), 100.0 * len(g) / len(run), st.mean(dv),
                     sorted(dv)[int(len(dv)*0.9)], st.mean([abs(r[2]) for r in g]),
                     st.mean([r[0] for r in g])))
        # w_fit split
        for lo, hi in ((0, 1), (1, 60), (60, 101)):
            g = [r for r in run if lo <= r[12] < hi]
            if len(g) < 20: continue
            dv = [abs(r[0]) for r in g]
            print("  w_fit %3d-%3d n=%5d (%4.1f%%)  |dev| mean %5.1f p90 %5.1f" %
                  (lo, hi - 1, len(g), 100.0 * len(g) / len(run), st.mean(dv), sorted(dv)[int(len(dv)*0.9)]))
        # steering deadband: how often |turn| stays 0 while |dev| large
        dz = [r for r in run if abs(r[2]) < 5 and abs(r[0]) > 15]
        print("  |turn|<5 with |dev|>15 : %d frames (%.1f%%)" % (len(dz), 100.0 * len(dz) / len(run)))

main()
