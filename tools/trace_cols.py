#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""trace_cols.py -- dump a compact time series from osc csv.

usage: python tools/trace_cols.py logs/osc_xxx.csv [start_s] [len_s]
prints: t dev trend turn base d2 la_src wfit path open
"""
import csv, sys

def fnum(x, d=0.0):
    try:
        v = float(x)
        return d if v != v else v
    except Exception:
        return d

p = sys.argv[1]
start = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
dur = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0
rows, last = [], None
with open(p, newline="", encoding="utf-8", errors="replace") as f:
    for r in csv.DictReader(f):
        key = (r.get("pc_ms"),) + tuple(r.get("ch%d" % i) for i in range(16))
        if key == last: continue
        last = key
        rows.append([fnum(r.get("ch%d" % i)) for i in range(16)] + [int(fnum(r.get("pc_ms")))])
if not rows:
    raise SystemExit("empty")
t0 = rows[0][16]
print("   t     dev  trend  turn base   d2 src wfit path open | rate  dt")
for r in rows:
    t = (r[16] - t0) / 1000.0
    if t < start or t > start + dur: continue
    if r[6] <= 0 and abs(r[7]) + abs(r[8]) <= 0.05: continue
    print("%6.2f %+5d %+6d %+5d %4.1f %+4d %3d %4d %4d %4d | %+5d %3d"
          % (t, r[0], r[1], r[2], r[6] / 10.0, r[10], int(r[11]), int(r[12]),
             int(r[14]), int(r[15]), int(r[9]), int(r[13])))
