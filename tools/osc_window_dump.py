#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""osc_window_dump.py -- 按时间窗打印 osc CSV 的关键通道，用来复盘某一段（例如出环 1 s）。

通道表见 code/link_wifi.c 头注释：
  0 dev  1 ring pack(phase*10+dir)  2 turn_milli  3 steer_bias  4 valley row
  5 jumpL 6 jumpR 7 off_line 8 open_rows 9 bandLostL 10 bandLostR
  11 missL 12 missR 13 ring frames 14 el_state 15 frame_dt_ms

用法：
  python tools/osc_window_dump.py ..\\logs\\osc_20261208_222459.csv --from 22:26:04 --to 22:26:11
  python tools/osc_window_dump.py x.csv --car-from 69000 --car-to 76500 --every 2
"""
import argparse
import csv
import datetime
import io
import sys

COLS = ["dev", "ringpack", "turn", "bias", "valley", "jL", "jR", "off",
        "open", "bL", "bR", "mL", "mR", "rframes", "el", "dt"]


def parse_t(s):
    for fmt in ("%H:%M:%S.%f", "%H:%M:%S"):
        try:
            return datetime.datetime.strptime(s, fmt)
        except ValueError:
            continue
    raise SystemExit("时间格式要 HH:MM:SS[.mmm]: " + s)


def rows(path):
    for enc in ("gbk", "utf-8"):
        try:
            return list(csv.DictReader(io.open(path, encoding=enc, errors="replace")))
        except UnicodeDecodeError:
            continue
    raise SystemExit("读不了 " + path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--from", dest="t0", help="PC 时钟起点 HH:MM:SS")
    ap.add_argument("--to", dest="t1")
    ap.add_argument("--car-from", type=int, dest="c0")
    ap.add_argument("--car-to", type=int, dest="c1")
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--only-active", action="store_true", help="只打 ringpack!=0 的行")
    a = ap.parse_args()

    rs = rows(a.csv)
    base = datetime.datetime(2000, 1, 1)
    t0 = t1 = None
    if a.t0:
        t0 = parse_t(a.t0)
    if a.t1:
        t1 = parse_t(a.t1)

    print("%-9s %6s %5s %6s %5s %4s %3s %3s %3s %4s %3s %3s %4s %4s %4s %3s" % (
        "pc", "car_ms", "dev", "turn", "bias", "val", "jL", "jR", "off",
        "open", "bL", "bR", "mL", "mR", "rfrm", "el"))
    n = 0
    for r in rs:
        pcm = int(r["car_ms"]) if False else None
        p = float(r["pc_ms"])
        dt = base + datetime.timedelta(milliseconds=p)
        cm = int(float(r["car_ms"]))
        ph = int(float(r["ch1"]))
        if t0 and dt < t0:
            continue
        if t1 and dt > t1:
            continue
        if a.c0 is not None and cm < a.c0:
            continue
        if a.c1 is not None and cm > a.c1:
            continue
        if a.only_active and ph == 0:
            continue
        n += 1
        if n % a.every:
            continue
        v = [int(float(r["ch%d" % i])) for i in range(16)]
        print("%-9s %6d %5d %6d %5d %4d %3d %3d %3d %4d %3d %3d %4d %4d %4d %3d" % (
            dt.strftime("%H:%M:%S.%f")[:-3], cm, v[0], v[2], v[3], v[4],
            v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14]))
    print("\n%d 行" % n)
    return 0


if __name__ == "__main__":
    sys.exit(main())
