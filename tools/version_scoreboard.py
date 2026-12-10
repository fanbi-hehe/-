#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""version_scoreboard.py -- 用实车日志给每个候选版本打分，出一张对比表。

为什么要有它：一晚上换了六七版，靠"烧一次看一次"已经记不住谁好谁坏了。
这里只用**已经录下来的** serial + osc，按同一套口径算分：

  窗口数 / 假窗口（没进 ENTRY 就被清） / 走完（到 EXIT2 或 RECOVERY）
  ENTRY 段 |turn| 均值与峰值      <- 能不能拐进去
  环岛窗口里 la_src==0 的帧占比   <- 基础线在环岛里有没有失效
  窗口结束后 1.5 s 内 base 最低值 <- 出环会不会停

用法：
  python tools/version_scoreboard.py
（想加一版就往 RUNS 里加一条：标签、serial 路径、osc 路径）
"""
import csv
import io
import os
import re
import sys

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(os.path.dirname(PROJ), "logs")

RUNS = [
    ("13:07 老控制律(最好)", "serial_20261208_130702.log", None),
    ("23:03 (9e3da52)",      "serial_20261208_230338.log", "osc_20261208_230338.csv"),
    ("23:05 基线(baseline)", "serial_20261208_230854.log", "osc_20261208_230854.csv"),
    ("11:02 (V5.37)",        "serial_20261210_110123.log", "osc_20261210_110123.csv"),
    ("11:22 (V5.40)",        "serial_20261210_112201.log", "osc_20261210_112201.csv"),
    ("11:41 (V5.42)",        "serial_20261210_114129.log", "osc_20261210_114129.csv"),
]


def parse_serial(path):
    ev = []
    if not os.path.isfile(path):
        return ev
    for ln in io.open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"\[(\d\d:\d\d:\d\d\.\d+)\]\s+(\w+),(.*)$", ln.strip())
        if not m:
            continue
        tag, rest = m.group(2), m.group(3)
        f = rest.split(",")
        try:
            if tag == "RSET":
                ev.append(("RSET", int(f[0]), dict(new=int(f[1]), old=int(f[2]), rings=int(f[3]),
                                                  frames=int(f[4]), open_=int(f[11]))))
            elif tag == "RCLR":
                ev.append(("RCLR", int(f[0]), dict(ph=int(f[1]))))
            elif tag == "RXM":
                ev.append(("RXM", int(f[0]), dict(frames=int(f[2]))))
        except (ValueError, IndexError):
            continue
    return ev


def windows(ev):
    out, cur = [], None
    for tag, tm, d in ev:
        if tag == "RSET" and d["old"] == 0:
            cur = dict(start=tm, rings=d["rings"], phases=[], end=None, aborted=False)
            out.append(cur)
        if tag == "RSET" and cur is not None:
            cur["phases"].append((d["new"], tm, d["frames"], d["open_"]))
            cur["rings"] = d["rings"]
        elif tag == "RCLR" and cur is not None:
            cur["end"] = tm
            cur["aborted"] = (d["ph"] < 3)
            cur = None
    return out


def load_osc(path):
    if not path or not os.path.isfile(path):
        return []
    for enc in ("gbk", "utf-8"):
        try:
            rows = list(csv.DictReader(io.open(path, encoding=enc, errors="replace")))
            return [dict(cm=int(float(r["car_ms"])), dev=int(float(r["ch0"])),
                         turn=int(float(r["ch2"])), base=int(float(r["ch6"])),
                         la_src=int(float(r["ch11"]))) for r in rows]
        except (UnicodeDecodeError, KeyError, ValueError):
            continue
    return []


def seg(osc, lo, hi):
    return [r for r in osc if lo <= r["cm"] <= hi]


def fmt(v, n=1):
    return ("%%.%df" % n) % v if isinstance(v, float) else str(v)


def main():
    print("%-22s %4s %3s %4s %8s %8s %8s %8s" % (
        "版本(日志)", "窗口", "假", "走完", "ENTRY|turn|", "峰值", "环岛la_src=0", "出环最低base"))
    print("-" * 96)
    for label, sfile, ofile in RUNS:
        ev = parse_serial(os.path.join(LOGS, sfile))
        ws = windows(ev)
        osc = load_osc(os.path.join(LOGS, ofile) if ofile else None)
        if not ws:
            print("%-22s  (无环岛窗口)" % label)
            continue
        fake = sum(1 for w in ws if w["aborted"])
        done = sum(1 for w in ws if (not w["aborted"]))

        entry_turns, src_zero, min_base = [], [], []
        for w in ws:
            if w["aborted"]:
                continue
            # ENTRY 段 = 进入 ENTRY 的时刻 -> 进入 INSIDE 的时刻
            t_entry = t_inside = None
            for ph, tm, fr, op in w["phases"]:
                if ph == 3:
                    t_entry = tm
                if ph == 4:
                    t_inside = tm
            if osc and t_entry and t_inside and t_inside > t_entry:
                rows = seg(osc, t_entry, t_inside)
                if rows:
                    entry_turns += [abs(r["turn"]) for r in rows]
            if osc:
                rows = seg(osc, w["start"], w["end"] or (w["start"] + 15000))
                if rows:
                    src_zero.append(100.0 * sum(1 for r in rows if r["la_src"] == 0) / len(rows))
                tail = seg(osc, (w["end"] or w["start"]) - 200, (w["end"] or w["start"]) + 1500)
                if tail:
                    min_base.append(min(r["base"] for r in tail))

        print("%-22s %4d %3d %4d %8s %8s %8s %8s" % (
            label, len(ws), fake, done,
            fmt(sum(entry_turns) / len(entry_turns)) if entry_turns else "—",
            str(max(entry_turns)) if entry_turns else "—",
            ("%.0f%%" % (sum(src_zero) / len(src_zero))) if src_zero else "—",
            str(min(min_base)) if min_base else "—"))
    print("\n口径: 假窗口 = 没进 ENTRY 就被清; ENTRY|turn| 只统计走到 ENTRY 的窗口;")
    print("      环岛la_src=0 = 窗口内 la_src==0 的帧占比(越高说明基础线在环岛里越失效);")
    print("      出环最低base = 窗口结束后 1.5 s 内 base_out x10 的最小值(0 = 停在出口).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
