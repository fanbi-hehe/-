#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_scoreboard_today.py -- 今天所有实车日志的环岛表现打分，用来确定"今天最好的环岛"。

指标（按环岛窗口统计）：
  * 窗口数 / 走完数 / 假锁定数 / 没进 ENTRY 数
  * INSIDE 帧数中位数（按方向）：右环健康区间 ~250~400，左环 ~180~260
  * 走完率、没进率
"""
import glob
import io
import os
import re
import statistics
import sys

LOGS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "logs")


def parse(path):
    txt = io.open(path, encoding="utf-8", errors="replace").read().splitlines()
    ver = None
    cur = None
    wins = []
    for line in txt:
        m = re.search(r"RVER,V5\.32,\w+ +\d+ \d+,(\d\d:\d\d:\d\d)", line)
        if m and ver is None:
            ver = m.group(1)
        m = re.match(r"\[(\d\d:\d\d:\d\d\.\d+)\]\s+(RSET|RCLR),(\d+),(.*)$", line.strip())
        if not m:
            continue
        tag = m.group(2)
        f = m.group(4).split(",")
        if tag == "RSET":
            new, old, rings, fr = int(f[0]), int(f[1]), int(f[2]), int(f[3])
            if old == 0:
                cur = dict(dir=rings, ent=None, ins=None, done=False)
                wins.append(cur)
            elif cur is not None:
                if new == 4:
                    cur["ent"] = fr
                if new == 5:
                    cur["ins"] = fr
        elif tag == "RCLR" and cur is not None:
            cur["done"] = True
            cur = None
    ok = 0
    fake = 0
    noent = 0
    ins_l = []
    ins_r = []
    for w in wins:
        if w["ent"] is None:
            fake += 1
            continue
        if w["ins"] is None:
            noent += 1
            continue
        ok += 1
        (ins_l if w["dir"] == 1 else ins_r).append(w["ins"])
    return dict(ver=ver, n=len(wins), ok=ok, fake=fake, noent=noent,
                ins_l=ins_l, ins_r=ins_r)


def main():
    rows = []
    for p in sorted(glob.glob(os.path.join(LOGS, "serial_20261210_*.log"))):
        r = parse(p)
        if r["n"] == 0:
            continue
        r["file"] = os.path.basename(p)[7:19]
        rows.append(r)
    print("%-15s %-9s %4s %4s %4s %5s   %-16s %-16s" %
          ("日志", "固件", "窗口", "走完", "假锁", "没进", "左 INSIDE 中位(帧)", "右 INSIDE 中位(帧)"))
    for r in rows:
        ml = int(statistics.median(r["ins_l"])) if r["ins_l"] else 0
        mr = int(statistics.median(r["ins_r"])) if r["ins_r"] else 0
        print("%-15s %-9s %4d %4d %4d %5d   %-16s %-16s" %
              (r["file"], r["ver"] or "?", r["n"], r["ok"], r["fake"], r["noent"],
               ("%d (n=%d)" % (ml, len(r["ins_l"]))) if r["ins_l"] else "-",
               ("%d (n=%d)" % (mr, len(r["ins_r"]))) if r["ins_r"] else "-"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
