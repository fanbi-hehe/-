#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_history.py -- 把所有串口日志里的"环岛窗口"横向排一张表，回答"哪一版跑得最好"。

判据（客观，全部来自 RSET/RCLR/RXM）：
  * 假窗口数：RCLR 时相位 < ENTRY（还没进环就被清）
  * 真窗口：走到 EXIT2/RECOVERY
  * 相位链：CONFIRM/APPROACH/ENTRY/INSIDE/EXIT1/EXIT2/RECOVERY 各多少帧
  * 固件：RVER 里的日期+时间（= 那次跑的构建）

用法：
  python tools/ring_history.py ..\\logs\\serial_*.log
"""
import argparse
import glob
import io
import re
import sys

PH = {0: "IDLE", 1: "CONFIRM", 2: "APPROACH", 3: "ENTRY", 4: "INSIDE",
      5: "EXIT1", 6: "EXIT2", 7: "RECOVERY"}
SHORT = ["C", "A", "E", "I", "X1", "X2", "R"]


def parse(path):
    ev = []
    for ln in io.open(path, encoding="utf-8", errors="replace"):
        m = re.match(r"\[(\d\d:\d\d:\d\d\.\d+)\]\s+(\w+),(.*)$", ln.strip())
        if not m:
            continue
        ts, tag, rest = m.group(1), m.group(2), m.group(3)
        f = rest.split(",")
        try:
            if tag == "RSET":
                ev.append(("RSET", ts, dict(tm=int(f[0]), new=int(f[1]), old=int(f[2]),
                                            rings=int(f[3]), frames=int(f[4]),
                                            bias=int(f[13]), open_=int(f[11]),
                                            wfit=int(f[12]))))
            elif tag == "RCLR":
                ev.append(("RCLR", ts, dict(tm=int(f[0]), ph=int(f[1]), rings=int(f[2]))))
            elif tag == "RXM":
                ev.append(("RXM", ts, dict(tm=int(f[0]), open_=int(f[1]), frames=int(f[2]))))
            elif tag == "RVER":
                ev.append(("RVER", ts, dict(ver=f[0], date=f[1].strip(), time=f[2].strip())))
        except (ValueError, IndexError):
            continue
    return ev


def windows(ev):
    out, cur = [], None
    for tag, ts, d in ev:
        if tag == "RSET" and d["old"] == 0:
            cur = dict(ts=ts, rings=d["rings"], steps=[], end=None, fake=False, rxm=None)
            out.append(cur)
        if tag == "RSET" and cur is not None:
            cur["steps"].append((d["new"], d["frames"], d["bias"], d["open_"], d["wfit"]))
            cur["rings"] = d["rings"]
        elif tag == "RCLR" and cur is not None:
            cur["end"] = d["ph"]
            cur["fake"] = (d["ph"] < 3)
            cur = None
        elif tag == "RXM" and cur is not None:
            cur["rxm"] = (d["open_"], d["frames"])
    return out


def chain(w):
    """把 steps 变成 各相位持续帧数（RSET 里 frames = 旧相位的帧数）。"""
    seg = {}
    order = []
    for (new, frames, bias, op, wf) in w["steps"][1:]:
        old = None
        # 找到这条 RSET 的前一条以取 old
        seg_idx = len(order)
        order.append(new)
        if seg_idx:
            seg[order[seg_idx - 1]] = frames
    # 首段（CONFIRM）用第二条 RSET 的 frames
    ch = []
    for i, ph in enumerate(order):
        ch.append("%s%d" % (SHORT[ph - 1], seg.get(ph, 0)))
    return " ".join(ch)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    a = ap.parse_args()

    files = []
    for p in a.logs:
        files += sorted(glob.glob(p))
    rows = []
    for p in files:
        ev = parse(p)
        ver = [d for t, ts, d in ev if t == "RVER"]
        ws = windows(ev)
        if not ws:
            continue
        fake = sum(1 for w in ws if w["fake"])
        done = sum(1 for w in ws if (not w["fake"]) and w["end"] in (5, 6, 7))
        rows.append((p, ver[-1] if ver else None, ws, fake, done))

    print("%-34s %-10s %5s %5s %5s  窗口明细" % ("日志", "固件构建", "窗口", "假", "走完"))
    for p, ver, ws, fake, done in rows:
        v = ("%s %s" % (ver["date"][-6:], ver["time"])) if ver else "?"
        print("%-34s %-10s %5d %5d %5d  %s" % (
            p.split("\\")[-1], v, len(ws), fake, done,
            " | ".join(("假" if w["fake"] else "真") + "(" +
                       ("L" if w["rings"] == 1 else "R") + ")" + chain(w)
                       for w in ws[:4])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
