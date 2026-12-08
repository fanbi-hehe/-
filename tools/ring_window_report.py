#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_window_report.py -- 从 wifi_relay 的串口日志里还原"环岛窗口"清单。

解决的问题：上车跑完只知道"弯里乱、出环飘"，说不清到底触发了几个窗口、几个是假的、
真的那几个每相位多少帧、偏置多少。

日志行（见 code/link_wifi.c 的头注释）：
  RSET,<t_ms>,<new>,<old>,<rings>,<frames>,<valley>,<jL>,<jR>,<mL>,<mR>,<off>,<open>,<wfit>,<bias>,<bl>,<br>
       new/old = 相位号；frames = 在**旧相位**里待了多少帧；bias = 读这条时 element_ref 给的偏置
       （实测=旧相位的偏置，所以这里按"进 new 之前那一刻"解释）
  RCLR,<t_ms>,<phase>,<rings>       相位清回 IDLE（= 窗口结束）
  RXM,<t_ms>,<open_rows>,<inside_frames>,<open_rows2>,<?>   白带出环判据命中
  R,<...>                           逐帧状态（只在窗口里打）

用法：
  python tools/ring_window_report.py ..\\logs\\serial_20261208_222459.log
"""
import argparse
import io
import re
import sys

PH = {0: "IDLE", 1: "CONFIRM", 2: "APPROACH", 3: "ENTRY", 4: "INSIDE",
      5: "EXIT1", 6: "EXIT2", 7: "RECOVERY"}


def parse(path):
    t = io.open(path, encoding="utf-8", errors="replace").read().splitlines()
    ev = []
    for ln in t:
        m = re.match(r"\[(\d\d:\d\d:\d\d\.\d+)\]\s+(\w+),(.*)$", ln.strip())
        if not m:
            continue
        ts, tag, rest = m.group(1), m.group(2), m.group(3)
        f = rest.split(",")
        if tag == "RSET":
            ev.append(dict(ts=ts, tag=tag, tm=int(f[0]), new=int(f[1]), old=int(f[2]),
                           rings=int(f[3]), frames=int(f[4]), valley=int(f[5]),
                           jL=int(f[6]), jR=int(f[7]), mL=int(f[8]), mR=int(f[9]),
                           off=int(f[10]), open_=int(f[11]), wfit=int(f[12]),
                           bias=int(f[13]), bl=int(f[14]), br=int(f[15])))
        elif tag == "RCLR":
            ev.append(dict(ts=ts, tag=tag, tm=int(f[0]), ph=int(f[1]), rings=int(f[2])))
        elif tag == "RXM":
            ev.append(dict(ts=ts, tag=tag, tm=int(f[0]), open_=int(f[1]),
                           frames=int(f[2]), a=int(f[3]), b=int(f[4])))
        elif tag == "RVER":
            ev.append(dict(ts=ts, tag=tag, ver=f[0], date=f[1].strip(), time=f[2].strip(),
                           tail=",".join(f[3:])))
    return ev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    a = ap.parse_args()
    ev = parse(a.log)

    ver = [e for e in ev if e["tag"] == "RVER"]
    if ver:
        print("固件: %s %s %s   尾部 %s" % (ver[-1]["ver"], ver[-1]["date"], ver[-1]["time"],
                                        ver[-1]["tail"]))

    windows = []
    cur = None
    for e in ev:
        if e["tag"] == "RSET":
            if e["old"] == 0:
                cur = dict(start=e["tm"], ts=e["ts"], rings=e["rings"], steps=[],
                           aborted=False, rxm=None)
                windows.append(cur)
            if cur is not None:
                cur["steps"].append((e["new"], e["frames"], e["bias"], e["ts"], e["open_"],
                                     e["wfit"], e["bl"], e["br"]))
                cur["rings"] = e["rings"]
        elif e["tag"] == "RCLR":
            if cur is not None:
                cur["end"] = e["tm"]
                cur["final_ph"] = e["ph"]
                cur["aborted"] = (e["ph"] < 3)
                cur = None
        elif e["tag"] == "RXM":
            if cur is not None:
                cur["rxm"] = (e["open_"], e["frames"], e["a"], e["b"])

    print("\n共 %d 个环岛窗口\n" % len(windows))
    real = [w for w in windows if not w["aborted"]]
    fake = [w for w in windows if w["aborted"]]
    print("  走完的: %d   半路清掉的(假触发): %d" % (len(real), len(fake)))

    for i, w in enumerate(windows, 1):
        d = "左" if w["rings"] == 1 else "右"
        dur = (w.get("end", w["start"]) - w["start"]) / 1000.0
        tag = "★真" if not w["aborted"] else "×假"
        print("\n#%d %s %s环  %s 起  持续 %.2f s  %s" % (
            i, tag, d, w["ts"], dur,
            ("结束相位=%s" % PH.get(w.get("final_ph"), "?")) if w.get("end") else "没结束"))
        for (ph, fr, bias, ts, op, wf, bl, br) in w["steps"]:
            print("    -> %-9s %3d 帧   bias=%+4d  开放行=%2d wfit=%3d bl=%2d br=%2d  @%s"
                  % (PH.get(ph), fr, bias, op, wf, bl, br, ts))
        if w.get("rxm"):
            print("    白带判据(RXM): open_rows=%d inside_frames=%d  %d,%d"
                  % w["rxm"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
