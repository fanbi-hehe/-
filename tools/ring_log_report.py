#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_log_report.py -- 把 WiFi 中继的 serial_*.log 里的环岛状态机记录读成表。

为什么需要
----------
环岛只有 1~3 s，状态机每 4 帧才打一行 `R,`（相位切换另外打 `RSET,`/`RCLR,`）。
肉眼在 200 行里找"这次到底拐没拐、拐在哪一侧、为什么被清掉"很费时。这个工具把
一次会话里的**每个环岛窗口**切成一段，直接给结论：

  * 相位时间线（CONFIRM/APPROACH/ENTRY/... 各多少帧、什么时候切换）
  * 本侧丢线 bl/br 的"峰值 -> 低点 -> 是否回升"（这是"掠过近口/入环口张开"的判据）
  * bias 有没有真的给过转向量（bias 全程 0 => 车物理上不会拐进环）
  * 断在哪个相位、被哪条判据清掉

日志格式（由 code/element_ref.c 的 EREF_LOG_ENABLE 打，经 0x30 文本通道）
------------
    RSET,ms,new,old,rings,fr,valley,jL,jR,mL,mR,off,open,wfit,bias,bl,br   16 值
    R,ms,ph,rings,fr,valley,jL,jR,mL,mR,off,open,wfit,bias,bl,br          15 值
    RCLR,ms,ph,rings                                                      4 值
    T,ms,drop                                                             心跳
  rings: 1=左环 2=右环    ph: 1 CONFIRM 2 APPROACH 3 ENTRY 4 INSIDE
                              5 EXIT1 6 EXIT2 7 RECOVERY   0 IDLE
  bl/br: 行 20..80 里本侧边线"非实测"的行数（越大 = 本侧看不到边界）

【坑】RSET 行里的 fr 是"切到新相位**之前**那个相位的帧数"，也就是**上一相位**的时长，
      不是新相位的帧数。本工具以前把 fr 直接跟在新相位后面打印，读起来会整体错位一位
      （例：17:28:00 右环真实是 CONFIRM 1 / APPROACH 159 / ENTRY 36 / INSIDE 179 /
      EXIT1 2 / EXIT2 23，旧打印看起来像 ENTRY 159、EXIT2 2）。
      现在 timeline() 用下一行 RSET 的 fr 反推每个相位自己的时长，最后一个相位用
      RCLR 的 ms 或最后一条 R 行的 fr 估算（±4 帧，R 每 4 帧才打一行）。

用法
----
    python tools/ring_log_report.py ../../logs/serial_20261204_212138.log
    python tools/ring_log_report.py ../../logs/serial_*.log --detail
    python tools/ring_log_report.py x.log --csv out.csv     # 逐窗口摘要
"""
import argparse
import glob
import os
import re
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

PHASE = {0: "IDLE", 1: "CONFIRM", 2: "APPROACH", 3: "ENTRY",
         4: "INSIDE", 5: "EXIT1", 6: "EXIT2", 7: "RECOVERY"}
DIRNAME = {1: "左环", 2: "右环"}
NEAR_MOUTH_LOST_TH = 20   # 与 element_ref.h EREF_NEAR_MOUTH_LOST_TH 一致
ENTRY_LOST_TOL = 8        # 与 EREF_ENTRY_LOST_TOL 一致

LINE_RE = re.compile(r"^\[(\d\d:\d\d:\d\d\.\d\d\d)\]\s*([A-Z]+),(.*)$")


def nums(payload):
    """逗号分隔的数字串 -> int 列表。中继文本通道偶尔会把两行接在一起（如 '6T,...'），
    遇到脏字段返回 None，让调用方把整行丢掉，别让一条坏行废掉整份日志。"""
    out = []
    for x in payload.split(","):
        x = x.strip()
        if x == "":
            continue
        try:
            out.append(int(x))
        except ValueError:
            return None
    return out


def parse(path):
    """返回 (windows, heartbeats, misc)。

    windows: list of dict(start_wall, start_ms, rings, phases[(wall,ms,new,old,fr,home)],
                            rows[(wall,ms,ph,fr,home,bias,valley,open,wfit)],
                            cleared(bool), clear_wall, clear_ms, clear_ph)
    """
    windows, beats, misc = [], [], []
    cur = None
    for raw in open(path, "r", encoding="utf-8", errors="replace"):
        raw = raw.rstrip("\r\n")
        m = LINE_RE.match(raw)
        if not m:
            t = raw.split("]")[-1].strip()
            if t and not t.startswith("==="):
                misc.append((raw[1:13] if raw.startswith("[") else "", t))
            continue
        wall, tag, payload = m.group(1), m.group(2), m.group(3)
        v = nums(payload)
        if v is None:
            misc.append((wall, payload[:40]))      # 脏行/拼行，丢弃
            continue
        if tag == "T" and len(v) >= 2:
            beats.append((v[0], v[1]))
            continue
        if tag == "RCLR" and len(v) >= 3:
            if cur is not None:
                cur["cleared"] = True
                cur["clear_wall"] = wall
                cur["clear_ms"] = v[0]
                cur["clear_ph"] = v[1]
                windows.append(cur)
                cur = None
            continue
        if tag == "RSET" and len(v) >= 16:
            ms, new, old, rings, fr = v[0], v[1], v[2], v[3], v[4]
            home = v[14] if rings == 1 else v[15]      # bl 或 br
            if new == 1:                                # CONFIRM = 新窗口
                if cur is not None:                     # 上一个没清算掉的情况
                    windows.append(cur)
                cur = {"start_wall": wall, "start_ms": ms, "rings": rings,
                       "phases": [], "rows": [], "rx": [], "cleared": False,
                       "clear_wall": None, "clear_ms": None, "clear_ph": None}
            if cur is None:
                continue
            # RSET: ...,off,open,wfit,bias,bl,br  => bias 是 v[13]
            cur["phases"].append((wall, ms, new, old, fr, home, v[13]))
            continue
        if tag == "RX" and len(v) >= 6:
            # RX,ms,<5|6>,corner1_row,corner1_col,corner2_row,corner2_col
            if cur is not None:
                cur["rx"].append((wall, v[0], v[1], v[2], v[3], v[4], v[5]))
            continue
        if tag == "R" and len(v) >= 15:
            if cur is None:
                continue
            ph, rings, fr = v[1], v[2], v[3]
            home = v[13] if rings == 1 else v[14]
            cur["rows"].append((wall, v[0], ph, fr, home, v[12], v[4], v[10], v[11]))
    if cur is not None:
        windows.append(cur)
    return windows, beats, misc


def analyse(w):
    """给一个窗口算结论。"""
    rings = w["rings"]
    home_series = [(r[1], r[4], r[0]) for r in w["rows"]]          # (ms, home, wall)
    for ph in w["phases"]:                                         # RSET 那一帧也算
        home_series.append((ph[1], ph[5], ph[0]))
    home_series.sort()
    # 只看 ENTRY 之前的采样：进了环以后的 bl/br 是环内几何，和分析"掠过近口"无关
    entry_ms = None
    for p in w["phases"]:
        if p[2] == 3:
            entry_ms = p[1]
            break
    if entry_ms is not None:
        home_series = [t for t in home_series if t[0] <= entry_ms]
    vals = [h for _, h, _ in home_series]
    phs = [p[2] for p in w["phases"]]
    max_ph = max(phs) if phs else 0

    # 找"本侧丢线连续低于阈值"的那一段 = 正在经过近处出环口（低点）。
    # 注意峰值必须取低点**之前**的最大值：入环口重新张开后 br 会回到甚至超过近口峰值。
    dip_lo = dip_hi = None
    run_lo = 0
    for i, v in enumerate(vals):
        if v < NEAR_MOUTH_LOST_TH:
            if i == 0 or vals[i - 1] >= NEAR_MOUTH_LOST_TH:
                run_lo = i
            if dip_hi is None or i - run_lo + 1 > dip_hi - dip_lo:
                dip_lo, dip_hi = run_lo, i
        # 低点区间右端 = 最后一个连续低值帧
    dip_n = 0
    if dip_lo is not None:
        # 也允许中间有零星高点，统计整段里 <阈值的采样数
        seg = vals[dip_lo:dip_hi + 1]
        dip_n = sum(1 for x in seg if x < NEAR_MOUTH_LOST_TH)
        # 若连续段太短，再退一步找"任意连续 ≥3 个低值"
        if dip_n < 3:
            dip_lo = None
            best = 0
            for i in range(len(vals)):
                c = 0
                for j in range(i, len(vals)):
                    if vals[j] < NEAR_MOUTH_LOST_TH:
                        c += 1
                    else:
                        break
                if c > best:
                    best, dip_lo, dip_hi = c, i, i + c - 1
            dip_n = best if best >= 3 else 0
            if dip_n == 0:
                dip_lo = None

    # 固件在 CONFIRM->APPROACH 切换时把 s_ring_home_lost_peak 清 0，
    # 所以 ENTRY 判据里比的"峰值"只统计 APPROACH 期间的采样，这里对齐口径。
    approach_vals = [r[4] for r in w["rows"] if r[2] == 2]
    approach_vals += [p[5] for p in w["phases"] if p[2] == 2]

    if dip_lo is not None:
        peak = max(vals[:dip_lo + 1]) if dip_lo >= 0 else max(vals)
        dip_min = min(vals[dip_lo:dip_hi + 1])
        reopen = max(vals[dip_hi + 1:]) if dip_hi + 1 < len(vals) else dip_min
        dip_wall = home_series[dip_lo][2]
    else:
        peak = max(vals) if vals else 0
        dip_min = peak
        reopen = peak
        dip_wall = None

    if approach_vals:
        peak = max(approach_vals)          # 和固件 s_ring_home_lost_peak 同口径

    bias_vals = [r[5] for r in w["rows"]] + [p[6] for p in w["phases"]]
    bias_max = max((abs(b) for b in bias_vals), default=0)

    # ENTRY 那一帧的本侧丢线
    entry_home = None
    for p in w["phases"]:
        if p[2] == 3:
            entry_home = p[5]
            break

    end_ms = (w["clear_ms"] if w["cleared"] else
              (w["rows"][-1][1] if w["rows"] else w["start_ms"]))
    dur = (end_ms - w["start_ms"]) / 1000.0
    frames = int(round((end_ms - w["start_ms"]) / 20.0)) + 1      # 50 fps
    return {
        "dir": DIRNAME.get(rings, "?"), "rings": rings,
        "peak": peak, "dip_min": dip_min, "dip_n": dip_n,
        "reopen": reopen, "entry_home": entry_home, "max_ph": max_ph,
        "bias_max": bias_max, "dur": dur, "frames": frames,
        "near_mouth": dip_n >= 3,            # 12 帧@50fps 左右
        "reopened": (reopen + ENTRY_LOST_TOL) >= peak,
        "dip_wall": dip_wall,
    }


def phase_dur(w, i):
    """相位 i 真正持续几帧。

    RSET 的 fr 字段 = 旧相位帧数，所以相位 i 的时长 = 下一行 RSET 的 fr。
    最后一个相位没有下一行：用 RCLR 的 ms 反推，退而求其次用最后一条同相位 R 行的 fr+1。
    """
    ph = w["phases"]
    if i + 1 < len(ph):
        return ph[i + 1][4]
    new, ms = ph[i][2], ph[i][1]
    if w["cleared"] and w["clear_ms"] is not None and w["clear_ms"] >= ms:
        return int(round((w["clear_ms"] - ms) / 20.0))
    last = 0
    for r in w["rows"]:
        if r[2] == new and r[3] > last:
            last = r[3]
    return last + 1 if last else None


def timeline(w):
    out = []
    for i, (wall, ms, new, old, fr, home, bias) in enumerate(w["phases"]):
        dur = phase_dur(w, i)
        out.append("%s@%s(%s帧,bl/br=%d)" % (PHASE.get(new, new), wall[3:],
                                             "?" if dur is None else dur, home))
    if w["cleared"]:
        out.append("RCLR@%s(在相位 %s 被清)" % (w["clear_wall"][3:],
                                                PHASE.get(w["clear_ph"], w["clear_ph"])))
    else:
        out.append("文件结束仍未清")
    return " -> ".join(out)


def verdict(w, a):
    lines = []
    if a["max_ph"] < 3:
        lines.append("没到 ENTRY：没拐进环（最高相位 %s）" % PHASE.get(a["max_ph"], a["max_ph"]))
    else:
        lines.append("到过 %s（给了转向）" % PHASE.get(a["max_ph"], a["max_ph"]))
    if a["bias_max"] == 0:
        lines.append("bias 全程 0 => 车没有环岛转向量，物理上不会拐进环")
    else:
        lines.append("bias 峰值 |%d|" % a["bias_max"])
    side = "bl" if a["rings"] == 1 else "br"
    if a["near_mouth"]:
        seg = "%s 峰值(APPROACH内) %d -> 低点 %d @%s（低点区 %d 个采样）" % (
            side, a["peak"], a["dip_min"], (a["dip_wall"] or "")[3:], a["dip_n"])
    else:
        seg = "%s 峰值 %d，从没降到 %d 以下（=没经过近处出环口）" % (
            side, a["peak"], NEAR_MOUTH_LOST_TH)
    lines.append(seg)
    if a["dip_min"] < a["peak"]:
        lines.append("低点之后%s（回到 %d，峰值 %d，容差 %d）" % (
            "已回升" if a["reopened"] else "没回升", a["reopen"], a["peak"], ENTRY_LOST_TOL))
    if a["entry_home"] is not None:
        lines.append("ENTRY 时 %s=%d（峰值 %d，差 %d）" % (
            side, a["entry_home"], a["peak"], a["peak"] - a["entry_home"]))
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--detail", action="store_true", help="窗口内逐行打 R 表")
    ap.add_argument("--csv", help="把每个窗口的摘要写成 CSV")
    a = ap.parse_args()

    paths = []
    for pat in a.logs:
        paths.extend(sorted(glob.glob(pat)) or [pat])

    if a.csv:
        import csv
        fh = open(a.csv, "w", newline="", encoding="utf-8-sig")
        cw = csv.writer(fh)
        cw.writerow(["log", "start_wall", "dir", "dur_s", "frames", "max_phase",
                     "peak", "dip_min", "dip_samples", "reopen", "entry_home",
                     "bias_max", "cleared", "clear_phase"])

    for p in paths:
        if not os.path.exists(p):
            print("跳过（不存在）: %s" % p)
            continue
        windows, beats, misc = parse(p)
        print("\n== %s" % p)
        drops = [b[1] for b in beats]
        if beats:
            print("   心跳 %d 条，drop max=%d，车 ms %d..%d" % (
                len(beats), max(drops), beats[0][0], beats[-1][0]))
        for tag, txt in misc:
            if txt in ("run", "stop") or txt.startswith("base=") or txt.startswith("overlay"):
                print("   %s %s" % (tag, txt))
        if not windows:
            print("   这一段没有环岛窗口（没锁定过）")
            continue
        for i, w in enumerate(windows, 1):
            aw = analyse(w)
            print("\n   窗口%d  %s(dir=%d)  %s  %.2f s / %d 帧" % (
                i, aw["dir"], aw["rings"], w["start_wall"],
                aw["dur"], aw["frames"]))
            print("     相位: %s" % timeline(w))
            chain = []
            for i in range(len(w["phases"])):
                d = phase_dur(w, i)
                chain.append("%s %s" % (PHASE.get(w["phases"][i][2], "?"),
                                        "?" if d is None else d))
            print("     时长: %s" % " / ".join(chain))
            for line in verdict(w, aw):
                print("     - %s" % line)
            if a.detail and w["rx"]:
                print("       出环角点 RX:  时刻      相位    corner1(行,列)  corner2(行,列)")
                for wall, rms, st, c1r, c1c, c2r, c2c in w["rx"]:
                    print("            %s  %-7s (%3d,%3d)  (%3d,%3d)" % (
                        wall[3:], PHASE.get(st, st), c1r, c1c, c2r, c2c))
            if a.detail:
                print("       R 表: ms      ph       fr  bl/br bias valley open wfit")
                for wall, ms, ph, fr, home, bias, valley, op, wf in w["rows"]:
                    print("            %-8d %-8s %3d %5d %4d %6d %5d %4d" % (
                        ms, PHASE.get(ph, ph), fr, home, bias, valley, op, wf))
            if a.csv:
                clear_ph = PHASE.get(w["clear_ph"], w["clear_ph"]) if w["cleared"] else ""
                cw.writerow([os.path.basename(p), w["start_wall"], aw["dir"],
                             "%.2f" % aw["dur"], aw["frames"],
                             PHASE.get(aw["max_ph"], aw["max_ph"]), aw["peak"],
                             aw["dip_min"], aw["dip_n"], aw["reopen"],
                             aw["entry_home"] if aw["entry_home"] is not None else "",
                             aw["bias_max"], int(w["cleared"]), clear_ph])
    if a.csv:
        fh.close()
        print("\n-> %s" % a.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
