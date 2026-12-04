#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cross_report.py -- 十字数据当场自查 / 离线判读。

用途
    跑完一趟、按 Z 导出 46 列 CSV（或直接给中继落盘的 serial_*.log），当场回答三个问题：
      1) 这趟到底有没有抓到十字？（开口窗口在哪、多长、gap_lo 怎么走）
      2) 十字里车有没有被判成 LOST / 被压速度 / 打满方向？
      3) 数据够不够用？（448 帧有没有覆盖"看到口 -> 口到脚下 -> 出十字"）

数据来源
    A. control_log_dump() 打印的 CSV（control.c:1402 表头，46 列）
       - 直接存成 .csv，或
       - 落在带 [pc_ms] 前缀的中继日志 logs/serial_*.log 里（本脚本自动剥前缀）
    B. 可叠加 --frames 指向中继落的 frames/<session>/ 目录，检查帧率与时间覆盖

    一个 serial log 里可以有多次 Z 导出（每次都从 "t_ms,dev,..." 表头开始）。
    本脚本按表头切块，逐块报告；块首/块尾的中继 [pc_ms] 也打出来，用来和帧文件名对齐。

用法
    python tools/cross_report.py logs/serial_20261204_210000.log
    python tools/cross_report.py data/20261204_十字/v_01.csv --frames frames/20261204_205900_01
    python tools/cross_report.py logs/serial_xxx.log --dump          # 逐帧打印十字窗口
    python tools/cross_report.py logs/serial_xxx.log --save out.csv  # 把剥完前缀的 CSV 存出来

判据（2026-12-04 先给一套保守值，等真数据再定）
    触发窗口：open_rows >= 4 或 cross_gap_len >= 3 的连续段（允许中间断 1 帧），长度 >= 3 帧
    合格：至少 1 段；段内 cross_gap_len 峰值 >= 5；段长 0.15~2.0 s
    不合格：全程没有窗口（说明这趟没进十字 / 或开口根本没被算出来）

注意
    - 本脚本只读 CSV，不读图像。几何行号、白带宽度、十字形状要用 tools/track_port.py
      或 tools/csim.py 回放 PGM 才能看到。
    - t_ms 是"本次 control_start 起算"的车内毫秒，不是墙钟；跨文件对齐用中继的 [pc_ms]
      或 osc CSV 的 pc_ms。
"""

import argparse
import glob
import os
import re
import sys

try:                                  # cp936 控制台/管道下别因为中文 print 抛异常
    sys.stdout.reconfigure(errors="replace")
except Exception:
    pass

PREFIX = re.compile(r"^\[(\d+)\]\s?")
LOG_SIZE = 448

COLS = ("t_ms,dev,trend,turn_milli,base_out_x10,target_l_x10,target_r_x10,"
        "speed_l_x10,speed_r_x10,raw_l,raw_r,duty_l,duty_r,hold_ms,path_state,"
        "confidence,white_rows,fault,limit_reason,lookahead_row,frame_dt_ms,"
        "dev_raw,ratio_raw,w_est,la_src,w_a,w_fit,w_valid,el,open_rows,open_pct,"
        "open_run,ring_phase,ring_up,ring_exit,ring_gap,ring_open,ring_ogap,"
        "ring_oopen,cross,cross_gap_lo,cross_gap_len,cross_slope,open_near,"
        "w_resid,curv_d2").split(",")

EL_STATE = {0: "NONE", 1: "OPEN", 2: "RING"}
EL_TYPE = {0: "-", 1: "CROSS", 2: "RING", 3: "OPEN"}
PATH_STATE = {0: "LOST", 1: "NORMAL", 2: "HOLD", 3: "RECOVERY", 4: "WFOL"}


def load(path):
    """读 CSV / 中继日志 -> [{'rows': [...], 'first_pc': ms|None, 'last_pc': ms|None}]。"""
    if not os.path.isfile(path):
        raise SystemExit("找不到文件: %s" % path)
    blocks = []
    header = None
    cur = None
    skipped = 0
    with open(path, "r", encoding="utf-8-sig", errors="replace") as fh:
        for raw in fh:
            line = raw.rstrip("\r\n")
            m = PREFIX.match(line)
            pc = int(m.group(1)) if m else None
            if m:
                line = line[m.end():]
            if line.startswith("t_ms,"):
                header = [c.strip() for c in line.split(",")]
                cur = dict(rows=[], header=header, first_pc=pc, last_pc=pc)
                blocks.append(cur)
                continue
            if header is None or cur is None:
                continue
            if pc is not None:
                if cur["first_pc"] is None:
                    cur["first_pc"] = pc
                cur["last_pc"] = pc
            parts = line.split(",")
            if len(parts) != len(header):
                skipped += 1
                continue
            try:
                vals = [int(p) for p in parts]
            except ValueError:
                skipped += 1
                continue
            cur["rows"].append(dict(zip(header, vals)))
    if not blocks:
        raise SystemExit("%s 里没有找到 46 列表头（t_ms,dev,trend,...）。"
                         "确认这是 Z 导出的 CSV，且没有在导出过程中被截断。" % path)
    return blocks, skipped


def pick(rows, key, default=0):
    return [r.get(key, default) for r in rows]


def pct(values, p):
    if not values:
        return 0
    s = sorted(values)
    k = int(round((len(s) - 1) * p / 100.0))
    return s[max(0, min(len(s) - 1, k))]


def median(values):
    return pct(values, 50)


def mode(values):
    if not values:
        return None
    counts = {}
    for v in values:
        counts[v] = counts.get(v, 0) + 1
    return max(counts.items(), key=lambda kv: (kv[1], kv[0]))[0]


def segments(flags, gap=1, min_len=3):
    """布尔序列切段：允许中间断 gap 帧。返回 [(i0, i1)]（含端点）。"""
    out = []
    start = last = None
    for i, f in enumerate(flags):
        if not f:
            continue
        if start is None:
            start = last = i
        elif i - last <= gap + 1:
            last = i
        else:
            if last - start + 1 >= min_len:
                out.append((start, last))
            start = last = i
    if start is not None and last - start + 1 >= min_len:
        out.append((start, last))
    return out


def dist_mm(rows):
    """两侧实测轮速对时间积分（mm）。speed_*_x10 单位 0.1 mm/s。"""
    total = 0.0
    last_t = None
    for r in rows:
        t = r["t_ms"]
        if last_t is not None:
            dt = t - last_t
            if 0 < dt <= 200:
                v = (r["speed_l_x10"] + r["speed_r_x10"]) * 0.05      # mm/s
                total += v * dt / 1000.0
        last_t = t
    return total


def el_bits(v):
    return dict(state=v & 3, type=(v >> 2) & 3, side=((v >> 4) & 3) - 1,
                active=(v >> 6) & 1, white=(v >> 7) & 1)


def cross_bits(v):
    return dict(phase=v & 3, type=(v >> 2) & 3, exit_ok=(v >> 4) & 1, path=(v >> 5) & 1)


def describe_block(rows, args, tag):
    t = pick(rows, "t_ms")
    dt = [b - a for a, b in zip(t, t[1:]) if 0 < b - a <= 500]
    span = t[-1] - t[0]
    print("行数      : %d %s" % (len(rows), "（缓冲已满）" if len(rows) >= LOG_SIZE else "（缓冲未满/导出偏早）"))
    print("时间跨度  : %.0f ms（t_ms %d -> %d），帧间隔中位 %s ms"
          % (span, t[0], t[-1], median(dt) if dt else "?"))

    base = [r["base_out_x10"] / 10.0 for r in rows]
    la = pick(rows, "lookahead_row")
    src = pick(rows, "la_src")
    wfit = pick(rows, "w_fit")
    faults = sum(1 for r in rows if r.get("fault", 0) != 0)
    ps = pick(rows, "path_state")
    print("base_out  : 中位 %.1f  最小 %.1f  最大 %.1f" % (median(base), min(base), max(base)))
    print("前瞻行    : 众数 %s  范围 %d~%d" % (mode(la), min(la), max(la)))
    print("la_src    : " + "  ".join("src%d=%d%%" % (k, 100 * src.count(k) // len(src))
                                     for k in sorted(set(src))))
    print("w_fit     : 中位 %d  最小 %d（<60 的帧 %d）"
          % (median(wfit), min(wfit), sum(1 for w in wfit if w < 60)))
    print("path_state: " + "  ".join("%s=%d" % (PATH_STATE.get(k, k), ps.count(k))
                                     for k in sorted(set(ps))))
    print("fault 非 0: %d 帧" % faults)

    open_rows = pick(rows, "open_rows")
    gap_len = pick(rows, "cross_gap_len")
    flags = [(o >= 4) or (g >= 3) for o, g in zip(open_rows, gap_len)]
    wins = segments(flags, gap=1, min_len=3)

    print("-" * 78)
    if not wins:
        print("十字窗口  : 0 段 —— 这趟没抓到十字。")
        print("            先查这四件事：")
        print("            1) 车是不是真的从十字中间走过去了（俯拍/地面胶带确认）；")
        print("            2) CSV 是不是在过完十字 8 s 内按的 Z（缓冲只有 448 帧 = 8.96 s）；")
        print("            3) open_rows 峰值 = %d、cross_gap_len 峰值 = %d；"
              % (max(open_rows), max(gap_len)))
        print("               若两者都很小，说明 28 cm 机位的开口判据没认出来（要改判据，不是重跑）；")
        print("            4) 起跑点是不是太远，前段正常车道把十字挤出 448 帧了。")

    for n, (i0, i1) in enumerate(wins, 1):
        seg = rows[i0:i1 + 1]
        st, en = seg[0]["t_ms"], seg[-1]["t_ms"]
        glo = [r["cross_gap_lo"] for r in seg if r["cross_gap_lo"] != 255]
        glo_miss = sum(1 for r in seg if r["cross_gap_lo"] == 255)
        dev = [abs(r["dev"]) for r in seg]
        ddev = [abs(b - a) for a, b in zip(pick(seg, "dev"), pick(seg, "dev")[1:])]
        turn = [abs(r["turn_milli"]) for r in seg]
        lost = sum(1 for r in seg if r["path_state"] == 0)
        el = [el_bits(r["el"]) for r in seg]
        cr = [cross_bits(r["cross"]) for r in seg]
        print("十字窗口%d : t=%d~%d ms（%.2f s，%d 帧，里程 %.0f mm）"
              % (n, st, en, (en - st) / 1000.0, len(seg), dist_mm(seg)))
        print("             open_rows 峰 %d / cross_gap_len 峰 %d / open_pct 峰 %d / open_near 峰 %d"
              % (max(pick(seg, "open_rows")), max(pick(seg, "cross_gap_len")),
                 max(pick(seg, "open_pct")), max(pick(seg, "open_near"))))
        print("             gap_lo %s / slope %d~%d（千分制 px/行）"
              % (("未检出" if not glo else "下沿 %d -> %d（%d 帧没检出下沿）"
                  % (glo[0], glo[-1], glo_miss)),
                 min(pick(seg, "cross_slope")), max(pick(seg, "cross_slope"))))
        print("             cross 相位 %s / 类型 %s / 出口锚点 %s / 路径 %s"
              % (sorted(set(c["phase"] for c in cr)), sorted(set(c["type"] for c in cr)),
                 "有" if any(c["exit_ok"] for c in cr) else "无（虚拟出口）",
                 "有" if any(c["path"] for c in cr) else "无"))
        print("             el: type %s / active %d 帧 / open_white %d 帧"
              % (sorted(set(EL_TYPE.get(e["type"], e["type"]) for e in el)),
                 sum(e["active"] for e in el), sum(e["white"] for e in el)))
        print("             dev: |dev| 均 %.1f 峰 %d，逐帧 |Δdev| p95 %.1f"
              % (sum(dev) / len(dev), max(dev), pct(ddev, 95)))
        print("             turn: |turn| 峰 %d，LOST 帧 %d" % (max(turn), lost))
        if args.dump:
            print("             --- 逐帧（t_ms  cross  gap_lo gap_len slope open near  dev turn path base）---")
            for r in seg:
                c = cross_bits(r["cross"])
                print("             %7d  ph%d/%d   %3d    %3d   %5d  %3d  %3d  %4d %4d  %d   %3.1f"
                      % (r["t_ms"], c["phase"], c["type"], r["cross_gap_lo"],
                         r["cross_gap_len"], r["cross_slope"], r["open_rows"],
                         r["open_near"], r["dev"], r["turn_milli"], r["path_state"],
                         r["base_out_x10"] / 10.0))
    return wins


def main():
    ap = argparse.ArgumentParser(description="十字 CSV 当场自查：开口窗口 / dev / turn / 距离")
    ap.add_argument("path", help="46 列 CSV 或中继 logs/serial_*.log")
    ap.add_argument("--frames", default=None, help="中继落的 frames/<session>/ 目录（可选）")
    ap.add_argument("--dump", action="store_true", help="逐帧打印十字窗口")
    ap.add_argument("--save", default=None, help="把剥完 [pc_ms] 前缀的 CSV 另存一份（只留标准 46 列）")
    args = ap.parse_args()

    blocks, skipped = load(args.path)
    print("文件      : %s" % args.path)
    print("切块      : %d 段%s" % (len(blocks),
                                 "，跳过 %d 行（列数/非数字不符，多半是 printf 被截断）" % skipped
                                 if skipped else ""))

    if args.save:
        with open(args.save, "w", encoding="utf-8", newline="\n") as fh:
            for b in blocks:
                fh.write(",".join(COLS) + "\n")
                for r in b["rows"]:
                    fh.write(",".join(str(r.get(c, 0)) for c in COLS) + "\n")
        print("已另存    : %s" % args.save)

    if args.frames:
        files = sorted(glob.glob(os.path.join(args.frames, "*.pgm")))
        stamps = []
        for f in files:
            m = re.search(r"_(\d{10,})\.pgm$", os.path.basename(f))
            if m:
                stamps.append(int(m.group(1)))
        print("帧目录    : %s，%d 张 PGM" % (args.frames, len(files)))
        if len(stamps) >= 2:
            rate = (len(stamps) - 1) / max(0.001, (stamps[-1] - stamps[0]) / 1000.0)
            print("            文件名时间戳跨度 %.2f s，平均 %.1f fps"
                  % ((stamps[-1] - stamps[0]) / 1000.0, rate))
            print("            （图传约 10 fps：只够定几何，帧级时序一律以 50 Hz 的 CSV 为准）")
    print("=" * 78)

    total = 0
    for k, b in enumerate(blocks, 1):
        if not b["rows"]:
            print("块%d: 空（只有表头）" % k)
            continue
        pc = ""
        if b["first_pc"] and b["last_pc"]:
            pc = "（中继墙钟 %d -> %d ms）" % (b["first_pc"], b["last_pc"])
        print("块%d %s" % (k, pc))
        total += len(describe_block(b["rows"], args, k))
        print("=" * 78)
    print("汇总      : %d 段十字窗口" % total)
    return 0


if __name__ == "__main__":
    sys.exit(main())
