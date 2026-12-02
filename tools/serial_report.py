#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""serial_report.py —— 从 DSH 串口转录日志抽 CSV 段，并出现场判据表。

用途：车上按 `Z` 导出的日志全在 DSH 的串口转录里（含二进制帧、p/e 文本），
本工具把 CSV 段抽出来落盘，再按 BASELINE §7 的判据算一遍，省掉手工贴数据。

用法：
  python tools/serial_report.py --logdir "%TEMP%\\dsh-serial" --out data/20261202_基线
  python tools/serial_report.py --out data/xxx data/xxx/*.csv      # 只算已有 CSV
  python tools/serial_report.py --out data/xxx --md data/xxx/report.md
"""
import argparse
import csv
import glob
import io
import os
import re
import sys
from collections import Counter

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

DT = 0.02
MM_PER_COUNT = 19.94

LIMIT = {0: "NONE", 1: "OUTER", 2: "RECOVERY", 3: "WHITEOUT", 4: "CURVE", 5: "ELEMENT"}
PATH = {0: "LOST", 1: "NORMAL", 2: "HOLD", 3: "RECOVERY", 4: "WFOL"}
SRC = {0: "INVALID", 1: "BOTH", 2: "SINGLE", 3: "EXTRAP", 4: "WHITEOUT", 5: "ELEMENT"}

# ---- 判据（BASELINE.md §7 + 两天测试计划 §5）----
CRIT = [
    ("NORMAL 占比", ">=95%", lambda m: m["normal_pct"] >= 95.0),
    ("|dev| 均值", "<=15 px", lambda m: abs(m["dev_mean"]) <= 15.0),
    ("|dev| 峰值", "<=45 px", lambda m: m["dev_absmax"] <= 45.0),
    ("转向打满", "0 帧", lambda m: m["turn_sat"] == 0),
    ("帧间限幅介入", "raw==dev", lambda m: m["dev_raw_extra"] <= 3),
    ("单边补线占比", "<=5%", lambda m: m["single_pct"] <= 5.0),
    ("视觉无效帧", "0", lambda m: m["invalid_n"] == 0),
    ("假开口帧", "0", lambda m: m["open_n"] == 0),
    ("曲率可信", "|d2|>8 <20%", lambda m: m["d2_big_pct"] < 20.0),
    ("故障", "0", lambda m: m["fault_n"] == 0),
]


def fnum(row, key, default=0.0):
    v = row.get(key, "")
    if v in ("", None):
        return default
    try:
        return float(v)
    except ValueError:
        return default


def pctl(xs, p):
    if not xs:
        return 0.0
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(p / 100.0 * (len(s) - 1))))]


def extract(logdir):
    """从串口转录里抽 CSV 段，返回 [(name, header, rows)]"""
    out = []
    for path in sorted(glob.glob(os.path.join(logdir, "*.log"))):
        if path.endswith(".tx.log"):
            continue
        with open(path, "r", encoding="latin-1", errors="replace") as fh:
            lines = fh.read().split("\n")
        stamp = os.path.basename(path).replace(".log", "")
        i, k = 0, 0
        while i < len(lines):
            ln = lines[i].strip("\r")
            if ln.startswith("t_ms,"):
                rows, j = [], i + 1
                while j < len(lines) and re.match(r"^-?\d+,-?\d+,-?\d+", lines[j].strip("\r")):
                    rows.append(lines[j].strip("\r"))
                    j += 1
                if len(rows) >= 50:          # 丢弃历史日志里的单帧残段
                    k += 1
                    out.append((f"{stamp}_seg{k}", ln, rows))
                i = j
            else:
                i += 1
    return out


def load_csv(path):
    with open(path, newline="", encoding="utf-8", errors="replace") as fh:
        rd = csv.DictReader(fh)
        return list(rd)


def metrics(rows):
    n = len(rows)
    t = [fnum(r, "t_ms") for r in rows]
    dev = [fnum(r, "dev") for r in rows]
    devr = [fnum(r, "dev_raw") for r in rows]
    turn = [fnum(r, "turn_milli") for r in rows]
    rat = [fnum(r, "ratio_raw") for r in rows]
    base = [fnum(r, "base_out_x10") / 10.0 for r in rows]
    la = [fnum(r, "lookahead_row") for r in rows]
    d2 = [fnum(r, "curv_d2") for r in rows]
    src = [int(fnum(r, "la_src")) for r in rows]
    path = [int(fnum(r, "path_state")) for r in rows]
    lim = [int(fnum(r, "limit_reason")) for r in rows]
    openr = [fnum(r, "open_rows") for r in rows]
    conf = [fnum(r, "confidence") for r in rows]
    wfit = [fnum(r, "w_fit") for r in rows]
    wr = [fnum(r, "white_rows") for r in rows]
    dt = [fnum(r, "frame_dt_ms", DT * 1000) for r in rows]
    duty = [fnum(r, "duty_l") for r in rows] + [fnum(r, "duty_r") for r in rows]
    spd = [(fnum(r, "speed_l_x10") + fnum(r, "speed_r_x10")) / 20.0 for r in rows]
    m = {
        "n": n,
        "t_start": int(t[0]) if t else 0,
        "t_end": int(t[-1]) if t else 0,
        "base_mode": Counter(base).most_common(1)[0][0] if base else 0,
        "base_min": min(base) if base else 0,
        "la_min": min(la) if la else 0,
        "la_max": max(la) if la else 0,
        "la_distinct": len(set(int(x) for x in la)),
        "la_sw": sum(1 for i in range(1, n) if la[i] != la[i - 1]),
        "dev_mean": sum(dev) / n if n else 0,
        "dev_p95": pctl([abs(x) for x in dev], 95),
        "dev_absmax": max(abs(x) for x in dev) if dev else 0,
        "dev_raw_extra": sum(1 for a, b in zip(dev, devr) if abs(a - b) > 1.5),
        "turn_peak": max(abs(x) for x in turn) if turn else 0,
        "turn_sat": sum(1 for x in turn if abs(x) >= 295),
        "ratio_peak": max(abs(x) for x in rat) if rat else 0,
        "slew_gap": sum(1 for a, b in zip(rat, turn) if abs(a - b) > 20),
        "normal_pct": 100.0 * sum(1 for p in path if p == 1) / n if n else 0,
        "single_pct": 100.0 * sum(1 for s in src if s == 2) / n if n else 0,
        "invalid_n": sum(1 for s in src if s == 0),
        "open_n": sum(1 for x in openr if x > 0),
        "open_max": max(openr) if openr else 0,
        "open_pct_max": max(fnum(r, "open_pct") for r in rows) if n else 0,
        "d2_min": min(d2) if d2 else 0,
        "d2_max": max(d2) if d2 else 0,
        "d2_big_pct": 100.0 * sum(1 for x in d2 if abs(x) > 8) / n if n else 0,
        "conf_min": min(conf) if conf else 0,
        "wfit": (sum(x for x in wfit if x > 0) / max(1, sum(1 for x in wfit if x > 0))),
        "wfit_zero": sum(1 for x in wfit if x <= 0),
        "la_top": Counter(int(x) for x in la).most_common(3),
        "d2_d0": sum(1 for x in d2 if abs(x) <= 4),
        "d2_d1": sum(1 for x in d2 if 4 < abs(x) <= 8),
        "d2_d2": sum(1 for x in d2 if 8 < abs(x) <= 13),
        "d2_d3": sum(1 for x in d2 if abs(x) > 13),
        "white_max": max(wr) if wr else 0,
        "dt_max": max(dt) if dt else 0,
        "duty_max": max(duty) if duty else 0,
        "speed_mean": sum(spd) / n * MM_PER_COUNT / 1000.0 if n else 0,
        "limit": dict(Counter(LIMIT.get(x, x) for x in lim)),
        "fault_n": sum(1 for r in rows if fnum(r, "fault") != 0),
    }
    m["delivery"] = m["speed_mean"] / (m["base_mode"] * 0.02) if m["base_mode"] else 0
    return m


def verdict(m):
    out = []
    for name, spec, fn in CRIT:
        out.append((name, spec, fn(m)))
    return out


def render(name, m):
    L = []
    L.append(f"### {name}")
    L.append("")
    L.append(f"窗口 t={m['t_start']}~{m['t_end']} ms，{m['n']} 帧 / {m['n']*DT:.2f} s；"
             f"base 众数 {m['base_mode']:.0f}（最低 {m['base_min']:.0f}）")
    L.append("")
    L.append("| 维度 | 值 |")
    L.append("| --- | --- |")
    L.append(f"| 前瞻行 | {m['la_min']:.0f}~{m['la_max']:.0f}，{m['la_distinct']} 个取值，切换 {m['la_sw']} 次"
             f"{'（`!` 开）' if m['la_distinct'] > 1 else '（固定）'}；分布 {m['la_top']} |")
    L.append(f"| dev | 均值 {m['dev_mean']:+.1f}，p95 {m['dev_p95']:.0f}，峰 {m['dev_absmax']:.0f}；"
             f"限幅介入 {m['dev_raw_extra']} 帧 |")
    L.append(f"| 转向 | turn 峰 {m['turn_peak']:.0f}，打满 {m['turn_sat']} 帧；"
             f"ratio_raw 峰 {m['ratio_peak']:.0f}，斜率限幅卡住 {m['slew_gap']} 帧 |")
    L.append(f"| 速度 | 实测均值 {m['speed_mean']:.3f} m/s，兑现率 {m['delivery']:.2f}，"
             f"duty 峰 {m['duty_max']:.0f} |")
    L.append(f"| 视觉 | NORMAL {m['normal_pct']:.1f}%，单边 {m['single_pct']:.0f}%，"
             f"无效 {m['invalid_n']} 帧，置信度最低 {m['conf_min']:.0f}，w_fit {m['wfit']:.0f}%"
             f"（零值 {m['wfit_zero']} 帧），全白行峰 {m['white_max']:.0f} |")
    L.append(f"| 曲率 | d2 {m['d2_min']:+.0f}~{m['d2_max']:+.0f}；"
             f"\\|d2\\| 分档 ≤4 / 5~8 / 9~13 / >13 = "
             f"{m['d2_d0']} / {m['d2_d1']} / {m['d2_d2']} / {m['d2_d3']} 帧（>8 占 {m['d2_big_pct']:.0f}%） |")
    L.append(f"| 元素 | open_rows>0 {m['open_n']} 帧（最大 {m['open_max']:.0f}，open_pct 最大 {m['open_pct_max']:.0f}%） |")
    L.append(f"| 限速/故障 | {m['limit']}；故障 {m['fault_n']} 帧；帧间隔峰 {m['dt_max']:.0f} ms |")
    L.append("")
    L.append("判据：")
    L.append("")
    L.append("| 项 | 要求 | 实测 | 结果 |")
    L.append("| --- | --- | --- | --- |")
    vals = {
        "NORMAL 占比": f"{m['normal_pct']:.1f}%",
        "|dev| 均值": f"{m['dev_mean']:+.1f}",
        "|dev| 峰值": f"{m['dev_absmax']:.0f}",
        "转向打满": f"{m['turn_sat']}",
        "帧间限幅介入": f"{m['dev_raw_extra']}",
        "单边补线占比": f"{m['single_pct']:.0f}%",
        "视觉无效帧": f"{m['invalid_n']}",
        "假开口帧": f"{m['open_n']}",
        "曲率可信": f"{m['d2_big_pct']:.0f}%",
        "故障": f"{m['fault_n']}",
    }
    for name_, spec, ok in verdict(m):
        L.append(f"| {name_} | {spec} | {vals[name_]} | {'✅' if ok else '❌'} |")
    L.append("")
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csvs", nargs="*", help="已有 CSV；不给则从 --logdir 抽")
    ap.add_argument("--logdir", default=os.path.join(os.environ.get("TEMP", "."), "dsh-serial"))
    ap.add_argument("--out", help="抽出/归拢的 CSV 存放目录")
    ap.add_argument("--md", help="同时写一份 markdown 报告")
    a = ap.parse_args()

    items = []
    if a.csvs:
        for p in a.csvs:
            items.append((os.path.basename(p), load_csv(p)))
    else:
        for name, hdr, rows in extract(a.logdir):
            if a.out:
                os.makedirs(a.out, exist_ok=True)
                dst = os.path.join(a.out, name + ".csv")
                with open(dst, "w", encoding="utf-8", newline="") as fh:
                    fh.write(hdr + "\n" + "\n".join(rows) + "\n")
            items.append((name, load_csv(os.path.join(a.out, name + ".csv")) if a.out
                          else list(csv.DictReader(io.StringIO(hdr + "\n" + "\n".join(rows))))))

    if not items:
        print("没有找到 CSV 段")
        return 1

    buf = [f"# 串口数据判据表（{len(items)} 段）", ""]
    for name, rows in items:
        if not rows:
            continue
        m = metrics(rows)
        text = render(name, m)
        print(text)
        buf.append(text)

    if a.md:
        os.makedirs(os.path.dirname(a.md), exist_ok=True)
        with open(a.md, "w", encoding="utf-8") as fh:
            fh.write("\n".join(buf))
        print(f"\n(报告已写入 {a.md})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
