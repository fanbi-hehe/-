#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
csv_verdict.py —— 一条命令把 telemetry.csv 判成"能用/不能用"。

对接 docs/待修改清单.md 的 H 节验收判据：
  1. la_src==2（单边补线）占比 —— 是否比 v5.4.2 基线下降
  2. 单边进入/退出时的 dev 跳变 —— 是否还在 6 px / 42 px 量级
  3. 直道 dev 帧间波动 —— 是否变平
  4. 总转向量 —— 不应变小（变小=补线偏保守，查 a 是否偏小）
  5. w_a / w_fit（V5.4.3 新列）—— a 是否收敛、闸门是否工作

兼容两种 CSV：v5.4.2（无 w_a/w_fit）与 v5.4.3（有）。

用法：
  python tools/csv_verdict.py data/**/telemetry.csv
  python tools/csv_verdict.py --label new new_lap/telemetry.csv --label base data/20261128_20cm标定/*/telemetry.csv
"""

import argparse
import csv
import glob
import os
import statistics as st

PATH_NAME = {0: "LOST", 1: "NORMAL", 2: "HOLD", 3: "RECOVER", 4: "WFOL"}
SRC_NAME = {0: "INVALID", 1: "BOTH", 2: "SINGLE", 3: "EXTRA", 4: "WHITEOUT"}


def load(paths):
    rows = []
    for p in paths:
        with open(p, newline="", encoding="utf-8", errors="replace") as f:
            for r in csv.DictReader(f):
                rows.append(r)
    return rows


def num(r, key, default=None):
    v = r.get(key, "")
    if v is None or v == "":
        return default
    try:
        return int(v)
    except ValueError:
        try:
            return float(v)
        except ValueError:
            return default


def pct(vals, target):
    return 100.0 * sum(1 for v in vals if v == target) / len(vals) if vals else 0.0


def analyse(rows):
    out = {}
    n = len(rows)
    out["n"] = n
    if n == 0:
        return out

    src = [num(r, "la_src", 0) for r in rows]
    out["single_pct"] = pct(src, 2)
    out["both_pct"] = pct(src, 1)
    out["invalid_pct"] = pct(src, 0)

    dev = [num(r, "dev", 0) for r in rows]
    out["dev_med"] = st.median([abs(d) for d in dev])
    out["dev_p90"] = sorted(abs(d) for d in dev)[int(0.9 * (n - 1))]
    out["turn_sum"] = sum(abs(num(r, "turn_milli", 0)) for r in rows) / n

    # 单边进入/退出时的 dev 跳变（用限幅前的 dev_raw）
    jumps_in, jumps_out = [], []
    for a, b in zip(rows, rows[1:]):
        sa, sb = num(a, "la_src", 0), num(b, "la_src", 0)
        da, db = num(a, "dev_raw", num(a, "dev", 0)), num(b, "dev_raw", num(b, "dev", 0))
        if sa == 1 and sb == 2:
            jumps_in.append(abs(db - da))
        elif sa == 2 and sb == 1:
            jumps_out.append(abs(db - da))
    out["jump_in_med"] = st.median(jumps_in) if jumps_in else None
    out["jump_in_p90"] = sorted(jumps_in)[int(0.9 * (len(jumps_in) - 1))] if jumps_in else None
    out["jump_out_med"] = st.median(jumps_out) if jumps_out else None
    out["jump_n"] = len(jumps_in) + len(jumps_out)

    # 直道代理：NORMAL + |turn| < 50 的帧，dev 的帧间差
    dv = [(a, b) for a, b in zip(rows, rows[1:])
          if num(a, "path_state", 1) == 1 and num(b, "path_state", 1) == 1
          and abs(num(a, "turn_milli", 0)) < 50 and abs(num(b, "turn_milli", 0)) < 50]
    if dv:
        dd = [abs(num(b, "dev", 0) - num(a, "dev", 0)) for a, b in dv]
        out["straight_ddev_med"] = st.median(dd)
        out["straight_n"] = len(dd)

    # V5.4.3 新列
    has_wa = any(r.get("w_a", "") not in ("", None) for r in rows)
    out["has_wa"] = has_wa
    if has_wa:
        wa = [num(r, "w_a", 0) for r in rows if num(r, "w_a", 0) > 0]
        fit = [num(r, "w_fit", 0) for r in rows]
        if wa:
            out["a_med"] = st.median(wa)
            out["a_min"], out["a_max"] = min(wa), max(wa)
            out["a_span_pct"] = 100.0 * (out["a_max"] - out["a_min"]) / out["a_med"] if out["a_med"] else 0
        out["fit80_pct"] = 100.0 * sum(1 for f in fit if f >= 80) / n
        out["fit0_pct"] = 100.0 * sum(1 for f in fit if f == 0) / n

    # V5.4.4 元素层新列
    has_el = any(r.get("el", "") not in ("", None) for r in rows)
    out["has_el"] = has_el
    if has_el:
        st_hit = [0, 0, 0]
        active = 0
        orows = []
        opct = []
        alone = 0          # 只有 NORMAL 状态下触发（弯道误触的代理）
        for r in rows:
            el = num(r, "el", 0)
            st_hit[min(2, el & 3)] += 1
            act = (el >> 6) & 1
            active += act
            orows.append(num(r, "open_rows", 0))
            opct.append(num(r, "open_pct", 0))
            if act and num(r, "path_state", 1) == 1 and abs(num(r, "turn_milli", 0)) > 120:
                alone += 1
        out["el_none_pct"] = 100.0 * st_hit[0] / n
        out["el_open_pct"] = 100.0 * st_hit[1] / n
        out["el_ring_pct"] = 100.0 * st_hit[2] / n
        out["el_active_pct"] = 100.0 * active / n
        out["el_hi_turn_pct"] = 100.0 * alone / n
        out["open_rows_med"] = st.median(orows)
        out["open_rows_p90"] = sorted(orows)[int(0.9 * (n - 1))]
        out["open_rows_max"] = max(orows)
        out["open_pct_med"] = st.median(opct)
    return out


def fmt(v, spec="{:.1f}"):
    if v is None:
        return "  --  "
    return spec.format(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+", help="telemetry.csv 路径或通配符")
    ap.add_argument("--label", default=None, help="给这一组起个名字")
    args = ap.parse_args()

    paths = []
    for p in args.csv:
        g = glob.glob(p, recursive=True)
        paths.extend(g if g else [p])
    paths = [p for p in paths if os.path.isfile(p)]
    if not paths:
        print("没有找到 CSV")
        return

    rows = load(paths)
    a = analyse(rows)
    label = args.label or (os.path.basename(os.path.dirname(paths[0])) if len(paths) == 1 else f"{len(paths)} 个文件")

    print(f"== {label} ==   帧数 {a['n']}  文件 {len(paths)}")
    print(f"  la_src 分布      BOTH {fmt(a['both_pct'],'{:.0f}%')}  "
          f"SINGLE {fmt(a['single_pct'],'{:.0f}%')}  INVALID {fmt(a['invalid_pct'],'{:.0f}%')}")
    print(f"  |dev|            中位 {fmt(a['dev_med'])} px   p90 {fmt(a['dev_p90'])} px")
    print(f"  单边进入跳变     中位 {fmt(a['jump_in_med'])} px   p90 {fmt(a['jump_in_p90'])} px"
          f"   （样本 {a['jump_n']}）")
    print(f"  直道帧间 |Δdev|  {fmt(a.get('straight_ddev_med'))} px   （样本 {a.get('straight_n',0)}）")
    print(f"  平均 |turn|      {fmt(a['turn_sum'])}   （总转向量的代理）")
    if a.get("has_wa"):
        print(f"  w_a             中位 {fmt(a.get('a_med'),'{:.0f}')}   "
              f"范围 {a.get('a_min')}~{a.get('a_max')}（跨度 {fmt(a.get('a_span_pct'),'{:.0f}%')}）")
        print(f"  w_fit           ≥80 的帧 {fmt(a.get('fit80_pct'),'{:.0f}%')}   "
              f"=0 的帧 {fmt(a.get('fit0_pct'),'{:.0f}%')}")
    else:
        print("  w_a / w_fit      本文件没有这两列（v5.4.2 格式）")

    if a.get("has_el"):
        print(f"  元素状态         NONE {fmt(a.get('el_none_pct'),'{:.0f}%')}  "
              f"OPEN {fmt(a.get('el_open_pct'),'{:.0f}%')}  RING {fmt(a.get('el_ring_pct'),'{:.0f}%')}"
              f"   （引导生效 {fmt(a.get('el_active_pct'),'{:.0f}%')} 的帧）")
        print(f"  open_rows        中位 {fmt(a.get('open_rows_med'),'{:.0f}')}   "
              f"p90 {fmt(a.get('open_rows_p90'),'{:.0f}')}   最大 {a.get('open_rows_max')}"
              f"   （open_pct 中位 {fmt(a.get('open_pct_med'),'{:.0f}')}）")
        print(f"  大转向时触发     {fmt(a.get('el_hi_turn_pct'),'{:.0f}%')} 的帧"
              f"   （NORMAL + |turn|>120 且引导生效 = 弯道误触的代理）")
    else:
        print("  元素层           本文件没有 el/open_rows 列（V5.4.4 之前）")

    print("\n判据对照：")
    print("  SINGLE 占比   → 应低于 45%（v5.4.2 离线基线）")
    print("  单边进入跳变  → 中位应明显低于 6 px，p90 低于 42 px")
    print("  直道 |Δdev|   → 越小越好，与基线比")
    print("  平均 |turn|   → 不应比基线小（变小说明补线保守、a 偏小）")
    print("  w_a 跨度      → 应 <10%；>20% 说明 a 在同一条赛道上不稳定")
    print("  w_fit=0 的帧  → 高是正常的（十字/环岛开口），但要确认直道上不是 0")
    print("  元素 OPEN 占比 → 整圈 5%~20% 正常；>30% 说明阈值太松（弯道弦长在误触）")
    print("  大转向时触发  → 应接近 0%；明显 >0 就把 ELEMENT_OPEN_ROWS 抬到 6")


if __name__ == "__main__":
    main()
