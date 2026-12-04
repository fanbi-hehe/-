#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""element_sim.py -- 元素监督层（V5.14 原型）离线仿真.

设计目标（来自 2026-12-03 的干净图传录像 + docs 里的失败复盘）：
  * 不再用"开口持续多久"分类形状；入口只认**结构失效**的三类硬信号：
      T1 开口带内张开行数够（open_rows/open_near，原来的判据）
      T2 **带内单侧整片贴边**（`clip_l_band`/`clip_r_band`，y∈[20,80] 的行数）
         —— 28 cm 机位下这是最先出现、最可靠的入口信号；现有 `open_rows`
         会漏掉它（右边界已经贴边 109 行时 open_rows 还是 0）。
         注意：不能用固件的 `geom_clip_*_run`，它扫描到 y>81，那里几何必然贴边，
         正常直道也恒 >=20，没有判别力。
      T3 近端整行白化（open_white）—— 十字/环岛"白海"的起点
  * 方向/形状只在**进入瞬间**判一次并锁定：两侧同时贴边 = CROSS；单侧先贴 = RING，
    方向 = 先贴的那一侧。之后不改，避免"开着开着从 CROSS 变 RING"。
  * 执行：CROSS hold_valid=1（保持进入转向），RING hold_valid=0（让单边补线跟岛走）；
    两者都**不许因为 LOST 停车**，速度 95% / 85%。
  * 退出：几何恢复（w_fit 回 70、open_rows<=2、带内贴边<=8 行）连续 N 帧，或超时。

输入：`tools/raw_probe.py` 产出的 CSV（按列名取值）。参数一律用**秒**表示，
按 `--fps` 换算成帧，方便和 50 fps 固件对齐。

用法：
  python tools/element_sim.py data/xxx_raw.csv [more.csv ...] --fps 11
"""
import argparse
import csv
import os
import sys

# ---- 参数（秒 / 阈值；与将来 element.h 的宏一一对应）----
TRIG_OPEN_ROWS = 6
TRIG_OPEN_NEAR = 2
TRIG_CLIP_ROWS = 30         # 带内单侧贴边行数门槛（y in [20,80] 共 61 行）
TRIG_WHITE_ROWS = 6
TRIG_WFIT_INVALID = 55
CONFIRM_S = 0.30            # 连续触发多久才进窗口
EXIT_WFIT = 70
EXIT_OPEN_ROWS = 2
EXIT_CLIP_ROWS = 8
EXIT_CLEAR_S = 0.50         # 几何恢复连续多久算退出
COOLDOWN_S = 0.80
MAX_CROSS_S = 5.0
MAX_RING_S = 12.0                # 单次窗口上限（环岛整圈在低速下约 10~12 s）
CROSS_SCALE = 95
RING_SCALE = 85
CROSS = 1
RING = 2


def num(row, key, default=0):
    v = row.get(key)
    if v in (None, "", "None"):
        return default
    try:
        return int(float(v))
    except ValueError:
        return default


def trigger(row):
    """与 element.c el_invalid_present() 严格一致。"""
    tags = []
    if num(row, "open_rows") >= TRIG_OPEN_ROWS and num(row, "open_near") >= TRIG_OPEN_NEAR:
        tags.append("open")
    if num(row, "open_white") >= TRIG_WHITE_ROWS:
        tags.append("white")
    if (num(row, "w_fit") <= TRIG_WFIT_INVALID
            and (num(row, "lost_l_band") >= TRIG_CLIP_ROWS
                 or num(row, "lost_r_band") >= TRIG_CLIP_ROWS)):
        tags.append("invalid")
    return (len(tags) > 0), tags


def classify(rows, i0, i1):
    """与 element.c el_classify() 一致：两侧都 >=30 且差<=10 -> CROSS。"""
    for k in range(i0, min(i1 + 1, len(rows))):
        r = rows[k]
        ll = num(r, "lost_l_band")
        rr = num(r, "lost_r_band")
        both = ll >= TRIG_CLIP_ROWS and rr >= TRIG_CLIP_ROWS
        diff = abs(ll - rr)
        if both and diff <= 10:
            return CROSS, 0
    ll = num(rows[i1], "lost_l_band")
    rr = num(rows[i1], "lost_r_band")
    return RING, (+1 if rr >= ll else -1)


def simulate(rows, fps):
    confirm_n = max(1, int(round(CONFIRM_S * fps)))
    clear_n = max(1, int(round(EXIT_CLEAR_S * fps)))
    cool_n = max(1, int(round(COOLDOWN_S * fps)))
    max_cross_n = max(2, int(round(MAX_CROSS_S * fps)))
    max_ring_n = max(2, int(round(MAX_RING_S * fps)))

    out = []
    state = "NONE"
    typ = dirn = 0
    since = None
    clear = 0
    confirm = 0
    cool = -1
    for i, r in enumerate(rows):
        hit, tags = trigger(r)
        recovered = (num(r, "w_fit") >= EXIT_WFIT
                     and num(r, "open_rows") <= EXIT_OPEN_ROWS
                     and num(r, "lost_l_band") <= EXIT_CLIP_ROWS
                     and num(r, "lost_r_band") <= EXIT_CLIP_ROWS)
        act = 0
        if state == "NONE":
            if hit and i > cool:
                confirm += 1
                if confirm >= confirm_n:
                    typ, dirn = classify(rows, i - confirm_n + 1, i)
                    state = "ACTIVE"
                    since = i
                    clear = 0
                    confirm = 0
            else:
                confirm = 0
        else:
            clear = clear + 1 if recovered else 0
            max_n = max_cross_n if typ == CROSS else max_ring_n
            if clear >= clear_n or (i - since) >= max_n:
                state = "NONE"
                since = None
                cool = i + cool_n
                typ = dirn = 0
                clear = 0
            else:
                act = 1
        out.append(dict(tags=",".join(tags), active=act, type=typ, dir=dirn,
                        trigger=1 if hit else 0))
    return out


def windows(sim):
    out = []
    start = None
    t = d = 0
    for i, s in enumerate(sim):
        if s["active"] and start is None:
            start = i
            t, d = s["type"], s["dir"]
        if not s["active"] and start is not None:
            out.append((start, i - 1, t, d))
            start = None
    if start is not None:
        out.append((start, len(sim) - 1, t, d))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csvs", nargs="+")
    ap.add_argument("--fps", type=float, default=11.0, help="录像帧率（11 / 12 / 9）")
    ap.add_argument("--csv")
    a = ap.parse_args()

    all_rows = []
    for path in a.csvs:
        rows = list(csv.DictReader(open(path, encoding="utf-8-sig")))
        sim = simulate(rows, a.fps)
        name = os.path.basename(path)
        print("\n== %s  (%d 帧, %.1f s)" % (name, len(rows), len(rows) / a.fps))
        act = sum(s["active"] for s in sim)
        print("  激活 %d 帧 (%.1f%%)" % (act, 100.0 * act / max(1, len(rows))))
        for (lo, hi, t, d) in windows(sim):
            print("   窗口 f%-4s..%-4s  t=%5.1f..%-5.1f s (%3d 帧)  %s dir=%+d" % (
                rows[lo].get("frame"), rows[hi].get("frame"),
                lo / a.fps, hi / a.fps, hi - lo + 1,
                "CROSS" if t == CROSS else "RING", d))
        for r, s in zip(rows, sim):
            r = dict(r)
            r["sim_active"] = s["active"]
            r["sim_type"] = s["type"]
            r["sim_dir"] = s["dir"]
            r["sim_tags"] = s["tags"]
            all_rows.append(r)

    if a.csv:
        keys = list(all_rows[0].keys())
        with open(a.csv, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(all_rows)
        print("\nwrote", a.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
