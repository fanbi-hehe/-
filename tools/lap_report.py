#!/usr/bin/env python3
"""One telemetry CSV -> one report.

Reads a 448-frame telemetry CSV (39/45/46 columns, header-driven) and prints:
  * overall: duration, distance, avg speed, duty headroom
  * sections split by curvature (|curv_d2|): straight / curve / element-ish
  * speed delivery: actual speed vs commanded base_out
  * steering: saturation frames, ratio_raw vs turn (slew), dev peaks
  * perception: la_src mix, dev jumps at source changes, w_fit, w_a
  * flags: non-NORMAL path, faults, limit reasons, open_rows on straights
  * rule-based suggestions (what to change next)

Usage:
  python tools/lap_report.py data/20261129_v546/accept_autola_base20.txt
  python tools/lap_report.py a.csv b.csv --json
"""
import argparse
import json
import os
import sys

try:
    sys.stdout.reconfigure(encoding='utf-8')
except Exception:
    pass

DT = 0.02                 # 50 fps
MM_PER_COUNT = 19.94      # 512-line x1, wheel dia 65 mm -> mm/s per count/20ms
LIMIT_REASON = {0: "NONE", 1: "OUTER", 2: "RECOVERY", 3: "WHITEOUT", 4: "CURVE", 5: "ELEMENT"}
PATH_STATE = {0: "LOST", 1: "NORMAL", 2: "HOLD", 3: "RECOVERY", 4: "WFOL"}
LA_SRC = {0: "INVALID", 1: "BOTH", 2: "SINGLE", 3: "EXTRAP", 4: "WHITEOUT", 5: "ELEMENT"}


def load(path):
    with open(path, "r", encoding="utf-8-sig", errors="replace") as fh:
        lines = [ln.rstrip("\r\n") for ln in fh]
    header = None
    start = 0
    for i, ln in enumerate(lines):
        if ln.startswith("t_ms,") or ln.startswith("t_ms\r"):
            header = ln.split(",")
            start = i + 1
            break
    if header is None:
        raise SystemExit(f"{path}: no t_ms header line")
    idx = {name.strip(): j for j, name in enumerate(header)}

    def get(row, name, default=0.0):
        j = idx.get(name)
        if j is None or j >= len(row):
            return default
        cell = row[j].strip()
        if not cell:
            return default
        try:
            return float(cell)
        except ValueError:
            return default

    rows = []
    for ln in lines[start:]:
        if not ln.strip():
            continue
        r = ln.split(",")
        if len(r) < 8:
            continue
        rows.append({
            "t": get(r, "t_ms") / 1000.0,
            "dev": get(r, "dev"),
            "dev_raw": get(r, "dev_raw"),
            "trend": get(r, "trend"),
            "turn": get(r, "turn_milli"),
            "base_out": get(r, "base_out_x10") / 10.0,
            "ratio_raw": get(r, "ratio_raw"),
            "speed_l": get(r, "speed_l_x10") / 10.0,
            "speed_r": get(r, "speed_r_x10") / 10.0,
            "duty_l": get(r, "duty_l"),
            "duty_r": get(r, "duty_r"),
            "limit": int(get(r, "limit_reason")),
            "la": get(r, "lookahead_row"),
            "path": int(get(r, "path_state")),
            "la_src": int(get(r, "la_src")),
            "w_fit": get(r, "w_fit"),
            "w_a": get(r, "w_a"),
            "open_rows": get(r, "open_rows"),
            "open_pct": get(r, "open_pct"),
            "d2": get(r, "curv_d2"),
            "dt": get(r, "frame_dt_ms", DT * 1000.0) / 1000.0,
            "fault": int(get(r, "fault")),
        })
    return rows


def speed_ms(r):
    return (r["speed_l"] + r["speed_r"]) / 2.0 * MM_PER_COUNT / 1000.0


def pct(values, p):
    if not values:
        return 0.0
    s = sorted(values)
    k = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
    return s[k]


def analyse(rows):
    n = len(rows)
    t = n * DT
    dist = sum(speed_ms(r) * DT for r in rows)
    avg = dist / t if t else 0.0

    # section split by curvature: |d2| <= 4 straight, > 8 curve, else transition
    secs = {"straight": [], "curve": [], "trans": []}
    for r in rows:
        d = abs(r["d2"])
        key = "straight" if d <= 4 else ("curve" if d > 8 else "trans")
        secs[key].append(r)

    def sec_stats(rs):
        if not rs:
            return None
        tt = len(rs) * DT
        dd = sum(speed_ms(x) * DT for x in rs)
        return {
            "frames": len(rs),
            "time_s": round(tt, 2),
            "dist_m": round(dd, 2),
            "avg_ms": round(dd / tt, 3) if tt else 0.0,
            "dev_mean": round(sum(x["dev"] for x in rs) / len(rs), 1),
            "dev_p95": round(abs(pct([x["dev"] for x in rs], 95)), 1),
            "turn_sat": sum(1 for x in rs if abs(x["turn"]) >= 295),
        }

    sat = sum(1 for r in rows if abs(r["turn"]) >= 295)
    non_normal = sum(1 for r in rows if r["path"] != 1)
    single = sum(1 for r in rows if r["la_src"] == 2)
    invalid = sum(1 for r in rows if r["la_src"] == 0)
    src_changes = 0
    jump_at_change = []
    for i in range(1, n):
        if rows[i]["la_src"] != rows[i - 1]["la_src"]:
            src_changes += 1
            jump_at_change.append(abs(rows[i]["dev"] - rows[i - 1]["dev"]))
    slew_gap = [abs(r["ratio_raw"] - r["turn"]) for r in rows]
    delivery = []
    for r in rows:
        if r["base_out"] > 1.0:
            delivery.append(speed_ms(r) / (r["base_out"] * 0.02))
    open_on_straight = sum(1 for r in secs["straight"] if r["open_rows"] > 0)
    wfits = [r["w_fit"] for r in rows if r["w_fit"] > 0]
    faults = sum(1 for r in rows if r["fault"] != 0)
    duty_max = max(max(r["duty_l"], r["duty_r"]) for r in rows)

    return {
        "frames": n,
        "time_s": round(t, 2),
        "dist_m": round(dist, 2),
        "avg_speed_ms": round(avg, 3),
        "sections": {k: sec_stats(v) for k, v in secs.items()},
        "turn_saturation_frames": sat,
        "non_normal_pct": round(100.0 * non_normal / n, 1),
        "single_src_pct": round(100.0 * single / n, 1),
        "invalid_src_pct": round(100.0 * invalid / n, 1),
        "src_changes": src_changes,
        "dev_jump_at_src_change_mean": round(sum(jump_at_change) / len(jump_at_change), 1) if jump_at_change else 0.0,
        "slew_active_frames": sum(1 for g in slew_gap if g > 20),
        "delivery_ratio": round(sum(delivery) / len(delivery), 3) if delivery else 0.0,
        "w_fit_mean": round(sum(wfits) / len(wfits), 1) if wfits else 0.0,
        "open_rows_on_straight": open_on_straight,
        "faults": faults,
        "duty_max": int(duty_max),
        "limit_mix": {LIMIT_REASON.get(k, k): sum(1 for r in rows if r["limit"] == k)
                      for k in sorted({r["limit"] for r in rows})},
    }


def advice(a):
    out = []
    if a["turn_saturation_frames"] > 0:
        out.append(f"转向打满 {a['turn_saturation_frames']} 帧：先查前瞻（`[` 减行）或先开曲率前馈 kc，别急着加 Kd")
    if a["avg_speed_ms"] < 0.38:
        out.append("平均速度偏低：查 limit 分布，是外轮饱和/元素降速还是 base 本身没给够")
    if a["delivery_ratio"] and a["delivery_ratio"] < 0.85:
        out.append(f"速度兑现 {a['delivery_ratio']:.2f}：duty 是否顶到 9000+（打滑/电机弱），或 PI 在前馈不足")
    if a["dev_jump_at_src_change_mean"] > 8:
        out.append(f"单/双边切换处 dev 平均跳 {a['dev_jump_at_src_change_mean']} px：补线依赖重，先降单边占比再看 kc")
    if a["single_src_pct"] > 45:
        out.append(f"单边估计 {a['single_src_pct']}%：弯里出画面/贴边多，检查机位、`a=1390`、开口阈值")
    if a["slew_active_frames"] > 10:
        out.append(f"斜率限幅生效 {a['slew_active_frames']} 帧：ratio_raw 与 turn 差得多，slew=0.07 成了瓶颈")
    if a["w_fit_mean"] and a["w_fit_mean"] < 70:
        out.append(f"宽度拟合合格率 {a['w_fit_mean']}%：分割/阈值偏，或 28 cm 机位 `a` 需复核")
    if a["open_rows_on_straight"] > 0:
        out.append(f"直道有 {a['open_rows_on_straight']} 帧 open_rows>0：疑假开口（弯道弦长/贴边），元素判据会误触发")
    if a["non_normal_pct"] > 5:
        out.append(f"非 NORMAL {a['non_normal_pct']}%：看 path_state 分布，是丢线还是 HOLD")
    if a["faults"]:
        out.append(f"故障 {a['faults']} 帧：优先查视觉超时/堵转")
    if not out:
        out.append("数据干净：可以在这个档位上继续加 base 或改前瞻")
    return out


def report(path, a):
    print(f"\n=== {os.path.basename(path)} ===")
    print(f"时长 {a['time_s']} s，路程 {a['dist_m']} m，平均 {a['avg_speed_ms']} m/s"
          f"（{a['frames']} 帧）")
    print("分段（按 |curv_d2|）：")
    for name, label in (("straight", "直道"), ("trans", "过渡"), ("curve", "弯道")):
        s = a["sections"][name]
        if s:
            print(f"  {label}: {s['frames']} 帧 / {s['time_s']} s / {s['dist_m']} m / "
                  f"平均 {s['avg_ms']} m/s / dev 均值 {s['dev_mean']} / p95 {s['dev_p95']} / "
                  f"打满 {s['turn_sat']} 帧")
    print(f"速度兑现 {a['delivery_ratio']:.2f}，duty 峰 {a['duty_max']}，w_fit {a['w_fit_mean']}%")
    print(f"转向打满 {a['turn_saturation_frames']} 帧，斜率限幅生效 {a['slew_active_frames']} 帧")
    print(f"la_src：单边 {a['single_src_pct']}% / 不可信 {a['invalid_src_pct']}% / 切换 {a['src_changes']} 次"
          f"（切换处 dev 平均跳 {a['dev_jump_at_src_change_mean']} px）")
    print(f"非 NORMAL {a['non_normal_pct']}%，limit 分布 {a['limit_mix']}，故障 {a['faults']} 帧")
    print("建议：")
    for line in advice(a):
        print(f"  - {line}")


def main():
    ap = argparse.ArgumentParser(description="448-frame telemetry CSV -> report")
    ap.add_argument("files", nargs="+")
    ap.add_argument("--json", action="store_true", help="print raw metrics as JSON")
    ap.add_argument("--md", metavar="DIR", help="also write report_<name>.md into DIR")
    args = ap.parse_args()
    if args.json:
        print(json.dumps([{"file": f, "metrics": analyse(load(f))} for f in args.files],
                         ensure_ascii=False, indent=2))
        return
    for f in args.files:
        a = analyse(load(f))
        report(f, a)
        if args.md:
            os.makedirs(args.md, exist_ok=True)
            base = os.path.splitext(os.path.basename(f))[0]
            with open(os.path.join(args.md, f"report_{base}.md"), "w", encoding="utf-8") as fh:
                old = sys.stdout
                sys.stdout = fh
                report(f, a)
                sys.stdout = old
            print(f"  (saved {base}.md)\n")


if __name__ == "__main__":
    main()
