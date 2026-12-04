#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""osc_steer_report.py -- 从 wifi_relay 写出的 osc_*.csv 里判"直道摆"是增益还是延迟.

用法:
    python tools/osc_steer_report.py logs/osc_20261204_171230.csv
    python tools/osc_steer_report.py logs/osc_xxx.csv --map ring    # 旧环岛布局
    python tools/osc_steer_report.py logs/osc_xxx.csv --min-seg 20  # 最短直道样本数

通道布局 (LINK_WIFI_OSC_MAP = 1, firmware V5.17 起):
    0 dev            控制输入, 前瞻偏差 px
    1 trend          far_mid-near_mid (横向偏移代理)
    2 turn_milli     实际 ratio x1000 (已过 slew 限幅)  <-- 命令
    3 Kd x10000      4 Kt x10000      5 Kff x10000     <-- 增益, 用来复算 raw 命令
    6 base_out x10   7 speed_l x10    8 speed_r x10    <-- (r-l) = 航向角速度
    9 target_l x10  10 target_r x10  11 duty_l  12 duty_r
   13 frame_dt_ms   14 path_state    15 open_rows

报告里三个关键量:
  * gain  : turn_milli / dev  (每 px 偏差点多少 ratio; 也就是控制器的 P 增益)
  * lag   : 在摆动主频 f0 上, dev 相对 turn_milli 的相位滞后 -- 车+相机+电机的延迟
  * slew  : raw 命令和实际 turn_milli 的差, 判断 slew 限幅有没有咬住

判据: 摆动主频上 |Hc*Hp| ≈ 1 且相位 ≈ -180 度 = 极限环.
      若 lag(f0) 已经 >= 120 度 -> 延迟主导, 只能降增益;
      若 lag(f0) 只有 60~90 度 -> 还有相位裕度, 是增益太高, 降 Kd 立竿见影.
"""

import argparse
import csv
import math
import sys

try:
    sys.stdout.reconfigure(errors="replace")
except Exception:
    pass

CH = {
    "dev": 0, "trend": 1, "turn": 2, "kd": 3, "kt": 4, "kff": 5,
    "base": 6, "sl": 7, "sr": 8, "tl": 9, "tr": 10,
    "dl": 11, "dr": 12, "dt": 13, "path": 14, "open": 15,
}
# 旧环岛布局里只有 dev(0) 和 turn(2) 含义相同, 其余不参与计算
CH_RING = {"dev": 0, "turn": 2}


def fnum(x):
    try:
        return float(x)
    except Exception:
        return 0.0


def load(path, chmap):
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        rd = csv.DictReader(f)
        names = rd.fieldnames or []
        if not names or "ch0" not in names:
            raise SystemExit("不是 osc CSV: %s" % path)
        last = None
        for r in rd:
            pc = int(fnum(r.get("pc_ms", 0)))
            car = int(fnum(r.get("car_ms", 0)))
            # pc_ms 是 PC 侧的到达时间(ms), 单调; car_ms 只是最近一次心跳里的车侧时间,
            # 1 s 才刷新一次, 不能当时间轴用.
            rec = {"t": pc, "car": car, "drop": int(fnum(r.get("drop", 0)))}
            for k, i in chmap.items():
                rec[k] = fnum(r.get("ch%d" % i, 0))
            key = (pc,) + tuple(rec[k] for k in chmap)
            if key == last:
                continue                      # 同一帧被重复写出, 去重
            last = key
            rows.append(rec)
    return rows


def movavg(v, w):
    out = []
    n = len(v)
    for i in range(n):
        a = max(0, i - w // 2)
        b = min(n, i + w // 2 + 1)
        out.append(sum(v[a:b]) / (b - a))
    return out


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else 0.0


def dft_phase(x, ts, f0):
    """返回 (幅值, 相位 rad) of x at f0; ts 秒.

    用 X = (1/n)*sum(x*e^{-j w t}) 的约定: x = A*sin(wt+phi) -> arg(X) = phi - pi/2.
    相位差和 phi 的差不差 90 度都一样, 所以直接用 arg(X)."""
    n = len(x)
    m = sum(x) / n
    c = s = 0.0
    for i in range(n):
        w = 2.0 * math.pi * f0 * ts[i]
        c += (x[i] - m) * math.cos(w)
        s += (x[i] - m) * math.sin(w)
    c /= n
    s /= n
    return math.hypot(c, s), math.atan2(-s, c)


def dominant_freq(x, dt):
    n = len(x)
    m = sum(x) / n
    y = [a - m for a in x]
    best = (0.0, 0.0)
    kmin = max(1, int(0.4 * n * dt))          # 0.4 Hz 以上
    kmax = min(n // 2 - 1, int(8.0 * n * dt))  # 8 Hz 以下
    for k in range(kmin, kmax + 1):
        c = sum(y[i] * math.cos(2 * math.pi * k * i / n) for i in range(n))
        s = sum(y[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
        p = c * c + s * s
        if p > best[1]:
            best = (k / (n * dt), p)
    return best[0]


def segments(rows, min_seg):
    """直道: path==1 且 open_rows==0; ring 布局没有这两列, 就整段当一段."""
    has = all(k in rows[0] for k in ("path", "open"))
    segs = []
    cur = None
    for i, r in enumerate(rows):
        ok = (r["path"] == 1 and r["open"] == 0) if has else True
        if ok:
            cur = [i, i] if cur is None else [cur[0], i]
        else:
            if cur and cur[1] - cur[0] + 1 >= min_seg:
                segs.append(tuple(cur))
            cur = None
    if cur and cur[1] - cur[0] + 1 >= min_seg:
        segs.append(tuple(cur))
    return segs


def report_seg(rows, a, b, has_gain):
    seg = rows[a:b + 1]
    n = len(seg)
    t0 = seg[0]["t"]
    ts = [(r["t"] - t0) / 1000.0 for r in seg]
    dt = (ts[-1] - ts[0]) / (n - 1) if n > 1 and ts[-1] > ts[0] else 0.02
    dev = [r["dev"] for r in seg]
    turn = [r["turn"] for r in seg]

    dev_hp = [d - m for d, m in zip(dev, movavg(dev, 41))]
    turn_hp = [d - m for d, m in zip(turn, movavg(turn, 41))]
    f0 = dominant_freq(dev_hp, dt)

    print("  样本 %d, 时长 %.2f s, dt %.1f ms" % (n, ts[-1], dt * 1000.0))
    print("  dev      mean %+7.1f  pp %5.1f  hp_rms %5.2f px  (min %+.0f max %+.0f)"
          % (sum(dev) / n, max(dev) - min(dev), rms(dev_hp), min(dev), max(dev)))
    print("  turn     mean %+7.1f  pp %5.1f  hp_rms %5.2f     (min %+.0f max %+.0f)"
          % (sum(turn) / n, max(turn) - min(turn), rms(turn_hp), min(turn), max(turn)))

    if rms(dev_hp) < 0.8:
        print("  -> 这段没有可见摆动 (hp_rms < 0.8 px), 跳过相位分析")
        return
    if rms(turn_hp) < 0.3:
        print("  -> 命令通道 turn_milli 没动: 车没在跑(RUN 没开)或这段根本没转向, 跳过相位分析")
        return

    print("  摆动主频 f0 = %.2f Hz  (周期 %.2f s = %.0f 帧)"
          % (f0, 1.0 / f0 if f0 > 0 else 0, (1.0 / f0) / dt if f0 > 0 else 0))

    # 控制器增益: turn/dev 的回归斜率
    md = sum(dev_hp) / n
    mt = sum(turn_hp) / n
    num = sum((d - md) * (t - mt) for d, t in zip(dev_hp, turn_hp))
    den = sum((d - md) ** 2 for d in dev_hp)
    k_ctrl = num / den if den > 1e-9 else 0.0
    var_t = sum((t - mt) ** 2 for t in turn_hp)
    corr_d = num / math.sqrt(den * var_t) if (den > 1e-9 and var_t > 1e-9) else 0.0
    print("  控制器  turn = %+.4f * dev   (即 %.2f ratio-milli / px), corr %.3f"
          % (k_ctrl, k_ctrl, corr_d))

    # 注意: dev 和 turn 是同一时刻的代数关系 (turn = Kd*dev + ...), 它们的相位差
    # 只会量出"控制器"本身 (纯 P 就是 0 度), 量不到车的延迟. 想量延迟必须用一条
    # 因果链: 命令差速 -> 实际差速 (速度环), 这个是真·植物.
    ad, ph_d = dft_phase(dev_hp, ts, f0)
    at, ph_t = dft_phase(turn_hp, ts, f0)
    gain = (at / ad) if ad > 1e-9 else 0.0
    print("  @%.2f Hz:  命令/偏差 = %.1f ratio-milli / px  (控制律是代数关系, 不是延迟)"
          % (f0, gain * 1000.0))

    if has_gain:
        tl = [r["tl"] / 10.0 for r in seg]
        tr = [r["tr"] / 10.0 for r in seg]
        sl = [r["sl"] / 10.0 for r in seg]
        sr = [r["sr"] / 10.0 for r in seg]
        dcmd = [(tl[i] - tr[i]) / 2.0 for i in range(n)]     # 命令差速 (>0 = 向左轮快)
        dmeas = [(sl[i] - sr[i]) / 2.0 for i in range(n)]    # 实际差速 = 航向角速度 x 轴距/2
        dcmd_hp = [a - b for a, b in zip(dcmd, movavg(dcmd, 41))]
        dmeas_hp = [a - b for a, b in zip(dmeas, movavg(dmeas, 41))]
        ac, ph_c = dft_phase(dcmd_hp, ts, f0)
        am, ph_m = dft_phase(dmeas_hp, ts, f0)
        sl_lag = math.degrees(ph_m - ph_c)
        sl_lag = (sl_lag + 180.0) % 360.0 - 180.0
        print("  速度环 @f0: 差速跟随 %.2f (%+.0f%%), 滞后 %+6.1f 度  (命令差速 rms %.2f, 实际 %.2f)"
              % ((am / ac) if ac > 1e-9 else 0.0,
                 ((am / ac) - 1.0) * 100.0 if ac > 1e-9 else 0.0,
                 sl_lag, rms(dcmd_hp), rms(dmeas_hp)))
        print("     速度单位: base_out %.1f, 左右轮 %.1f / %.1f, |target-speed| 均值 %.1f"
              % (sum(r["base"] for r in seg) / n / 10.0,
                 sum(sl) / n, sum(sr) / n,
                 sum(abs(tl[i] - sl[i]) for i in range(n)) / n))
        fdt = (sum(r["dt"] for r in seg) / n / 1000.0) if "dt" in seg[0] else 0.020
        if fdt < 0.002 or fdt > 0.060:
            fdt = 0.020
        tot = -90.0 + sl_lag - 360.0 * f0 * fdt
        tot = (tot + 360.0) % 360.0 - 180.0
        print("     环路估计: 积分器 -90 + 速度环 %+.0f + 相机采样 %.0f = %+.0f 度 (极限环要 -180)"
              % (sl_lag, 360.0 * f0 * fdt, tot))
        if abs(tot + 180.0) <= 40.0:
            print("     -> 对得上, f0 就是环路穿越点: 是闭环自己起振")
        else:
            print("     -> 对不上: %.2f Hz 不是环路穿越点, 这个摆另有来源" % f0)

    if has_gain:
        kd = [r["kd"] / 10000.0 for r in seg]
        kt = [r["kt"] / 10000.0 for r in seg]
        kff = [r["kff"] / 10000.0 for r in seg]
        trend = [r["trend"] for r in seg]
        raw = [(kd[i] * dev[i] + (kt[i] + kff[i]) * trend[i]) * 1000.0 for i in range(n)]
        raw_hp = [d - m for d, m in zip(raw, movavg(raw, 41))]
        res_hp = [a - b for a, b in zip(raw_hp, turn_hp)]
        res_max = max(abs(x) for x in res_hp)
        print("  Kd %.4f  Kt %.4f  Kff %.4f  (均值)"
              % (sum(kd) / n, sum(kt) / n, sum(kff) / n))
        print("  raw 命令 mean %+7.1f  pp %5.1f | (raw-turn) 交流残差 max %.1f = 满量程的 %.1f%%"
              % (sum(raw) / n, max(raw) - min(raw), res_max, res_max / 300.0 * 100.0))
        if res_max > 15.0:
            print("  -> slew 限幅在咬 (残差 >5%% 满量程), 命令被削, 会额外制造相位滞后")
        else:
            print("  -> slew 没咬 (残差 <=5%% 满量程), 命令 = 原始计算, 可以排除限幅")

        tr_hp = [d - m for d, m in zip(trend, movavg(trend, 41))]
        print("  trend    hp_rms %5.2f  vs dev hp_rms %5.2f  -> trend 贡献仅 Kt+Kff=%.4f x trend"
              % (rms(tr_hp), rms(dev_hp), sum(kt) / n + sum(kff) / n))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--map", choices=("steer", "ring"), default="steer")
    ap.add_argument("--min-seg", type=int, default=30)
    ap.add_argument("--start", default=None, help="只看这段时间, HH:MM:SS (本机时间)")
    ap.add_argument("--end", default=None, help="同上, 结束时间 HH:MM:SS")
    a = ap.parse_args()

    chmap = CH if a.map == "steer" else CH_RING
    rows = load(a.csv, chmap)
    if not rows:
        raise SystemExit("CSV 里没有数据")

    if a.start or a.end:
        import datetime

        def parse_sec(s):
            f = [float(x) for x in s.split(":")]
            return int(f[0]) * 3600 + int(f[1]) * 60 + int(f[2])

        def sec_of(pc):
            d = datetime.datetime.fromtimestamp(pc / 1000.0)
            return d.hour * 3600 + d.minute * 60 + d.second

        t0 = parse_sec(a.start) if a.start else -1
        t1 = parse_sec(a.end) if a.end else 10 ** 9
        keep = [r for r in rows if t0 <= sec_of(r["t"]) <= t1]
        if not keep:
            raise SystemExit("时间窗内没有样本 (%s..%s)" % (a.start, a.end))
        print("时间窗 %s..%s: %d / %d 样本" % (a.start, a.end, len(keep), len(rows)))
        rows = keep

    span = (rows[-1]["t"] - rows[0]["t"]) / 1000.0
    print("文件 %s" % a.csv)
    print("样本 %d, 跨度 %.1f s, 平均 %.1f Hz, drop %d"
          % (len(rows), span, len(rows) / span if span > 0 else 0,
             sum(r.get("drop", 0) for r in rows)))
    segs = segments(rows, a.min_seg)
    print("直道段(path=1 且 open_rows=0, >=%d 样本): %d 段" % (a.min_seg, len(segs)))
    if not segs:
        print("没有直道段 -- 要么没跑直道, 要么 path/open 通道被别的布局占着")
        return
    for k, (x, y) in enumerate(segs[:8], 1):
        print("\n[直道 %d] 样本 %d..%d" % (k, x, y))
        report_seg(rows, x, y, a.map == "steer")
    if len(segs) > 8:
        print("\n(还有 %d 段没打印)" % (len(segs) - 8))


if __name__ == "__main__":
    main()
