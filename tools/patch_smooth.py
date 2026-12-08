# -*- coding: utf-8 -*-
"""patch_smooth.py -- 治"弯里不丝滑": 微分项的三个毛刺源

数据 (21:11 A 段, 42~187 s):
  turn 过零 1.1 次/秒; 过零前后 4 帧里三项的平均 |Δ|: P 7.4 / T 3.8 / **D 11.2** (最大 250 = 撞限幅)
  直道上 |D| = 15.4 milli, 和 |P| 14.6 一个量级 -> 直道也在往里灌抖动
  la_src 切换帧的 |Δdev| = 9.15 px, 稳态帧只有 1.32 px -> 每次换源都是一次阶跃

三处修:
  1. la_src 变了一帧之内就把速率跟踪器对齐(rate=0) —— 换源是"测量跳变", 不是车的运动,
     不该让微分项去追它。67 次/77 s 的踢腿就是这样来的。
  2. 速率限幅 250 -> 120 px/s (D 项上限从 104 -> 50 milli)。
  3. D 项本身再过一道 α=0.5 低通(τ≈29 ms), 把速率估计的噪声压掉一半,
     相位代价约 0.2 rad @0.85 Hz。
"""
import io

CR = "\r\n"
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()

pairs = []

# 1) 静态量 + 换源检测
pairs.append((
    "static uint8  ctrl_dev_trk_vld   = 0;                     // 0 = 跟踪器还没吃到第一帧",
    "static uint8  ctrl_dev_trk_vld   = 0;                     // 0 = 跟踪器还没吃到第一帧\r\n"
    "static uint8  ctrl_dev_trk_src   = 0;                     // 上一帧的中线来源(la_src), 换源就重新对齐\r\n"
    "static float  ctrl_dev_rate_term = 0.0f;                  // 速率项(已低通), ratio 单位"))

# 2) 换源对齐 + 限幅
pairs.append((
    """    if(0 == ctrl_dev_trk_vld)
    {
        ctrl_dev_trk_pos  = (float)dev;
        ctrl_dev_trk_rate = 0.0f;
        ctrl_dev_rate_out = 0;
        ctrl_dev_trk_vld  = 1;
        return;
    }""",
    """    /* 2026-12-08: 换源(双边实测 <-> 单边估计)时中线是一次"测量跳变", 实测 9.15 px vs
     * 稳态 1.32 px. 微分项不该去追它 —— 追了就是每 1 s 一次的踢腿(过零处 |ΔD| 最大 250,
     * 是撞限幅造成的). 这里直接把跟踪器对齐到新的 dev, 速率清 0. */
    if((0 == ctrl_dev_trk_vld) || (track_debug_la_src != ctrl_dev_trk_src))
    {
        ctrl_dev_trk_pos  = (float)dev;
        ctrl_dev_trk_rate = 0.0f;
        ctrl_dev_rate_out = 0;
        ctrl_dev_trk_src  = track_debug_la_src;
        ctrl_dev_trk_vld  = 1;
        return;
    }"""))

# 3) 复位时清 src
pairs.append((
    """static void ctrl_dev_rate_reset (void)
{
    ctrl_dev_trk_vld  = 0;""",
    """static void ctrl_dev_rate_reset (void)
{
    ctrl_dev_trk_vld  = 0;
    ctrl_dev_trk_src  = 0;"""))

# 4) 速率项低通
pairs.append((
    """    dev_rate_term = (0 != ctrl_dev_rate_en) ?
                    (ctrl_dev_kp * ctrl_dev_rate_t * (float)ctrl_dev_rate_out) : 0.0f;
    ctrl_dev_rate_milli = ctrl_round_i16(dev_rate_term * 1000.0f);""",
    """    /* 2026-12-08: 速率项自身再低通一次 (α=0.5, τ≈29 ms). 实测直道上 |D| 有 15.4 milli,
     * 和 |P| 14.6 一个量级, 里面基本都是速率估计的噪声; 低通一半, 相位代价约 0.2 rad @0.85 Hz.
     * 关掉 `4` 时也照样跟, 免得再打开时是一次阶跃. */
    {
        float raw = ctrl_dev_kp * ctrl_dev_rate_t * (float)ctrl_dev_rate_out;
        ctrl_dev_rate_term += 0.5f * (raw - ctrl_dev_rate_term);
    }
    dev_rate_term = (0 != ctrl_dev_rate_en) ? ctrl_dev_rate_term : 0.0f;
    ctrl_dev_rate_milli = ctrl_round_i16(dev_rate_term * 1000.0f);"""))

for old, new in pairs:
    old = old.replace("\r\n", "\n").replace("\n", CR)
    new = new.replace("\r\n", "\n").replace("\n", CR)
    if new in t:
        print("  [skip] %r" % old[:40])
        continue
    if t.count(old) != 1:
        raise SystemExit("anchor x%d: %r" % (t.count(old), old[:60]))
    t = t.replace(old, new)
    print("  [ok] %r" % old[:40])

io.open(p, "w", encoding="gbk", newline="").write(t)

# 5) 限幅 250 -> 120
p = "code/control.h"
h = io.open(p, encoding="gbk", newline="").read()
old = "#define CTRL_DEV_RATE_MAX       (250.0f)   /* px/s: 微分输入限幅, 防 la_src 切换的 dev 台阶打飞 */"
new = ("#define CTRL_DEV_RATE_MAX       (120.0f)   /* px/s: 微分输入限幅.\r\n"
       "                                           * 2026-12-08: 250 -> 120. 实测过零处 |ΔD| 最大 250 milli\r\n"
       "                                           * = 撞限幅; 直道摆动峰值速率约 90 px/s, 120 留 30% 余量够用,\r\n"
       "                                           * D 项上限也从 104 降到 50 milli. */")
if new in h:
    print("  [skip] clamp")
else:
    assert h.count(old) == 1, h.count(old)
    h = h.replace(old, new)
    io.open(p, "w", encoding="gbk", newline="").write(h)
    print("  [ok] clamp 120")
print("done")
