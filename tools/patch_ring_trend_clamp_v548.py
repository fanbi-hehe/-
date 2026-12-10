#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_trend_clamp_v548.py -- 环岛窗口内把 trend 项限幅，别再把入环偏置顶掉。

实车（`logs/osc_20261210_120802.csv`，固件 12:07:28，右环 #1）：
  时间 12:08:25 进 ENTRY（bias 应为 +100），但命令是

      car_ms  dev  turn  base
      34812   -6   -43   130     <- 进 ENTRY 的头 0.2 s, 命令是负的(往左!)
      ...     -5   -50   130
      ...      3   -30   130
      ...      8   -16   130
      ...     11   +37   150     <- 一整秒里才勉强转正, 最高 +39

  也就是 ENTRY 段平均命令 ≈ 0：bias 的 +100 被 trend 项抵掉了。
  用 `turn = 0.0020*dev + 0.0014*trend_lag + bias` 反算, trend_lag ≈ -60 ~ -120
  （环岛口"看后方 30 行"的两个中点差, 在岛体几何下必然很大）。
  INSIDE 段 bias=0, 命令只剩 +20~+39, 更撑不住一圈 -> 车直着开出去, 就是"识别了没进去"。

改法：环岛窗口内把 trend 限幅到 ±EREF_TREND_CLAMP_PX(25 px) 再参与计算
  （0.0014 × 25 ≈ 35 milli，比 ±100 的偏置小一个量级）。
  窗口外一律不限制，基础律照旧。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define CTRL_RING_DEV_STEP      (6)\n"
assert t.count(old) == 1
new = old + ("/* [V5.48] 环岛窗口内 trend 的限幅(px)。实测环岛口 trend_lag 能到 -60~-120,\n"
             " * 折算 -84~-168 milli, 正好把 +100 的入环偏置抵掉(2026-12-10 12:08 右环:\n"
             " * ENTRY 段命令平均 ≈ 0, INSIDE 只剩 +20~+39, 车直着开出去)。\n"
             " * 限到 ±25 px ≈ ±35 milli, 偏置重新说了算。 */\n"
             "#define CTRL_RING_TREND_CLAMP   (25)\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "control.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("                target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
       "                                ctrl_trend_kp * ctrl_trend_lag_f +\n"
       "                                ctrl_trend_ff * (float)track_trend_lag +\n"
       "                                ctrl_curv_ff_term()) * ctrl_steer_sign;\n")
assert t.count(old) == 1, t.count(old)
new = ("                /* [V5.48] trend 在环岛口能到 ±100 px 量级, 会把 ±100 的阶段偏置顶掉,\n"
       "                 * 所以窗口内先限幅到 ±CTRL_RING_TREND_CLAMP(25 px ≈ 35 milli)。 */\n"
       "                {\n"
       "                    float tlag = ctrl_trend_lag_f;\n"
       "                    float traw = (float)track_trend_lag;\n"
       "\n"
       "                    if(tlag >  (float)CTRL_RING_TREND_CLAMP) { tlag =  (float)CTRL_RING_TREND_CLAMP; }\n"
       "                    if(tlag < -(float)CTRL_RING_TREND_CLAMP) { tlag = -(float)CTRL_RING_TREND_CLAMP; }\n"
       "                    if(traw >  (float)CTRL_RING_TREND_CLAMP) { traw =  (float)CTRL_RING_TREND_CLAMP; }\n"
       "                    if(traw < -(float)CTRL_RING_TREND_CLAMP) { traw = -(float)CTRL_RING_TREND_CLAMP; }\n"
       "                    target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
       "                                    ctrl_trend_kp * tlag +\n"
       "                                    ctrl_trend_ff * traw +\n"
       "                                    ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
       "                }\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("control ok")
