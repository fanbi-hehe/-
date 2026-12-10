#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_bias_on_v548.py -- 找到了："两次全部识别、全部没进去" = 环岛转向偏置被关掉了。

证据链：
  1) `code/control.c:943`  `#if (CTRL_ELEMENT_BIAS_EN > 0)`  —— 偏置的加法被整段包在开关里；
  2) `code/control.h:141`  `#define CTRL_ELEMENT_BIAS_EN    (0)`  —— 开关是 0！
     这个开关来自提交 59f0683 "fix(ctrl): 元素层保持开(是用户开的), 只把环岛转向偏置挡在转向之外"
     （当时 ELEMENT_ENABLE 被关掉，另一个线程顺手把偏置也挡了），之后没人打开。
  3) 实车 osc（`osc_20261210_120802.csv`，12:08 右环进 ENTRY，bias 本应 +100）:
        car_ms  dev  turn  base
        34812   -6   -43   130
        ...     -5   -50   130
        ...     11   +37   150      <- 一整秒里最高只有 +39
     命令的量级就是 base 律自己（P≈20 + trend≈-60），**偏置一分钱都没进去**。
     所以环岛"识别了、也进了 ENTRY"，但车根本没被要求拐 —— 直着开出去。

修法：
  A. `CTRL_ELEMENT_BIAS_EN` 0 -> 1（把偏置放回转向）。
  B. 同时给环岛窗口内的 trend 限幅 ±25 px（≈35 milli）：实测环岛口 trend_lag 能到 -60~-120
     （≈-84~-168 milli），不限制的话即使偏置回来了也会被抵掉一半（V5.48）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------- control.h ----------------
p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = "#define CTRL_ELEMENT_BIAS_EN    (0)"
assert t.count(old) == 1
new = ("#define CTRL_ELEMENT_BIAS_EN    (1)   /* [V5.48] 0 -> 1: 这一位是\"环岛识别了却不拐\"的直接原因。\n"
       "                                       * 59f0683 在 ELEMENT_ENABLE 被关掉时顺手把偏置挡在转向之外,\n"
       "                                       * 之后一直没打开 -> 环岛阶段 bias(±100/±50) 从来没进过转向,\n"
       "                                       * 入环只剩 base 律(P+trend ≈ ±40), 车直着开出去。 */")
t = t.replace(old, new, 1)

old2 = "#define CTRL_RING_TURN_CAP      (0.20f)\n"
assert t.count(old2) == 1
new2 = old2 + ("/* [V5.48] 环岛窗口内 trend 的限幅(px): 实测环岛口 trend_lag 到 -60~-120(≈-84~-168 milli),\n"
               " * 会把 ±100 的阶段偏置抵掉大半。限到 ±25 px ≈ ±35 milli。 */\n"
               "#define CTRL_RING_TREND_CLAMP   (25)\n")
t = t.replace(old2, new2, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

# ---------------- control.c: trend 限幅 ----------------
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
