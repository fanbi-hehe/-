#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_one_way_v555.py -- 环岛里只许往"环的方向"打方向。

实车（`logs/osc_20261210_195405.csv`，固件 19:53:21 = V5.54，左环 #2）：

  ENTRY..INSIDE 段逐帧:
    car_ms  dev  turn  la_src wfit
    66216   -32  -196     2    69     <- 入环: 正确(往左)
    66216     4   -62     2    57
    66216    22    -9     2     0
    66216    26   +27     2     0     <- dev 变号 -> 命令变成往右
    66216    32   +76     2     0
    66216   -1    -2      5    70     <- la_src 换成 5(新来源), 命令回到 0
    67231    50   +88     2    18     <- 环内又往右打 130
    67231    52  +130     2    23

也就是说：**左环里基础线 dev 变成正(+50), 命令就往右打 +130**，车当然直着/往右出去了 ——
用户看到的"左环直接出了，没有拐"。

根因不是偏置(入环 -196 是对的), 是 INSIDE 段 bias=0, 全靠 dev; 而左环环内的 dev 会翻成正号。

改法（V5.55）：环岛窗口内加一条"单向"约束 —— 基础律**不许往环的反方向打**：
  右环(dir=+1): target_ratio = max(target_ratio, 0)
  左环(dir=-1): target_ratio = min(target_ratio, 0)
偏置照旧叠加(在同号方向继续加力)。开关 `CTRL_RING_ONE_WAY`，置 0 即恢复原样。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define CTRL_RING_DEV_STEP      (6)\n"
assert t.count(old) == 1, t.count(old)
new = old + ("/* [V5.55] 环岛窗口内单向约束: 基础律不许往环的反方向打。\n"
             " * 2026-12-10 19:55 左环 INSIDE 里 dev 翻成正 +50, 命令 +130 -> 车直着出去/往右。 */\n"
             "#define CTRL_RING_ONE_WAY       (1)\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "control.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("                {\n"
       "                    float tlag = ctrl_trend_lag_f;\n"
       "                    float traw = (float)track_trend_lag;\n")
assert t.count(old) == 1, t.count(old)
new = ("                {\n"
       "                    float tlag = ctrl_trend_lag_f;\n"
       "                    float traw = (float)track_trend_lag;\n"
       "                    int8   rdir = element_ref_ring_dir();\n")
t = t.replace(old, new, 1)

old2 = ("                    target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
        "                                    ctrl_trend_kp * tlag +\n"
        "                                    ctrl_trend_ff * traw +\n"
        "                                    ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
        "                }\n")
assert t.count(old2) == 1, t.count(old2)
new2 = ("                    target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
        "                                    ctrl_trend_kp * tlag +\n"
        "                                    ctrl_trend_ff * traw +\n"
        "                                    ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
        "#if CTRL_RING_ONE_WAY\n"
        "                    /* [V5.55] 环岛里基础律不许往反方向打(左环往右/右环往左)。\n"
        "                     * 2026-12-10 19:55 左环 INSIDE: dev 翻正 +50 -> 命令 +130 -> 车直着出去。 */\n"
        "                    if(rdir > 0)\n"
        "                    {\n"
        "                        if(target_ratio < 0.0f) { target_ratio = 0.0f; }\n"
        "                    }\n"
        "                    else if(rdir < 0)\n"
        "                    {\n"
        "                        if(target_ratio > 0.0f) { target_ratio = 0.0f; }\n"
        "                    }\n"
        "#endif\n"
        "                }\n")
t = t.replace(old2, new2, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("control ok")
