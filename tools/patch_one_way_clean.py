#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_one_way_clean.py -- 在"认可版 + 环岛改动"的干净分支上加单向约束（V5.55 的等价改动）。

干净分支 = c268971（12:40 用户认可版） + V5.52(出环延迟分方向) + V5.54(右环 open>=12)
这里再补 V5.55：环岛窗口内基础律不许往环的反方向打。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define CTRL_RING_TREND_CLAMP   (25)\n"
assert t.count(old) == 1, t.count(old)
t = t.replace(old, old + "#define CTRL_RING_ONE_WAY       (1)    /* [V5.55] 环岛里基础律不许往反方向打 */\n", 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "control.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("                    target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
       "                                    ctrl_trend_kp * tlag +\n"
       "                                    ctrl_trend_ff * traw +\n"
       "                                    ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
       "                }\n")
assert t.count(old) == 1, t.count(old)
new = ("                    target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
       "                                    ctrl_trend_kp * tlag +\n"
       "                                    ctrl_trend_ff * traw +\n"
       "                                    ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
       "#if CTRL_RING_ONE_WAY\n"
       "                    /* [V5.55] 环岛里基础律不许往反方向打(左环往右/右环往左)。\n"
       "                     * 2026-12-10 19:55 左环 INSIDE: dev 翻正 +50 -> 命令 +130 -> 车直着出去。 */\n"
       "                    {\n"
       "                        int8 rdir = element_ref_ring_dir();\n"
       "\n"
       "                        if((rdir > 0) && (target_ratio < 0.0f)) { target_ratio = 0.0f; }\n"
       "                        if((rdir < 0) && (target_ratio > 0.0f)) { target_ratio = 0.0f; }\n"
       "                    }\n"
       "#endif\n"
       "                }\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("control ok")
