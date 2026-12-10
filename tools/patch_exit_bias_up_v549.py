#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_exit_bias_up_v549.py -- 出环偏置加大 + 抬天花板（用户："100 入环可以，出环拐小了"）。

实车（`logs/osc_20261210_121348.csv`，固件 12:13:29，右环 #1 出环）：

  EXIT1 段（40022~40222）:
      car_ms  dev  turn  base
      39986    48   180   150
      39986    60   200   150   <- 钉在 200, 即 CTRL_RING_TURN_CAP(0.20)
      39986    84   200   150
      39986    89   200   150   <- dev 89*0.002=178 + bias 100 = 278 -> 被 0.20 砍到 200
  EXIT2 段: turn 193 -> 108 -> 81 -> 46 -> 29 -> 18 -> 7 -> 53 -> 89 ...

结论：**出环的转向不是偏置不够，是天花板 0.20 先到顶了**（dev 84~89 时 P 项自己就 168~178）。
所以两件事一起做：

  A. `CTRL_RING_TURN_CAP` 0.20 -> **0.24**（满舵是 0.30，0.24 = 8 成）。
  B. `EREF_STEER_EXIT1` 100 -> **120**、`EREF_STEER_EXIT2` 50 -> **80**（抬"地板"：
     出环时 dev 小的时候也有方向）。

注意：串口 `/` `*` 调的是 `element_ref_steer_adjust()`，它把**六个档位一起** ±20，
所以不能用来单独调出环（会把刚调好的入环 100 一起改掉）。单独调必须改宏重编。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define CTRL_RING_TURN_CAP      (0.20f)"
assert t.count(old) == 1
new = ("#define CTRL_RING_TURN_CAP      (0.24f)  /* [V5.49] 0.20 -> 0.24: 2026-12-10 12:14 右环出环\n"
       "                                          * dev=84~89 时 P 项自己就 168~178, 加 bias 100 = 278 ->\n"
       "                                          * 一直被 0.20 砍在 200, 出环拐不够(右环旁边是白柜子, 直接撞)。\n"
       "                                          * 满舵 0.30, 0.24 = 8 成。 */")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("cap ok")

p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old1 = "#define EREF_STEER_EXIT1     (100)"
assert t.count(old1) == 1
t = t.replace(old1, "#define EREF_STEER_EXIT1     (120)                /* [V5.49] 100 -> 120: 出环拐小了 */", 1)
old2 = "#define EREF_STEER_EXIT2     (50)"
assert t.count(old2) == 1
t = t.replace(old2, "#define EREF_STEER_EXIT2     (80)                 /* [V5.49] 50 -> 80: 出环后半段也别松太快 */", 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("bias ok")
