#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_right_jump_v545.py -- 右环"连识别都没有"：右跳变门槛 3 -> 2。

实车（`logs/serial_20261210_120221.log`，12:02 单独跑右环）：**0 个窗口**，一条 RSET 都没有。
用同一段时间的帧（`frames/20261210_120222_01`，139 帧）跑 csim 看判据的 fail 位：

    右环判据 fail 位分布:
      jR<3          125 帧 (90%)     <- 右跳变次数 < EREF_JUMP_MIN_COUNT(3)
      本侧丢<16      91 帧 (65%)
      jL+other>1    40 帧 (29%)
    帧     br  bl open wfit rfail  失败的位
      1    61   0    5    0    12   jR<3 jL+other>1      <- 环口, 本侧整片丢 61 行
    121    61   0    0    0    12   jR<3 jL+other>1      <- 又一个口
     81     4  17   27   50    64   本侧丢<16

也就是：**右环口上"本侧整片丢 61 行"都出现了，卡的是 `jR<3`** —— 我们这条赛道的右环内边线
是光滑的弧，逐行跳变不到 3 次；左环的左内边线跳变够，所以左环一直好。

改法：给右环单独一个更松的跳变门槛 `EREF_JUMP_MIN_COUNT_R = 2`（左环仍是 3，不受影响）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---- 头文件: 新增右环门槛 ----
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_JUMP_MIN_COUNT     3"
assert t.count(old) == 1
new = ("/* [V5.45] 右环单独放宽到 2: 2026-12-10 12:02 单独跑右环时 0 个窗口,\n"
       " * 帧上 csim 显示环口处 br=61(本侧整片丢) 但 jR<3 挡住了判据(90% 的帧都卡这一位)。\n"
       " * 我们这条赛道右环的内边线是光滑弧, 逐行跳变不到 3 次; 左环够, 所以左环一直正常。 */\n"
       "#define EREF_JUMP_MIN_COUNT_R   2\n"
       + old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

# ---- 右环判据里用它 ----
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "    if(s_right_jump_count < EREF_JUMP_MIN_COUNT)                             { fail |= 0x04U; }"
assert t.count(old) == 1, t.count(old)
new = "    if(s_right_jump_count < EREF_JUMP_MIN_COUNT_R)                           { fail |= 0x04U; }   /* [V5.45] 3 -> 2 */"
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("judge ok")
