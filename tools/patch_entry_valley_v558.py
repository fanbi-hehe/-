#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_entry_valley_v558.py -- 左环卡在 APPROACH 进不去：valley 门槛 68 -> 55。

实车（`logs/serial_20261210_202703.log`，固件 20:24:53 = V5.57，左环 20:29:07）：

  ph=2 (APPROACH) 逐帧(新加的诊断字段):
    fr   valley(prev)  open  wfit  bl  | home peak near
    26   60            15    100   61  | 61   61   1
    34   60             0    95    60  | 60   61   1
    42   60             0    95    58  | 58   61   1
    58   60            25    85    53  | 53   61   1    <- 本侧丢线回来、口也张开了
    ...

入口判据是三条同时成立：
    valley_row >= 0
    && ((valley_row > 68) || (prev - valley > 6))
    && near_mouth_passed
    && (home_lost + EREF_ENTRY_LOST_TOL >= peak)

这条左环的 valley 一直停在 **60**：既不满足 `>68`，也没有 `>6` 的下落（一直 60），
于是 home_lost 明明回到 53~61、near 也过了，还是进不去，一直等到 220 帧超时。

改法：把 68 抽成宏 `EREF_ENTRY_VALLEY_ROW = 55`（我们这条赛道环口的 valley 落在 55~65）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_ENTRY_LOST_TOL        18"
assert t.count(old) == 1
new = ("/* [V5.58] APPROACH 入口判据里 valley 行号的门槛。参考实现是 >68(按它自己的机位),\n"
       " * 但 2026-12-10 20:29 这条左环的 valley 一直停在 60 -> 卡在 APPROACH 220 帧进不去。\n"
       " * 实测我们这条赛道环口 valley 落在 55~65。 */\n"
       "#define EREF_ENTRY_VALLEY_ROW      55\n"
       + old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "               && ((valley_row > 68)"
assert t.count(old) == 1, t.count(old)
t = t.replace(old, "               && ((valley_row > EREF_ENTRY_VALLEY_ROW)", 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("source ok")
