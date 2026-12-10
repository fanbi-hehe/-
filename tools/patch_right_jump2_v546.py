#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_right_jump2_v546.py -- 右环再松一条：对侧跳变上限 1 -> 3。

12:02 那批帧（`frames/20261210_120222_01`）用 csim 逐帧看右环判据，环口那段：
    帧   br open wfit  jL jR  rfail
    64   37   29   68    0  1    4     <- jR<2
    65   47   39   42    0  4    0     <- 判据全过
    66   56   49   68    0  6    0
    67   55   55   88    1  8    8     <- jL+other>1 把连续打断了
    68   49   48   87    0  7    0
    69   44   41   86    0  8    0
    70   41   38   82    0  4    0
    71   35   24   85    0  1    4
判据其实**能过**，但被 bit3（对侧跳变+对侧丢线 > 1）频繁打断，凑不到连续 10 帧
（EREF_LOCK_CONFIRM_FRAMES），所以整趟一个窗口都没锁上。

改法：右环的 `EREF_JUMP_OTHER_MAX` 单独放到 3（左环仍是 1）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_JUMP_OTHER_MAX     1"
assert t.count(old) == 1
new = ("/* [V5.46] 右环的对侧上限单独放到 3: 12:02 那批帧里右环判据能过, 但 bit3\n"
       " * (对侧跳变 + 对侧丢线 > 1) 每两三帧打断一次, 凑不到连续 10 帧, 于是整趟 0 个窗口。 */\n"
       "#define EREF_JUMP_OTHER_MAX_R   3\n"
       + old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("    if((s_left_jump_count + s_left_jump_other_lost) > EREF_JUMP_OTHER_MAX)   { fail |= 0x08U; }")
assert t.count(old) == 1, t.count(old)
new = ("    if((s_left_jump_count + s_left_jump_other_lost) > EREF_JUMP_OTHER_MAX_R) { fail |= 0x08U; }   /* [V5.46] 1 -> 3 */")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("judge ok")
