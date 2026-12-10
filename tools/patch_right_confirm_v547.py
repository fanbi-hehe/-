#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_right_confirm_v547.py -- 右环锁定不再"靠运气"：确认帧数 10 -> 6。

用户的原话："就这个很看运气啊，有的时候可以，有的时候不行" —— 这就是判据余量≈0 的典型表现：
条件时好时坏，能不能凑满 10 个连续帧全看进场时的速度/姿态。

12:02 那批帧（`frames/20261210_120222_01`）逐帧 rfail：
    65..70 连续 6 帧全过，71 又 jR<2 失败。
    -> 10 帧门槛永远凑不满；6 帧门槛每次都能过。

改法：右环单独的连续确认帧数 `EREF_LOCK_CONFIRM_FRAMES_R = 6U`（左环仍 10U，不受影响）。
配合 V5.45/46（跳变 2、对侧 3），右环锁定从"看运气的连续 10 帧"变成"稳定可达的 6 帧"。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_LOCK_CONFIRM_FRAMES 10U"
assert t.count(old) == 1
new = ("/* [V5.47] 右环单独的确认帧数: 10 -> 6。\n"
       " * 2026-12-10 12:02 那批帧: 右环判据连续全过最多 6 帧(65..70), 71 帧又 jR<2, 10 帧永远凑不满\n"
       " * -> 整趟 0 个窗口, 表现就是\"看运气\"。左环条件连续成立, 仍用 10U。 */\n"
       "#define EREF_LOCK_CONFIRM_FRAMES_R 6U\n"
       + old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("    if(s_right_ok_frames < 255U) { s_right_ok_frames ++; }\n"
       "    if(s_right_ok_frames >= EREF_LOCK_CONFIRM_FRAMES)")
assert t.count(old) == 1, t.count(old)
new = ("    if(s_right_ok_frames < 255U) { s_right_ok_frames ++; }\n"
       "    if(s_right_ok_frames >= EREF_LOCK_CONFIRM_FRAMES_R)   /* [V5.47] 右环 10 -> 6 */")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("judge ok")
