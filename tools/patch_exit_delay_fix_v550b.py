#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_exit_delay_fix_v550b.py -- 让"出环延迟"真的留出偏置时间。

V5.50 第一版的坑：EXIT1 最短只有 10 帧（EREF_RING_EXIT1_MIN_FRAMES），
而延迟也是 10 帧 -> 偏置永远没机会作用（实车 EXIT1 基本就是 10 帧，一秒都没有）。

改法：
  * 延迟改成 8 帧（0.16 s，base 15.3 约 5 cm）；
  * EXIT1 的最短时长改成 `延迟 + 10` = 18 帧，保证延迟之后还有 10 帧偏置。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_EXIT1_DELAY_FRAMES (10U)"
assert t.count(old) == 1
t = t.replace(old, "#define EREF_EXIT1_DELAY_FRAMES (8U)", 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("delay 8")

p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
       "           (s_ring_state_frames >= EREF_RING_EXIT1_MIN_FRAMES))\n")
assert t.count(old) == 1, t.count(old)
new = ("        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
       "           (s_ring_state_frames >= (uint16)(EREF_EXIT1_DELAY_FRAMES + EREF_RING_EXIT1_MIN_FRAMES)))\n")
t = t.replace(old, new, 1)

old2 = ("        if((s_ring_state_frames >= EREF_RING_EXIT1_MIN_FRAMES)\n"
        "           && (s_ring_feature_count >= 1U)\n")
assert t.count(old2) == 1, t.count(old2)
new2 = ("        if((s_ring_state_frames >= (uint16)(EREF_EXIT1_DELAY_FRAMES + EREF_RING_EXIT1_MIN_FRAMES))\n"
        "           && (s_ring_feature_count >= 1U)\n")
t = t.replace(old2, new2, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("EXIT1 min = delay + 10")
