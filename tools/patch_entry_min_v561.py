#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_entry_min_v561.py -- ENTRY 段太短（14 帧 = 0.28 s），入环偏置没时间起作用。

实车（`logs/serial_20261210_205233.log`，固件 20:52:02，左环 20:54:35）：

  ph=2 (APPROACH) 一直跑到 fr=127（2.6 s），near=1、home 43、peak 61 -> 满足入口条件
  20:54:38.173  ph=3 ENTRY  bias=-100
  20:54:38.456  ph=4 INSIDE bias=-40    <- ENTRY 只过了 **14 帧（0.28 s）**

ENTRY→INSIDE 的判据是 `frames >= 14 && ((valley 跳变 > 40 行) || valley 变 -1)`，
这条左环在第 14 帧就满足了，于是 −100 的入环偏置只作用了 0.28 s —— 车没拐进去。

改法：给 ENTRY 一个最短时长 `EREF_RING_ENTRY_MIN_FRAMES = 30`（0.6 s），
两条跳判据都要过它才允许切 INSIDE；`EREF_RING_ENTRY_MAX_FRAMES`(2000) 兜底不变。
数据上：能跑通的环岛 ENTRY 多在 30~78 帧，只有"没进去"的那几次是 14~25 帧。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel):
    p = os.path.join(PROJ, rel)
    return p, open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def save(p, t):
    data = t.replace("\n", "\r\n").encode("gbk")
    assert len(data) > 1000
    open(p, "wb").write(data)
    assert os.path.getsize(p) == len(data)


def sub(t, old, new, label):
    n = t.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:200]))
    return t.replace(old, new, 1)


p, t = load("code/element_ref.h")
old = "#define EREF_RING_ENTRY_MAX_FRAMES    2000U"
assert t.count(old) == 1, t.count(old)
new = ("/* [V5.61] ENTRY 最短帧数: 入环偏置 ±100 至少要作用这么久。\n"
       " * 2026-12-10 20:54 左环 ENTRY 只有 14 帧(0.28 s), 车没拐进去。 */\n"
       "#define EREF_RING_ENTRY_MIN_FRAMES    30U\n"
       + old)
t = t.replace(old, new, 1)
save(p, t)
print("header ok")

p, t = load("code/element_ref.c")
old = "        if((s_ring_state_frames >= 14U) && (s_ring_entry_corner_row >= 0))\n"
assert t.count(old) == 1, t.count(old)
t = t.replace(old, "        if((s_ring_state_frames >= (uint16)EREF_RING_ENTRY_MIN_FRAMES) && (s_ring_entry_corner_row >= 0))\n", 1)
save(p, t)
print("source ok")
