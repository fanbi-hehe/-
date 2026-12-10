#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_inside_min_left_v559.py -- 左环 INSIDE 太短：最短帧数按方向分开（左 180 / 右 70）。

实车（`logs/serial_20261210_204326.log`，固件 20:42:41 = V5.58，6 窗口全走完）：

  INSIDE 时长:
    右环 356 / 384 / 295 帧  = 7.1 / 7.7 / 5.9 s
    左环 207 /  81 / 121 帧  = 4.1 / 1.6 / 2.4 s      <- 短一半还忽长忽短

而且整趟 **一条 RXM 都没有** —— 说明左环不是被"白带判据"放出去的，
是 `Ring_Find_Exit1_Corners`（角点判据）在 V5.44 那 70 帧闸门一开就命中了。
右环同样用角点判据，但要 295~384 帧才命中，所以右环正常。

改法：INSIDE 最短帧数按方向分开
    左环 EREF_RING_INSIDE_MIN_FRAMES_L = 180  (3.6 s)
    右环 EREF_RING_INSIDE_MIN_FRAMES_R = 70   (保持)
角点判据与白带判据都用各自方向的门槛。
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
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:220]))
    return t.replace(old, new, 1)


p, t = load("code/element_ref.h")
old = "#define EREF_RING_INSIDE_MIN_FRAMES   70U"
assert t.count(old) == 1, t.count(old)
new = ("/* [V5.59] INSIDE 最短帧数按方向分开。2026-12-10 20:42 那趟:\n"
       " *   右环 INSIDE 295~384 帧(5.9~7.7 s) 正常;\n"
       " *   左环只有 81~207 帧(1.6~4.1 s), 而且整趟没有一条 RXM —— 是角点判据在 70 帧闸门\n"
       " *   一开就命中, 车提前出环。 */\n"
       "#define EREF_RING_INSIDE_MIN_FRAMES_L 180U\n"
       "#define EREF_RING_INSIDE_MIN_FRAMES_R  70U\n"
       "#define EREF_RING_INSIDE_MIN_FRAMES   EREF_RING_INSIDE_MIN_FRAMES_L   /* 兼容旧引用 */")
t = t.replace(old, new, 1)
save(p, t)
print("header ok")

p, t = load("code/element_ref.c")
# 角点判据闸门
old = ("        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)\n"
       "           && (s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0)\n")
assert t.count(old) == 1, t.count(old)
new = ("        if((s_ring_state_frames >= (uint16)((2 == s_rings) ? EREF_RING_INSIDE_MIN_FRAMES_R\n"
       "                                                          : EREF_RING_INSIDE_MIN_FRAMES_L))\n"
       "           && (s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0)\n")
t = t.replace(old, new, 1)

# 白带判据闸门
old2 = ("        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)\n"
        "           && (track_open_rows >= (uint16)EREF_RING_INSIDE_MOUTH_OPEN))\n")
assert t.count(old2) == 1, t.count(old2)
new2 = ("        if((s_ring_state_frames >= (uint16)((2 == s_rings) ? EREF_RING_INSIDE_MIN_FRAMES_R\n"
        "                                                          : EREF_RING_INSIDE_MIN_FRAMES_L))\n"
        "           && (track_open_rows >= (uint16)EREF_RING_INSIDE_MOUTH_OPEN))\n")
t = t.replace(old2, new2, 1)
save(p, t)
print("source ok")
