#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_inside_min_v544.py -- 右环"进去了半秒就被判成出环"。

实车（`logs/serial_20261210_115231.log`，固件 11:52:00；这趟 7 个窗口 7 个都"走完"）：

  #1 右环: CONFIRM 27 / APPROACH 15 / ENTRY 19 / **INSIDE 25** / EXIT1 10 / EXIT2 16   共 2.52 s
  #4 右环: CONFIRM 28 / APPROACH 42 / ENTRY 28 / **INSIDE 42** / EXIT1 12 / EXIT2 15   共 4.12 s
  #2 左环: INSIDE 107      #3 左环: INSIDE 229        <- 左环能绕过去

也就是右环**锁上了、也进了 ENTRY，但 0.4~0.6 秒就判成"到出环口"**：
命令只给了 +100 十帧 + +50 十六帧，物理上就是"点一下头就出来" —— 用户看到的就是
"次次识别、次次不进去"。

触发早退的两条（R 行可查）：
  #1 右环 INSIDE 里 open_rows 从 9 → 20 → 30，**没有 RXM**，是 `Ring_Find_Exit1_Corners` 直接命中；
  #4 右环 INSIDE 42 帧时 `RXM open=50`（白带判据）命中。

改法：给 INSIDE 加一个**最短时长** `EREF_RING_INSIDE_MIN_FRAMES = 70`（1.4 s）。
  * 右环实测 25 / 42 帧 -> 被挡在 INSIDE，继续绕；
  * 左环 107 / 229 帧、12-03 那两组真环岛帧集（INSIDE 82 / 17 帧；82 > 70 不受影响）；
  * 400 帧兜底（EREF_RING_INSIDE_MAX_FRAMES）不变，真出不去仍会强制 EXIT1。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = "#define EREF_RING_INSIDE_MAX_FRAMES   400U"
new = ("/* [V5.44] INSIDE 最短帧数: 过关口太快的\"出环判据\"一律不认。\n"
       " * 2026-12-10 11:53 右环 INSIDE 只有 25 / 42 帧(左环 107 / 229): 锁上了、也进了 ENTRY,\n"
       " * 但半秒就被 Ring_Find_Exit1_Corners / RXM 判成出环口, 车只\"点了一下头\". */\n"
       "#define EREF_RING_INSIDE_MIN_FRAMES   70U\n"
       + old)

assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("macros added: EREF_RING_INSIDE_MIN_FRAMES=70")

# ---- 在 INSIDE 里加闸门 ----
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = ("        if((s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0)\n"
       "           && (s_ring_exit1_miss_frames <= EREF_EXIT_POINT_HOLD)\n"
       "           && (s_ring_exit2_miss_frames <= EREF_EXIT_POINT_HOLD))\n"
       "        {\n"
       "            Ring_Set_State(EREF_RING_EXIT1);\n"
       "            break;\n"
       "        }\n")
new = ("        /* [V5.44] 角点判据要过了最短 INSIDE 时长才认(右环实测 25 帧就被它提前兑现) */\n"
       "        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)\n"
       "           && (s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0)\n"
       "           && (s_ring_exit1_miss_frames <= EREF_EXIT_POINT_HOLD)\n"
       "           && (s_ring_exit2_miss_frames <= EREF_EXIT_POINT_HOLD))\n"
       "        {\n"
       "            Ring_Set_State(EREF_RING_EXIT1);\n"
       "            break;\n"
       "        }\n")
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)

# 白带判据的 MIN_FRAMES 闸门: 把 40 抬到 70（用同一个宏, 避免两个数打架）
old2 = "        if((s_ring_state_frames >= EREF_RING_INSIDE_MOUTH_MIN_FRAMES)\n"
new2 = ("        /* [V5.44] 白带判据同样要过最短时长 */\n"
        "        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)\n")
assert t.count(old2) == 1, t.count(old2)
t = t.replace(old2, new2, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("gates applied")
