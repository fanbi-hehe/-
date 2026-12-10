#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_lock_open_gate_v554.py -- 锁定要"口真的开了"，治"同一段路一遍 10.7 s 一遍 4.4 s"。

实车（`logs/serial_20261210_194701.log`，固件 19:46:33 = V5.53，6 窗口 6 走完）：

  #   方向  时长    锁定瞬间(open wfit bl br)      CONFIRM  ENTRY  INSIDE
  1   右   10.68 s  open=33 wfit=61 bl=0  br=54     30       78     286
  3   右    4.44 s  open=38 wfit=85 bl=0  br=54     25       17      72
  4   右    4.94 s  open=**7** wfit=89 bl=0 br=**26**  **1**    29      17
  2   左   （ABORT）open=30 wfit=78 bl=37            4        -       -

也就是：**锁定质量参差**。真口是 open≈33~38 / 本侧丢 50+；
而 #4 这种 open=7、本侧只丢 26 的"半口"也被 6 帧确认放过去了，
CONFIRM 只 1 帧就锁 -> 进场点提前 -> 一圈 4.9 s 就"过完"，看着就是不稳。

改法：给锁定加一条"口真的开了"的门槛 —— `track_open_rows >= EREF_LOCK_OPEN_MIN(12)`。
  * 真环岛锁定点 open 都是 22~38，不受影响；
  * open=7 这种半口被挡在门外；
  * 实测 12-10 12:02 那批帧（靠它才锁上右环的那批）锁定点 open=35，也不受影响。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define EREF_JUMP_MIN_COUNT_R   2"
assert t.count(old) == 1
new = ("/* [V5.54] 锁定门槛: 开口行数要真的开起来。2026-12-10 19:49 右环 #4 在 open=7、本侧只丢 26\n"
       " * 的'半口'上被 6 帧确认放过 -> 提前进场, 一圈 4.9 s 就过完(正常是 10.7 s)。\n"
       " * 真环岛锁定点 open=22~38, 12-02 那批帧也是 open=35, 都不受影响。 */\n"
       "#define EREF_LOCK_OPEN_MIN      12U\n"
       + old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

# 左环判据: 在 8 个 fail 位之后, 再加一条 open_rows
old = ("    s_left_fail = (0 != s_rings) ? 0xFFU : fail;      /* 只做诊断，不参与判定 */\n")
assert t.count(old) == 1, t.count(old)
new = ("    /* [V5.54] 口要真的开了 */\n"
       "    if(track_open_rows < (uint16)EREF_LOCK_OPEN_MIN)                         { fail |= 0x01U; }\n"
       "\n"
       "    s_left_fail = (0 != s_rings) ? 0xFFU : fail;      /* 只做诊断，不参与判定 */\n")
t = t.replace(old, new, 1)

old2 = ("    s_right_fail = (0 != s_rings) ? 0xFFU : fail;     /* 只做诊断，不参与判定 */\n")
assert t.count(old2) == 1, t.count(old2)
new2 = ("    /* [V5.54] 口要真的开了 */\n"
        "    if(track_open_rows < (uint16)EREF_LOCK_OPEN_MIN)                         { fail |= 0x01U; }\n"
        "\n"
        "    s_right_fail = (0 != s_rings) ? 0xFFU : fail;     /* 只做诊断，不参与判定 */\n")
t = t.replace(old2, new2, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("judge ok")
