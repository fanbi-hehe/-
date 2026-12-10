#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_count_on_finish.py -- "两个环岛后关闭"改成**跑完**才计数（V5.60）。

现象（`logs/serial_20261210_205233.log`，固件 20:52:02 = V5.59）：
  20:53:47 发 r 起跑
  20:54:16 右环 lock -> 完整跑完 (RCLR 20:54:27)          计数 1
  20:54:35 RLO,111474,2  <- 计数到 2，环岛层关闭
          同帧 RSET 左环 CONFIRM (bl=14, open=30 —— 这是"半口")
  之后所有环岛都被忽略（用户："对环岛视若无睹"）

也就是：V5.57 的计数点在**锁定**那一帧，于是一个 bl=14 的"半口"假锁定也消耗掉一次额度，
两次用完之后整层就关了。

改法：把计数从"锁定"挪到"**跑完**"——只有走到 EXIT1 及以后才 +1：
  在 `Ring_Clear_State()` 里判断 `s_ring_phase >= EREF_RING_EXIT1` 才计数。
半口假锁定(死在 CONFIRM/APPROACH/ENTRY/INSIDE 中途)不再消耗额度。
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


p, t = load("code/element_ref.c")

# 1) 三处锁定点的计数全部去掉
t = sub(t,
        "        s_left_ok_frames = 0U;\n"
        "        s_rings = 1;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n",
        "        s_left_ok_frames = 0U;\n"
        "        s_rings = 1;\n",
        "unlock_left")
t = sub(t,
        "        s_right_ok_frames = 0U;\n"
        "        s_rings = 2;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n",
        "        s_right_ok_frames = 0U;\n"
        "        s_rings = 2;\n",
        "unlock_right")
t = sub(t,
        "    if(dir > 0)\n"
        "    {\n"
        "        s_rings = 2;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n"
        "    }\n"
        "    else if(dir < 0)\n"
        "    {\n"
        "        s_rings = 1;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n"
        "    }\n",
        "    if(dir > 0)\n"
        "    {\n"
        "        s_rings = 2;\n"
        "    }\n"
        "    else if(dir < 0)\n"
        "    {\n"
        "        s_rings = 1;\n"
        "    }\n",
        "unlock_force")

# 2) Ring_Clear_State 里按"是否跑到出环"计数
old = "static void Ring_Clear_State (void)\n{\n"
assert t.count(old) == 1, t.count(old)
new = ("static void Ring_Clear_State (void)\n"
       "{\n"
       "    /* [V5.60] 只有**跑到出环段**的这一圈才算用掉一次额度。\n"
       "     * 2026-12-10 20:54 一个 bl=14 的半口假锁定把第 2 次额度消耗掉, 之后整层关闭。 */\n"
       "    if((s_ring_phase >= (uint8)EREF_RING_EXIT1) && (0U == s_ring_lockout))\n"
       "    {\n"
       "        Ring_Note_Use();\n"
       "    }\n")
t = t.replace(old, new, 1)

save(p, t)
print("ok")
