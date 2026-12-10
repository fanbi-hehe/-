#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_exit_delay_asym_v552.py -- 出环延迟按方向分开：右环再多给一点。

用户 2026-12-10 19:30："右环再调调，拐弯延时再给一点点"。

做法：
  * 左环保持 5 帧（0.10 s，约 3 cm）
  * **右环 8 帧**（0.16 s，约 5 cm）—— 右环旁边是白柜子，宁愿晚拐一点
  * EXIT1 最短时长跟着变成 各自延迟 + 10 帧
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------- 头文件 ----------------
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = ("#define EREF_EXIT1_DELAY_FRAMES (5U)     /* 2026-12-10: 8 -> 5 帧(0.1 s, base15.3 约 3 cm);\n"
       "                                          * EXIT1 最短 = 延迟 + 10 = 15 帧 */")
assert t.count(old) == 1, t.count(old)
new = ("/* [V5.52] 出环延迟按方向分开(用户: '右环再调调, 拐弯延时再给一点点') */\n"
       "#define EREF_EXIT1_DELAY_FRAMES_L (5U)    /* 左环 0.10 s ≈ 3 cm */\n"
       "#define EREF_EXIT1_DELAY_FRAMES_R (8U)    /* 右环 0.16 s ≈ 5 cm(旁边是白柜子, 宁愿晚拐) */\n"
       "#define EREF_EXIT1_DELAY_FRAMES   EREF_EXIT1_DELAY_FRAMES_L   /* 兼容旧引用 */")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

# ---------------- 源码 ----------------
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = ("    case EREF_RING_EXIT1:\n"
       "        /* [V5.50] 先沿原路径再走 EREF_EXIT1_DELAY_FRAMES 帧, 再开始加出环偏置 */\n"
       "        if(s_ring_state_frames < (uint16)EREF_EXIT1_DELAY_FRAMES) { return 0; }\n"
       "        return (int16)(d * ((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l));\n")
assert t.count(old) == 1, t.count(old)
new = ("    case EREF_RING_EXIT1:\n"
       "        /* [V5.50/52] 先沿原路径再走几帧, 再开始加出环偏置; 右环的延迟更长 */\n"
       "        if(s_ring_state_frames < (uint16)((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R\n"
       "                                                         : EREF_EXIT1_DELAY_FRAMES_L))\n"
       "        {\n"
       "            return 0;\n"
       "        }\n"
       "        return (int16)(d * ((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l));\n")
t = t.replace(old, new, 1)

# EXIT1 最短时长: 各方向 延迟 + 10
old2 = ("        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
        "           (s_ring_state_frames >= (uint16)(EREF_EXIT1_DELAY_FRAMES + EREF_RING_EXIT1_MIN_FRAMES)))\n")
assert t.count(old2) == 1, t.count(old2)
new2 = ("        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
        "           (s_ring_state_frames >= (uint16)(((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R\n"
        "                                                           : EREF_EXIT1_DELAY_FRAMES_L)\n"
        "                                            + EREF_RING_EXIT1_MIN_FRAMES)))\n")
t = t.replace(old2, new2, 1)

old3 = ("        if((s_ring_state_frames >= (uint16)(EREF_EXIT1_DELAY_FRAMES + EREF_RING_EXIT1_MIN_FRAMES))\n"
        "           && (s_ring_feature_count >= 1U)\n")
assert t.count(old3) == 1, t.count(old3)
new3 = ("        if((s_ring_state_frames >= (uint16)(((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R\n"
        "                                                           : EREF_EXIT1_DELAY_FRAMES_L)\n"
        "                                            + EREF_RING_EXIT1_MIN_FRAMES))\n"
        "           && (s_ring_feature_count >= 1U)\n")
t = t.replace(old3, new3, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("source ok")
