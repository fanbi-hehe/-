#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_exit_asym_v550.py -- 出环按左右分开给偏置 + 认出拐点后先沿原路径再走一点。

用户 2026-12-10 12:2x：
  * "右环给的转向太小了，又没拐过去，撞墙了"（右边旁边是白柜子）
  * "左环反而大了一点，不太好"
  * "识别到出环点的时候让车沿原路径再走一点点，再拐，因为车识别到拐点的时候车还算在环内"

改动：
  A. 出环偏置按方向分开（原来左右共用 120/80）：
       左环 EXIT1 110 / EXIT2 70   （比现在小一点）
       右环 EXIT1 145 / EXIT2 95   （比现在大一点）
  B. 新增 `EREF_EXIT1_DELAY_FRAMES = 10`（0.2 s）：进 EXIT1 后**先不给偏置**，
     让车沿当前补线路径再走 0.2 s，然后才加出环偏置。
     （用户的原话："识别到拐点的时候车还在环内，要再走一点"）
  C. 串口 `*` / `/` 仍然六个档一起调；新增只调出环的一对键留给后面（这次先不加）。

注意：延迟帧数用 `s_ring_state_frames`（EXIT1 自己的帧计数），不受其它相位影响。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------- element_ref.h ----------------
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = ("#define EREF_STEER_EXIT1     (120)                /* [V5.49] 100 -> 120: 出环拐小了 */\n"
       "#define EREF_STEER_EXIT2     (80)                 /* [V5.49] 50 -> 80: 出环后半段也别松太快 */\n")
assert t.count(old) == 1, t.count(old)
new = ("/* [V5.50] 出环偏置按方向分开: 右环旁边是白柜子, 拐小了直接锁上去; 左环原来偏大。 */\n"
       "#define EREF_STEER_EXIT1_L   (110)                /* 左环 EXIT1 */\n"
       "#define EREF_STEER_EXIT2_L   (70)                 /* 左环 EXIT2 */\n"
       "#define EREF_STEER_EXIT1_R   (145)                /* 右环 EXIT1(原来 120, 加 25) */\n"
       "#define EREF_STEER_EXIT2_R   (95)                 /* 右环 EXIT2(原来 80, 加 15) */\n"
       "/* [V5.50] 认出出环点之后先沿当前路径再走几帧, 再开始加出环偏置。\n"
       " * 2026-12-10: 识别到出环点的瞬间车其实还在环内, 马上拐会拐早(右环就是拐早+撞柜子)。\n"
       " * 10 帧 = 0.2 s, base 15.3 下约 6 cm。 */\n"
       "#define EREF_EXIT1_DELAY_FRAMES (10U)\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

# ---------------- element_ref.c ----------------
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = ("static int16 s_st_exit1    = EREF_STEER_EXIT1;\n"
       "static int16 s_st_exit2    = EREF_STEER_EXIT2;\n")
assert t.count(old) == 1, t.count(old)
new = ("static int16 s_st_exit1_l  = EREF_STEER_EXIT1_L;   /* [V5.50] 左环出环偏置 */\n"
       "static int16 s_st_exit2_l  = EREF_STEER_EXIT2_L;\n"
       "static int16 s_st_exit1_r  = EREF_STEER_EXIT1_R;   /* [V5.50] 右环出环偏置 */\n"
       "static int16 s_st_exit2_r  = EREF_STEER_EXIT2_R;\n")
t = t.replace(old, new, 1)

old = ("    case EREF_RING_EXIT1:    return (int16)(d * s_st_exit1);\n"
       "    case EREF_RING_EXIT2:    return (int16)(d * s_st_exit2);\n")
assert t.count(old) == 1, t.count(old)
new = ("    case EREF_RING_EXIT1:\n"
       "        /* [V5.50] 先沿原路径再走 EREF_EXIT1_DELAY_FRAMES 帧, 再开始加出环偏置 */\n"
       "        if(s_ring_state_frames < (uint16)EREF_EXIT1_DELAY_FRAMES) { return 0; }\n"
       "        return (int16)(d * ((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l));\n"
       "    case EREF_RING_EXIT2:    return (int16)(d * ((2 == s_rings) ? s_st_exit2_r : s_st_exit2_l));\n")
t = t.replace(old, new, 1)

old = ("    s_st_exit1    = eref_steer_clamp((int16)(s_st_exit1    + delta));\n"
       "    s_st_exit2    = eref_steer_clamp((int16)(s_st_exit2    + delta));\n")
assert t.count(old) == 1, t.count(old)
new = ("    s_st_exit1_l  = eref_steer_clamp((int16)(s_st_exit1_l  + delta));\n"
       "    s_st_exit2_l  = eref_steer_clamp((int16)(s_st_exit2_l  + delta));\n"
       "    s_st_exit1_r  = eref_steer_clamp((int16)(s_st_exit1_r  + delta));\n"
       "    s_st_exit2_r  = eref_steer_clamp((int16)(s_st_exit2_r  + delta));\n")
t = t.replace(old, new, 1)

old = ("    case 4: return s_st_exit1;\n"
       "    case 5: return s_st_exit2;\n")
assert t.count(old) == 1, t.count(old)
new = ("    case 4: return (int16)((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l);\n"
       "    case 5: return (int16)((2 == s_rings) ? s_st_exit2_r : s_st_exit2_l);\n")
t = t.replace(old, new, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("element_ref.c ok")
