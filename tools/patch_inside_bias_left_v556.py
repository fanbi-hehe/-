#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_inside_bias_left_v556.py -- 左环环内给一个自己的偏置（INSIDE 段原来左右都是 0）。

用户的质疑："这个左环不是全程被环岛主导吗，左环咋又直接冲出来了" —— 关键就在这：
  环岛层在 INSIDE 段给的是 **0 偏置**（EREF_STEER_INSIDE = 0），
  它"主导"的只是**速度**（18×相位系数）和**补线**；**转向在 INSIDE 段完全交给基础线**。
  左环环内的基础线读出来是"直/往右"（19:55 实测 dev −1~+52、命令 −2~+130），
  于是车就直着冲出去了 —— 看着像"环岛主导"，其实转向一直被基础律主导。

右环环内靠 dev 就有 +100 的转向（实测 INSIDE turn 均 +104），所以右环没事。

改法：`EREF_STEER_INSIDE` 按方向拆开
  左环 EREF_STEER_INSIDE_L = 40   （≈ −40 milli，环内保持一个稳定的左转）
  右环 EREF_STEER_INSIDE_R = 0    （右环本来就够，不动）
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


# ---------------- 头文件 ----------------
p, t = load("code/element_ref.h")
import re
m = re.search(r"#define EREF_STEER_INSIDE\s+\(0\)[^\n]*\n", t)
assert m, "找不到 EREF_STEER_INSIDE"
t = t[:m.start()] + (
    "/* [V5.56] 环内偏置按方向分开。INSIDE 段原来是 0(转向全交给基础线), 但左环环内\n"
    " * 基础线读出来是'直/往右'(19:55 实测 dev -1~+52、turn -2~+130), 车直着冲出去。\n"
    " * 右环靠 dev 就有 +104, 不用加。 */\n"
    "#define EREF_STEER_INSIDE_L  (40)\n"
    "#define EREF_STEER_INSIDE_R  (0)\n") + t[m.end():]
save(p, t)
print("header ok")

# ---------------- 源码 ----------------
p, t = load("code/element_ref.c")
t = sub(t,
        "static int16 s_st_inside   = EREF_STEER_INSIDE;\n",
        "static int16 s_st_inside_l = EREF_STEER_INSIDE_L;   /* [V5.56] 左环环内偏置 */\n"
        "static int16 s_st_inside_r = EREF_STEER_INSIDE_R;   /* [V5.56] 右环环内偏置 */\n",
        "statics")
t = sub(t,
        "    case EREF_RING_INSIDE:   return (int16)(d * s_st_inside);\n",
        "    case EREF_RING_INSIDE:   return (int16)(d * ((2 == s_rings) ? s_st_inside_r : s_st_inside_l));\n",
        "bias_inside")
t = sub(t,
        "    s_st_inside   = eref_steer_clamp((int16)(s_st_inside   + delta));\n",
        "    s_st_inside_l = eref_steer_clamp((int16)(s_st_inside_l + delta));\n"
        "    s_st_inside_r = eref_steer_clamp((int16)(s_st_inside_r + delta));\n",
        "adjust")
t = sub(t,
        "    case 3: return s_st_inside;\n",
        "    case 3: return (int16)((2 == s_rings) ? s_st_inside_r : s_st_inside_l);\n",
        "get")
save(p, t)
print("source ok")
