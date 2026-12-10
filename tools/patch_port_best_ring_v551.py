#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_port_best_ring_v551.py -- 把"今天最好的环岛"(v5.51-leftright-working) 搬到当前版本上。

已经做的: `git checkout v5.51-leftright-working -- code/element_ref.c code/element_ref.h`
（环岛 FSM / 判据 / 八个相位偏置全部回到 12:42 那一版）

本脚本只做"控制层里**环岛专用**的那三块"回退，基础律/循迹一个字不碰：
  1) 去掉 V5.55 的单向约束（v5.51 没有）
  2) 去掉 V5.53 的"环岛窗口内 dev 限幅"（v5.51 没有）
  3) HOLD / LOST 分支去掉 V5.53 加的环岛封顶包装（恢复 v5.51 的直调）

保留（v5.51 本来就有）:
  CTRL_ELEMENT_BIAS_EN=1、环岛窗口 trend 限幅 25、环岛窗口封顶 0.24（NORMAL 分支）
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
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:240]))
    return t.replace(old, new, 1)


p, t = load("code/control.c")

# 1) 去掉单向约束
t = sub(t, "                    int8   rdir = element_ref_ring_dir();\n", "", "rdir_decl")
t = sub(t,
        "#if CTRL_RING_ONE_WAY\n"
        "                    /* [V5.55] 环岛里基础律不许往反方向打(左环往右/右环往左)。\n"
        "                     * 2026-12-10 19:55 左环 INSIDE: dev 翻正 +50 -> 命令 +130 -> 车直着出去。 */\n"
        "                    if(rdir > 0)\n"
        "                    {\n"
        "                        if(target_ratio < 0.0f) { target_ratio = 0.0f; }\n"
        "                    }\n"
        "                    else if(rdir < 0)\n"
        "                    {\n"
        "                        if(target_ratio > 0.0f) { target_ratio = 0.0f; }\n"
        "                    }\n"
        "#endif\n",
        "",
        "one_way")

# 2) 去掉环岛窗口内 dev 限幅
t = sub(t,
        "    /* [V5.53] 环岛窗口内 dev 帧间变化限到 ±CTRL_RING_DEV_STEP:\n"
        "     * 2019-12-10 19:33 #1 右环环内 dev 在 -56~+55 翻, 命令 -141~+282(σ=110)。 */\n"
        "    if(0 != ctrl_ring_window())\n"
        "    {\n"
        "        if(ctrl_ring_dev_valid)\n"
        "        {\n"
        "            int16 d = (int16)(dev_sample - ctrl_ring_dev);\n"
        "\n"
        "            if(d >  (int16)CTRL_RING_DEV_STEP) { dev_sample = (int16)(ctrl_ring_dev + CTRL_RING_DEV_STEP); }\n"
        "            if(d < -(int16)CTRL_RING_DEV_STEP) { dev_sample = (int16)(ctrl_ring_dev - CTRL_RING_DEV_STEP); }\n"
        "        }\n"
        "        ctrl_ring_dev       = dev_sample;\n"
        "        ctrl_ring_dev_valid = 1;\n"
        "    }\n"
        "    else\n"
        "    {\n"
        "        ctrl_ring_dev_valid = 0;\n"
        "    }\n",
        "",
        "ring_dev_limit")

# 3) HOLD 分支: 恢复直调
t = sub(t,
        "            {\n"
        "                float tr = ctrl_hold_ratio * scale\n"
        "                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;\n"
        "\n"
        "                /* [V5.53] 环岛窗口内也封顶: 白口基本都落 HOLD/LOST, 原来这两条不受封顶管,\n"
        "                 * 实测能打到 ±300(满舵)。 */\n"
        "                if(0 != ctrl_ring_window())\n"
        "                {\n"
        "                    tr = ctrl_clampf(tr, -CTRL_RING_TURN_CAP, CTRL_RING_TURN_CAP);\n"
        "                }\n"
        "                ctrl_ratio_limited(tr, dt_ms);\n"
        "            }\n",
        "            ctrl_ratio_limited(ctrl_hold_ratio * scale\n"
        "                + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n",
        "hold_cap")

# 4) LOST 分支: 恢复直调
t = sub(t,
        "                {\n"
        "                    float tr = ctrl_element_hold_ratio\n"
        "                        + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;\n"
        "\n"
        "                    if(0 != ctrl_ring_window())\n"
        "                    {\n"
        "                        tr = ctrl_clampf(tr, -CTRL_RING_TURN_CAP, CTRL_RING_TURN_CAP);\n"
        "                    }\n"
        "                    ctrl_ratio_limited(tr, dt_ms);\n"
        "                }\n",
        "                ctrl_ratio_limited(ctrl_element_hold_ratio\n"
        "                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n",
        "lost_cap")

save(p, t)
print("control.c ok: 单向/环内dev限幅/HOLD·LOST封顶 已撤掉")
