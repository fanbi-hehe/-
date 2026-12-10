#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_cap_all_paths_v553.py -- 环岛封顶要在所有分支生效 + 环内 dev 限幅。

实车（`logs/osc_20261210_193218.csv`，固件 19:32:00 = V5.52，4 窗口 4 走完，但质量有问题）：

  逐窗口 turn 统计:
    #     方向  时长    ENTRY turn均/峰    INSIDE turn均/峰/σ    EXIT turn均/峰
    1     右    5.04    (无数据)          +7 / +286 / **σ110**   +47 / +186
    2     右    10.68   +84 / +146        +99 / +120 / σ11       +112 / +228
    3     左    6.06    **−196 / −300**   −98 / −228 / σ76       -

  两个毛病：
  1) 峰值出现 **±300（满舵）**：`CTRL_RING_TURN_CAP` 只夹在 NORMAL 分支，
     HOLD / LOST / WFOL 分支走的 `ctrl_ratio_limited(hold + bias)` 只受 0.30 满舵限制。
     环岛口基本都是白口(白口就落 HOLD/LOST)，所以封顶在最需要它的地方失效。
  2) `#1 右环` 环内 dev 在 −56 ~ +55 之间翻，命令跟着 −141 ~ +282 来回甩（σ=110）。

改法：
  A. HOLD / LOST / WFOL 三个分支里，环岛窗口内也按 `CTRL_RING_TURN_CAP` 夹一次。
  B. 环岛窗口内 dev 的帧间变化限到 `CTRL_RING_DEV_STEP`(6 px/帧)，
     同一次翻号从 3 帧摊到 10+ 帧，命令不再左右甩。（这条 V5.43 加过，后来被整份回退弄丢了。）
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------- control.h: dev 限幅宏 ----------------
p = os.path.join(PROJ, "code", "control.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")
old = "#define CTRL_RING_TREND_CLAMP   (25)\n"
assert t.count(old) == 1, t.count(old)
new = old + ("/* [V5.53] 环岛窗口内 dev 每帧最多变化多少 px。2026-12-10 19:33 #1 右环环内 dev\n"
             " * 在 -56~+55 之间翻, 命令 -141~+282 来回甩(σ=110); 限到 6 让同一次翻号摊到 10+ 帧。 */\n"
             "#define CTRL_RING_DEV_STEP      (6)\n")
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("header ok")

# ---------------- control.c ----------------
p = os.path.join(PROJ, "code", "control.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def sub(t, old, new, label):
    n = t.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:200]))
    return t.replace(old, new, 1)


# A1) HOLD 分支
t = sub(t,
        "            ctrl_ratio_raw_milli = ctrl_round_i16(ctrl_hold_ratio * scale * 1000.0f);\n"
        "            ctrl_ratio_limited(ctrl_hold_ratio * scale\n"
        "                + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n",
        "            ctrl_ratio_raw_milli = ctrl_round_i16(ctrl_hold_ratio * scale * 1000.0f);\n"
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
        "hold_cap")

# A2) LOST 分支(元素/宽限内)
t = sub(t,
        "                ctrl_ratio_limited(ctrl_element_hold_ratio\n"
        "                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n",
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
        "lost_cap")

# B) 环岛窗口内 dev 限幅
t = sub(t,
        "    ctrl_dev_rate_update(dev_sample, dt_ms);\n",
        "    ctrl_dev_rate_update(dev_sample, dt_ms);\n"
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
        "ring_dev_limit")

t = sub(t,
        "static uint32 ctrl_ring_exit_ms = 0;    // [V5.37] 环岛窗口 1->0 的时刻(LOST 宽限用)\n",
        "static uint32 ctrl_ring_exit_ms = 0;    // [V5.37] 环岛窗口 1->0 的时刻(LOST 宽限用)\n"
        "static int16  ctrl_ring_dev      = 0;   // [V5.53] 环岛窗口内 dev 限幅用的上一帧\n"
        "static uint8  ctrl_ring_dev_valid = 0;\n",
        "ring_dev_var")

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("control ok")
