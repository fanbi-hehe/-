#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_exit_sign_flip_v543.py -- 治"出环那一下一拐冲出赛道"。

实车（`logs/osc_20261210_114129.csv`，固件 11:40:49，最后一个窗口 #12 右环）：

  car_ms  dev  turn  base la_src w_fit path open
  383967   48   134   150    0      0    4   61     <- 环内白区, 补出来的线往右 +48
  ...      48   134   150    0      0    4   61
  384971   93   200   150    0      0    4   61     <- INSIDE 末段 dev 顶到 93, 命令到 200(封顶)
  384971   93   200   150    0      0    4   56
  384971   81   130   150    2    100    3   48     <- 补线消失: la_src 0->2, w_fit 0->100
  384971   69    60   150    2    100    3   45
  384971   57   -17   150    2    100    3   45     <- dev 变号, 命令从 +200 直接翻负
  384971   33   -60   150    2    100    1   42
  384971   21   -83   150    2    100    1   41
  384971   09  -114   150    2    100    1   40
  384971   -3  -131   150    2    100    1   40
  ...     -30  -200   150    2    100    1   39     <- 最后钉在 -200(封顶)

也就是：**出环那一瞬补线撤掉、真实线回来，dev 从 +93 跳到 −30（120 px），
同一条命令 0.2 s 内从 +200 甩到 −200**，车就被这一下甩出赛道。
用户看到的"弧度很好、本来直接走就能出去"就是 INSIDE 末段（dev≈+48, turn≈+134）。

两处改动：
  A. `element_ref.c`：EXIT1/EXIT2 里如果"白带消失 + 几何恢复"连续 3 帧
     （open_rows<=8 且 w_fit>=80 且 off<=25），直接切 RECOVERY —— 偏置立刻撤掉，
     剩下的交给基础线。原来要等 EXIT2 跑满 53~60 帧，全程一直揣着 +50。
  B. `control.c`：环岛窗口内 dev 的帧间变化限到 ±6（原来是 ±12），
     同一次跳变从 10 帧摊到 20 帧，命令不再一步到另一侧极限。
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


# ---------------- A. element_ref.c: EXIT1/EXIT2 早退 ----------------
p, t = load("code/element_ref.c")

t = sub(t,
        "static uint8  s_dbg_near      = 0U;\n",
        "static uint8  s_dbg_near      = 0U;\n"
        "/* [V5.43] EXIT1/EXIT2 里\"真实线回来了\"的连续帧数: 白带消失 + 几何恢复 -> 立刻撤偏置 */\n"
        "static uint8  s_ring_exit_clean = 0U;\n",
        "exit_clean_var")

# EXIT1: 在切 EXIT2 之前插早退
t = sub(t,
        "        /* V5.22: 再加最小帧数，保证 +100 段真的有时间作用到车上 */\n"
        "        if((s_ring_state_frames >= EREF_RING_EXIT1_MIN_FRAMES)\n",
        "        /* [V5.43] 真实线回来了(白带消失 + 几何恢复)就立刻收工: 2026-12-10 11:47 最后一个右环,\n"
        "         * EXIT1/EXIT2 还揣着 +100/+50, 而补线已撤、dev 变成 -30 -> 命令从 +200 甩到 -200 冲出去。 */\n"
        "        if((track_open_rows <= EREF_EXIT_CLEAN_OPEN_ROWS) &&\n"
        "           (track_debug_w_fit >= EREF_EXIT_CLEAN_WFIT) &&\n"
        "           (s_off_line <= EREF_EXIT_CLEAN_OFF))\n"
        "        {\n"
        "            if(s_ring_exit_clean < 255U) { s_ring_exit_clean ++; }\n"
        "        }\n"
        "        else\n"
        "        {\n"
        "            s_ring_exit_clean = 0U;\n"
        "        }\n"
        "        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
        "           (s_ring_state_frames >= EREF_RING_EXIT1_MIN_FRAMES))\n"
        "        {\n"
        "            Ring_Set_State(EREF_RING_RECOVERY);\n"
        "            break;\n"
        "        }\n"
        "\n"
        "        /* V5.22: 再加最小帧数，保证 +100 段真的有时间作用到车上 */\n"
        "        if((s_ring_state_frames >= EREF_RING_EXIT1_MIN_FRAMES)\n",
        "exit1_early")

# EXIT2: 同样
t = sub(t,
        "        if((s_ring_state_frames >= EREF_RING_EXIT2_MIN_FRAMES)\n"
        "           && ((0 != exit2_row_increased) || (s_ring_state_frames >= EREF_RING_EXIT2_MAX_FRAMES)))\n",
        "        if((track_open_rows <= EREF_EXIT_CLEAN_OPEN_ROWS) &&\n"
        "           (track_debug_w_fit >= EREF_EXIT_CLEAN_WFIT) &&\n"
        "           (s_off_line <= EREF_EXIT_CLEAN_OFF))\n"
        "        {\n"
        "            if(s_ring_exit_clean < 255U) { s_ring_exit_clean ++; }\n"
        "        }\n"
        "        else\n"
        "        {\n"
        "            s_ring_exit_clean = 0U;\n"
        "        }\n"
        "        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&\n"
        "           (s_ring_state_frames >= EREF_RING_EXIT2_MIN_FRAMES))\n"
        "        {\n"
        "            Ring_Set_State(EREF_RING_RECOVERY);\n"
        "            break;\n"
        "        }\n"
        "        if((s_ring_state_frames >= EREF_RING_EXIT2_MIN_FRAMES)\n"
        "           && ((0 != exit2_row_increased) || (s_ring_state_frames >= EREF_RING_EXIT2_MAX_FRAMES)))\n",
        "exit2_early")
save(p, t)

# ---------------- 头文件：三个阈值 ----------------
p, t = load("code/element_ref.h")
t = sub(t,
        "#define EREF_RING_EXIT1_SCAN_HI      110",
        "/* [V5.43] EXIT1/EXIT2 早退判据: 真实线回来了就撤偏置 */\n"
        "#define EREF_EXIT_CLEAN_OPEN_ROWS    8U\n"
        "#define EREF_EXIT_CLEAN_WFIT         80U\n"
        "#define EREF_EXIT_CLEAN_OFF          25\n"
        "#define EREF_EXIT_CLEAN_FRAMES       3U\n"
        "#define EREF_RING_EXIT1_SCAN_HI      110",
        "exit_clean_macros")
save(p, t)

# ---------------- B. control.c: 环岛窗口内 dev 变化率 ±6 ----------------
p, t = load("code/control.c")
t = sub(t,
        "    ctrl_dev_rate_update(dev_sample, dt_ms);\n",
        "    ctrl_dev_rate_update(dev_sample, dt_ms);\n"
        "    /* [V5.43] 环岛窗口内 dev 的帧间变化限到 ±6（基础律用 ±12）。\n"
        "     * 2026-12-10 11:47 最后一个右环: 出环瞬间补线撤掉, dev 从 +93 跳到 -30,\n"
        "     * 按 12/帧 只要 10 帧(0.2 s); 命令就从 +200 甩到 -200, 车直接冲出赛道。 */\n"
        "    if(0 != ctrl_ring_window())\n"
        "    {\n"
        "        if(ctrl_dev_rl_valid)\n"
        "        {\n"
        "            int16 d = (int16)(dev_sample - ctrl_dev_rl);\n"
        "\n"
        "            if(d >  (int16)CTRL_RING_DEV_STEP) { dev_sample = (int16)(ctrl_dev_rl + CTRL_RING_DEV_STEP); }\n"
        "            if(d < -(int16)CTRL_RING_DEV_STEP) { dev_sample = (int16)(ctrl_dev_rl - CTRL_RING_DEV_STEP); }\n"
        "        }\n"
        "        ctrl_dev_rl       = dev_sample;\n"
        "        ctrl_dev_rl_valid = 1;\n"
        "    }\n"
        "    else\n"
        "    {\n"
        "        ctrl_dev_rl_valid = 0;\n"
        "    }\n",
        "ring_dev_rate")
t = sub(t,
        "static uint32 ctrl_ring_exit_ms = 0;    // [V5.37] 环岛窗口 1->0 的时刻(LOST 宽限用)\n",
        "static uint32 ctrl_ring_exit_ms = 0;    // [V5.37] 环岛窗口 1->0 的时刻(LOST 宽限用)\n"
        "static int16  ctrl_dev_rl      = 0;     // [V5.43] 环岛窗口内 dev 变化率限幅用的上一帧\n"
        "static uint8  ctrl_dev_rl_valid = 0;\n",
        "ring_dev_rate_var")
save(p, t)

p, t = load("code/control.h")
t = sub(t,
        "#define CTRL_RING_TURN_CAP      (0.20f)\n",
        "#define CTRL_RING_TURN_CAP      (0.20f)\n"
        "/* [V5.43] 环岛窗口内 dev 每帧最多变化多少 px（基础律是 TRACK_DEV_STEP_MAX=6）。\n"
        " * 出环瞬间补线撤掉, dev 会一次跳 120 px; 限到 6 让同一跳变摊到 20 帧。 */\n"
        "#define CTRL_RING_DEV_STEP      (6)\n",
        "ring_dev_step")
save(p, t)
print("V5.43 applied")
