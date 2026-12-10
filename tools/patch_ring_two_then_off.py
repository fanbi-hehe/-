#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_two_then_off.py -- 识别到两次环岛以后就关掉环岛层，发 r 重置。

用户 2026-12-10 20:22: "你做识别到两次环岛以后直接关闭环岛，发 r 重置"。

做法：
  * `s_ring_use` 每锁上一次环岛 +1（两个判据 + ring_force 三个入口都算）。
  * 到 2 次后 `s_ring_lockout=1`：判据不再锁定、`element_ref_ring_active()/candidate()`
    直接返回 0 —— 元素层拿不到环岛窗口，速度/补线/偏置全部回到普通循迹。
  * `element_ref_ring_use_reset()`：清零 + 解除锁死；在 cpu0_main 的 `r`/`R`（和长按 start）
    里调用，即"发 r 重置"。
  * 锁死那一刻打一行 `RLO,<tick>,<use>`，方便日志里确认。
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


# ---------------- element_ref.c ----------------
p, t = load("code/element_ref.c")

t = sub(t,
        "static uint8  s_dbg_near      = 0U;\n",
        "static uint8  s_dbg_near      = 0U;\n"
        "/* [V5.57] 识别到 N 次环岛后自动关掉环岛层, 发 r 重置 */\n"
        "static uint8  s_ring_use      = 0U;\n"
        "static uint8  s_ring_lockout  = 0U;\n",
        "statics")

# 计数与锁死的小函数（放在 Ring_Set_State 之前）
t = sub(t,
        "static void Ring_Set_State (uint8 state)\n",
        "/* [V5.57] 锁上一次环岛就记一次; 到 EREF_RING_USE_MAX 次后锁死环岛层。 */\n"
        "static void Ring_Note_Use (void)\n"
        "{\n"
        "    if(0U != s_ring_lockout) { return; }\n"
        "    if(s_ring_use < 255U) { s_ring_use ++; }\n"
        "    if(s_ring_use >= (uint8)EREF_RING_USE_MAX)\n"
        "    {\n"
        "        s_ring_lockout = 1U;\n"
        "        printf(\"RLO,%lu,%u\\r\\n\", (unsigned long)system_tick_ms, (unsigned)s_ring_use);\n"
        "    }\n"
        "}\n"
        "\n"
        "void element_ref_ring_use_reset (void)\n"
        "{\n"
        "    s_ring_use     = 0U;\n"
        "    s_ring_lockout = 0U;\n"
        "}\n"
        "\n"
        "static void Ring_Set_State (uint8 state)\n",
        "note_use_fn")

# 三处锁定入口计数
t = sub(t,
        "        s_left_ok_frames = 0U;\n"
        "        s_rings = 1;\n"
        "        Ring_Set_State(EREF_RING_CONFIRM);\n",
        "        s_left_ok_frames = 0U;\n"
        "        s_rings = 1;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n"
        "        Ring_Set_State(EREF_RING_CONFIRM);\n",
        "lock_left")

t = sub(t,
        "        s_right_ok_frames = 0U;\n"
        "        s_rings = 2;\n"
        "        Ring_Set_State(EREF_RING_CONFIRM);\n",
        "        s_right_ok_frames = 0U;\n"
        "        s_rings = 2;\n"
        "        Ring_Note_Use();                    /* [V5.57] */\n"
        "        Ring_Set_State(EREF_RING_CONFIRM);\n",
        "lock_right")

t = sub(t,
        "    if(dir > 0)\n"
        "    {\n"
        "        s_rings = 2;\n"
        "    }\n"
        "    else if(dir < 0)\n"
        "    {\n"
        "        s_rings = 1;\n"
        "    }\n",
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
        "lock_force")

# 判据入口: 锁死后不再判
t = sub(t,
        "static void Element_Judgment_Left_Rings (void)\n"
        "{\n"
        "    uint8 fail = 0U;\n",
        "static void Element_Judgment_Left_Rings (void)\n"
        "{\n"
        "    uint8 fail = 0U;\n"
        "\n"
        "    if(0U != s_ring_lockout) { s_left_ok_frames = 0U; return; }   /* [V5.57] 已关 */\n",
        "gate_left")

t = sub(t,
        "static void Element_Judgment_Right_Rings (void)\n"
        "{\n"
        "    uint8 fail = 0U;\n",
        "static void Element_Judgment_Right_Rings (void)\n"
        "{\n"
        "    uint8 fail = 0U;\n"
        "\n"
        "    if(0U != s_ring_lockout) { s_right_ok_frames = 0U; return; }  /* [V5.57] 已关 */\n",
        "gate_right")

# 对外接口: 锁死后 active / candidate 都返回 0
t = sub(t,
        "uint8 element_ref_ring_active (void)\n"
        "{\n"
        "    return (uint8)((0 != s_rings) || (EREF_RING_IDLE != s_ring_phase));\n"
        "}\n",
        "uint8 element_ref_ring_active (void)\n"
        "{\n"
        "    if(0U != s_ring_lockout) { return 0U; }     /* [V5.57] 两次之后关掉 */\n"
        "    return (uint8)((0 != s_rings) || (EREF_RING_IDLE != s_ring_phase));\n"
        "}\n",
        "active")

t = sub(t,
        "    return (uint8)((0 != element_ref_ring_active()) ||\n"
        "                   (0U != s_left_ok_frames) || (0U != s_right_ok_frames));\n",
        "    if(0U != s_ring_lockout) { return 0U; }     /* [V5.57] */\n"
        "    return (uint8)((0 != element_ref_ring_active()) ||\n"
        "                   (0U != s_left_ok_frames) || (0U != s_right_ok_frames));\n",
        "candidate")

save(p, t)
print("element_ref.c ok")

# ---------------- element_ref.h ----------------
p, t = load("code/element_ref.h")
t = sub(t,
        "#define EREF_STEER_INSIDE_L  (40)\n",
        "/* [V5.57] 识别到几次环岛之后就自动关掉环岛层(发 r 重置)。 */\n"
        "#define EREF_RING_USE_MAX    (2U)\n"
        "#define EREF_STEER_INSIDE_L  (40)\n",
        "macros")
t = sub(t,
        "void  element_ref_ring_force(int8 dir);",
        "void  element_ref_ring_force(int8 dir);\n"
        "void  element_ref_ring_use_reset(void);    /* [V5.57] 发 r 时清零环岛计数并解除锁死 */",
        "decl")
save(p, t)
print("element_ref.h ok")

# ---------------- cpu0_main.c: r 重置 ----------------
p, t = load("user/cpu0_main.c")
t = sub(t,
        "            else if((ch == 'r') || (ch == 'R'))\n"
        "            {\n"
        "                control_clear_fault();\n"
        "                control_start();\n",
        "            else if((ch == 'r') || (ch == 'R'))\n"
        "            {\n"
        "                control_clear_fault();\n"
        "                element_ref_ring_use_reset();     /* [V5.57] 发 r 重置环岛计数 */\n"
        "                control_start();\n",
        "r_key")
t = sub(t,
        "#if CTRL_KEY_START_EN\n"
        "                control_clear_fault();\n"
        "                control_start();\n"
        "#endif\n",
        "#if CTRL_KEY_START_EN\n"
        "                control_clear_fault();\n"
        "                element_ref_ring_use_reset();     /* [V5.57] */\n"
        "                control_start();\n"
        "#endif\n",
        "key_start")
save(p, t)
print("cpu0_main.c ok")
