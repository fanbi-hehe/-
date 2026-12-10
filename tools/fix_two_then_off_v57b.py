#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fix_two_then_off_v57b.py -- 修正 V5.57 的一个致命细节：不能用"锁死"打断正在跑的那一个环。

第一版把 `s_ring_lockout=1` 设在**第二次锁定那一帧**，而 `element_ref_ring_active()` 一看到
lockout 就返回 0 -> 第二个环刚锁上就被掐断（元素层拿不到环岛窗口），等于第二个环也不做了。

正确语义（用户："识别到两次环岛以后直接关闭环岛，发 r 重置"）：
  * 第 1 次锁定 -> 计数 1
  * 第 2 次锁定 -> 计数 2（**这一个环要完整跑完**）
  * 之后任何新的锁定都拒绝（判据入口直接 return）
  * 发 r 清零

改法：
  1. `Ring_Note_Use()` 只计数、不再置 lockout（到 2 次时打一行 RLO 提示）。
  2. 两个判据的闸门改成 `s_ring_use >= EREF_RING_USE_MAX` 才 return。
  3. `element_ref_ring_active()/candidate()` 去掉 lockout 早退（让在跑的那个环收尾）。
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

# 1) Note_Use 只计数
t = sub(t,
        "static void Ring_Note_Use (void)\n"
        "{\n"
        "    if(0U != s_ring_lockout) { return; }\n"
        "    if(s_ring_use < 255U) { s_ring_use ++; }\n"
        "    if(s_ring_use >= (uint8)EREF_RING_USE_MAX)\n"
        "    {\n"
        "        s_ring_lockout = 1U;\n"
        "        printf(\"RLO,%lu,%u\\r\\n\", (unsigned long)system_tick_ms, (unsigned)s_ring_use);\n"
        "    }\n"
        "}\n",
        "static void Ring_Note_Use (void)\n"
        "{\n"
        "    if(s_ring_use < 255U) { s_ring_use ++; }\n"
        "    /* [V5.57] 到 EREF_RING_USE_MAX 次: 只提示, 不打断当前这个环;\n"
        "     * 从下一次判据开始就拒绝新的锁定(见两个 Element_Judgment_* 的入口闸门)。 */\n"
        "    if(s_ring_use == (uint8)EREF_RING_USE_MAX)\n"
        "    {\n"
        "        printf(\"RLO,%lu,%u\\r\\n\", (unsigned long)system_tick_ms, (unsigned)s_ring_use);\n"
        "    }\n"
        "}\n",
        "note_use")

# 2) 两个判据闸门改为按计数
t = sub(t,
        "    if(0U != s_ring_lockout) { s_left_ok_frames = 0U; return; }   /* [V5.57] 已关 */\n",
        "    if((0U != s_ring_lockout) || (s_ring_use >= (uint8)EREF_RING_USE_MAX))\n"
        "    {\n"
        "        s_left_ok_frames = 0U;      /* [V5.57] 已经做过 EREF_RING_USE_MAX 个环, 不再锁 */\n"
        "        return;\n"
        "    }\n",
        "gate_left")
t = sub(t,
        "    if(0U != s_ring_lockout) { s_right_ok_frames = 0U; return; }  /* [V5.57] 已关 */\n",
        "    if((0U != s_ring_lockout) || (s_ring_use >= (uint8)EREF_RING_USE_MAX))\n"
        "    {\n"
        "        s_right_ok_frames = 0U;     /* [V5.57] */\n"
        "        return;\n"
        "    }\n",
        "gate_right")

# 3) active/candidate 去掉 lockout 早退
t = sub(t,
        "    if(0U != s_ring_lockout) { return 0U; }     /* [V5.57] 两次之后关掉 */\n",
        "",
        "active")
t = sub(t,
        "    if(0U != s_ring_lockout) { return 0U; }     /* [V5.57] */\n",
        "",
        "candidate")

save(p, t)
print("fixed")
