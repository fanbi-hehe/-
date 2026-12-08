#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_false_lock_v534.py -- 治 22:24 那次上车的两个问题。

证据（`logs/serial_20261208_222459.log` + `osc_20261208_222459.csv`，固件 V5.32/22:24:40）：
  1) 95 s 里出现 7 个环岛窗口，其中 **3 个是假锁定**、都在 APPROACH 里跑满 220 帧后被清：
       #1 左 22:25:29 CONFIRM 30 帧 → APPROACH 4.4 s → RCLR
       #2 左 22:25:38 CONFIRM 15 → APPROACH → RCLR
       #4 右 22:25:51 CONFIRM 30 → APPROACH → RCLR
     这两个相位下 bias=0, 但 base_scale=70 → 车速被按到 12.6, 而且窗口内 D 项被关掉 →
     "几乎每个弯道都误触发、弯里发飘"。
  2) 真右环 #5 的相位链 25/115/64/266/10/60/1 与 13:07 那版 30/137/63/267/10/60/1 几乎一致，
     说明**判据没漂**；但 EXIT2 里 `dev` 被推到 +93(顶到 DEV_USE_MAX 88)，`la_src=2`、
     `w_fit=0`（几何不可信），命令 turn 冲到 **292 milli**（0.292，接近 0.30 满舵）→ 飘。

改法：
  A. 接管门槛抬到 ENTRY：CONFIRM/APPROACH 不再降速到 70%、不再切老律、不再放开 dev 限幅。
     假锁定死在 APPROACH 就一点代价都不付（真环岛到 ENTRY 才接管）。
  B. CONFIRM/APPROACH 的降速从 70% 放宽到 90%（真环岛也别在 5 s 里慢慢磨）。
  C. 环岛窗口内总转向命令加一道 `CTRL_RING_TURN_CAP (0.20)` 上限：
     出环时 dev 是单边补出来的（w_fit=0 时尤其不可信），P 项自己就能给到 186 milli，
     再叠 +50 偏置就顶到满舵；出环只需要 ~0.15，封到 0.20 不影响拐出去，但不会飘。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel):
    p = os.path.join(PROJ, rel)
    return p, open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def save(p, text):
    open(p, "wb").write(text.replace("\n", "\r\n").encode("gbk"))


def sub(t, old, new, label):
    n = t.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:240]))
    return t.replace(old, new, 1)


def main():
    # ---------------- control.h: 新增上限 ----------------
    p, t = load("code/control.h")
    t = sub(t,
            "#define CTRL_RING_LEGACY_STEER  (1)\n",
            "#define CTRL_RING_LEGACY_STEER  (1)\n"
            "/* [V5.34] 环岛窗口内的总转向封顶(ratio). 出环时 base 线的 dev 是单边补出来的,\n"
            " * `la_src=2`+`w_fit=0` 时完全不可信: 2026-12-08 22:26 那次 dev 顶到 +93,\n"
            " * P 项自己给 186 milli, 再叠 EXIT2 的 +50 就冲到 292 milli(接近 0.30 满舵) -> 车飘。\n"
            " * 出环实际只需要 ~0.15, 封到 0.20 不影响拐出去。 */\n"
            "#define CTRL_RING_TURN_CAP      (0.20f)\n",
            "ring_turn_cap")
    save(p, t)

    # ---------------- control.c ----------------
    p, t = load("code/control.c")
    t = sub(t,
            "extern uint8 element_ref_ring_candidate (void);   /* [V5.31] 环岛候选(锁上之前 10 帧)也要降速 */\n",
            "extern uint8 element_ref_ring_candidate (void);   /* [V5.31] 环岛候选(锁上之前 10 帧)也要降速 */\n"
            "extern uint8 element_ref_ring_phase (void);       /* [V5.34] 八态相位; 接管门槛抬到 ENTRY */\n",
            "phase_extern")
    t = sub(t,
            "/* [V5.33] 环岛窗口 = 环岛 active 或 已进入候选(锁定前 10 帧).\n"
            "   窗口内: 速度锁 18x相位系数 + 转向走 13:07 那版律; 窗口外一切照新基础环. */\n"
            "static uint8 ctrl_ring_window (void)\n"
            "{\n"
            "    if((0 != element_guidance.active) && (ELEMENT_TYPE_RING == element_guidance.type)) { return 1U; }\n"
            "    return (0U != element_ref_ring_candidate()) ? 1U : 0U;\n"
            "}\n",
            "/* [V5.34] 环岛窗口 = **已经到 ENTRY 及以后**的环岛(不再把候选/CONFIRM/APPROACH 算进来).\n"
            " *   2026-12-08 22:24 那次: 3 个假锁定都死在 APPROACH, 却已经在拿 70% 速度和\"关 D\"的\n"
            " *   转向律 -> 弯里发飘。抬到 ENTRY 以后, 假锁定跑满 APPROACH 被清掉也不付任何代价。\n"
            " *   窗口内: 速度锁 18x相位系数 + 13:07 那版转向律 + 总转向封顶；窗口外一切照新基础环. */\n"
            "static uint8 ctrl_ring_window (void)\n"
            "{\n"
            "    if((0 != element_guidance.active) && (ELEMENT_TYPE_RING == element_guidance.type))\n"
            "    {\n"
            "        return (uint8)((element_ref_ring_phase() >= (uint8)EREF_RING_ENTRY) ? 1U : 0U);\n"
            "    }\n"
            "    return 0U;\n"
            "}\n",
            "ring_window_body")
    # 窗口内总转向封顶: 套在 bias 加完之后
    t = sub(t,
            "            if(0 != element_guidance.steer_bias)\n"
            "            {\n"
            "                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;\n"
            "            }\n"
            "            ctrl_ratio_raw_milli = ctrl_round_i16(target_ratio * 1000.0f);\n",
            "            if(0 != element_guidance.steer_bias)\n"
            "            {\n"
            "                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;\n"
            "            }\n"
            "            /* [V5.34] 环岛窗口内总转向封顶: 出环时 dev 是单边补出来的, P 项+偏置能顶到满舵. */\n"
            "            if(0 != ctrl_ring_window())\n"
            "            {\n"
            "                target_ratio = ctrl_clampf(target_ratio,\n"
            "                                           -CTRL_RING_TURN_CAP, CTRL_RING_TURN_CAP);\n"
            "            }\n"
            "            ctrl_ratio_raw_milli = ctrl_round_i16(target_ratio * 1000.0f);\n",
            "ring_turn_cap_apply")
    save(p, t)

    # ---------------- element.c: CONFIRM/APPROACH 90% ----------------
    p, t = load("code/element.c")
    t = sub(t,
            "                case EREF_RING_CONFIRM:\n"
            "                case EREF_RING_APPROACH:\n"
            "                case EREF_RING_ENTRY:\n"
            "                    element_guidance.base_scale = 70;           // 参考实现：入环三段减速 70%\n"
            "                    break;\n",
            "                case EREF_RING_ENTRY:\n"
            "                    element_guidance.base_scale = 70;           // 参考实现：入环减速 70%\n"
            "                    break;\n"
            "                case EREF_RING_CONFIRM:\n"
            "                case EREF_RING_APPROACH:\n"
            "                    /* [V5.34] 90% 而不是 70%: 这两个相位在**假锁定**时会跑满 220 帧(4.4 s),\n"
            "                     * 2026-12-08 22:24 那次 3 个假窗口各把车按在 12.6 上 5 s。\n"
            "                     * 真环岛也只需要\"略收一点\", 到 ENTRY 才真正减速。 */\n"
            "                    element_guidance.base_scale = 90;\n"
            "                    break;\n",
            "element_approach_scale")
    save(p, t)

    print("patched -> 备份不需要(改动可重放)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
