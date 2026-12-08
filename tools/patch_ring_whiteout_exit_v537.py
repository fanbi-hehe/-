#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_whiteout_exit_v537.py -- 治"出环没拐弯信号、车停在出口"。

实车证据（`logs/serial_20261208_225354.log` + `osc_20261208_225354.csv`，固件 22:53:08）：

  #2 右环 22:54:47.7~48.5（car_ms 67110~68128），osc（控制布局 ch0 dev / ch2 turn /
  ch5 曲率 / ch6 base×10 / ch7,ch8 轮速 / ch9 dev_rate / ch11 la_src / ch14 path）：

      path  1 → 4(WFOL) → 2(HOLD) → 0(**LOST**)
      turn 107 → 131 → 155 → **0**
      base 150 → 110(=18×0.6) → 90 → **0**
      spd  160/120 → 40/30 → **0/0**        <- 车停在出口

  两个独立的毛病：
  1) **转向被清零**：LOST 分支用的是 `ctrl_element_hold_ratio`，而这个值是在"元素激活"
     （现在是 ENTRY）那一帧采样的 —— 对右环那是 5 s 前的旧值，实测约 -50，
     再加 EXIT2 的 +50 正好 **0**。用户在车里看到的就是"没有拐弯信号"。
  2) **车速被清零**：RECOVERY 跑完、`Ring_Clear_State()` 之后元素窗口结束，
     此时视野还是一片白（`path=LOST`）、元素不 active -> LOST 分支走"停车" -> base 0。

改法（V5.37）：
  A. `ctrl_element_hold_ratio` 改成**刚进入 LOST 的那一帧**采样（`ctrl_last_path_state`
     从非 LOST 变 LOST 时）。这样出环白海里保持的是"进白海前的那个转向"，方向是对的。
  B. 新增 `CTRL_RING_LOST_GRACE_MS (1200 ms)`：环岛窗口刚结束、视野还是 LOST 时，
     仍按"元素窗口内 LOST"处理 —— 转向保持 + 速度 `base_cmd×60%`，最多 1.2 s。
     过了宽限或视野恢复就回到原来的"停车"行为。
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
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:260]))
    return t.replace(old, new, 1)


def main():
    # ---------------- control.h: 宽限宏 ----------------
    p, t = load("code/control.h")
    t = sub(t,
            "#define CTRL_RING_TURN_CAP      (0.20f)\n",
            "#define CTRL_RING_TURN_CAP      (0.20f)\n"
            "/* [V5.37] 环岛窗口刚结束、视野还是 LOST 时的宽限(ms)。\n"
            " * 2026-12-08 22:54 右环: RECOVERY 清窗口后画面仍是整片白(path=LOST)、元素不 active,\n"
            " * LOST 分支按\"停车\"处理 -> base 150->0、轮速 ->0, 车停在出口。\n"
            " * 宽限期内按\"元素窗口内 LOST\"走: 转向保持 + base_cmd x 60%。 */\n"
            "#define CTRL_RING_LOST_GRACE_MS (1200U)\n",
            "grace_macro")
    save(p, t)

    # ---------------- control.c ----------------
    p, t = load("code/control.c")
    # 1) 新增状态: 环岛窗口下降沿时刻 + 上一帧窗口状态
    t = sub(t,
            "static float ctrl_trend_lag_f = 0.0f;   // [V5.33] 老定义 trend 的同类滤波(环岛窗口用)\n",
            "static float ctrl_trend_lag_f = 0.0f;   // [V5.33] 老定义 trend 的同类滤波(环岛窗口用)\n"
            "static uint32 ctrl_ring_exit_ms = 0;    // [V5.37] 环岛窗口 1->0 的时刻(LOST 宽限用)\n"
            "static uint8  ctrl_ring_win_last = 0;   // [V5.37] 上一帧的环岛窗口状态\n",
            "grace_state")
    # 2) LOST 分支: 采样时刻 + 宽限
    t = sub(t,
            "            if(element_guidance.active)\n"
            "            {\n"
            "                if(0 == ctrl_element_active_last)\n"
            "                {\n"
            "                    ctrl_element_hold_ratio = ctrl_turn_ratio;\n"
            "                }\n"
            "                ctrl_ratio_limited(ctrl_element_hold_ratio\n"
            "                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n"
            "                ctrl_base_f = (float)ctrl_base_cmd;     // 不在这里缩; 下面的元素块按 LOST 系数缩\n"
            "                ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT;\n"
            "                break;\n"
            "            }\n",
            "            /* [V5.37] \"刚掉线\"的判定: 元素窗口内, 或环岛窗口刚结束的宽限期内。\n"
            "             * 宽限的必要性: 环岛出口是一整片白, RECOVERY 清窗口时视野往往还是 LOST,\n"
            "             * 这时如果按\"元素窗口外\"处理就是 base=0 -> 车停在出口(2026-12-08 22:54 右环)。 */\n"
            "            if((0 != element_guidance.active) ||\n"
            "               ((0 != ctrl_ring_exit_ms) &&\n"
            "                ((now - ctrl_ring_exit_ms) < (uint32)CTRL_RING_LOST_GRACE_MS)))\n"
            "            {\n"
            "                /* [V5.37] 采样时刻从\"元素激活那帧\"改成\"刚进入 LOST 那一帧\":\n"
            "                 * 原来取的是 ENTRY 时的转向(到出环已经是 5 s 前的旧值, 实测约 -50),\n"
            "                 * 加 EXIT2 的 +50 正好 0 -> 出环没有拐弯信号。 */\n"
            "                if((0 == ctrl_element_active_last) ||\n"
            "                   (TRACK_PATH_LOST != ctrl_last_path_state))\n"
            "                {\n"
            "                    ctrl_element_hold_ratio = ctrl_turn_ratio;\n"
            "                }\n"
            "                ctrl_ratio_limited(ctrl_element_hold_ratio\n"
            "                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);\n"
            "                if(0 != element_guidance.active)\n"
            "                {\n"
            "                    ctrl_base_f = (float)ctrl_base_cmd;  // 下面的元素块按 LOST 系数缩\n"
            "                }\n"
            "                else\n"
            "                {\n"
            "                    ctrl_base_f = (float)ctrl_base_cmd * CTRL_ELEMENT_LOST_SCALE;\n"
            "                }\n"
            "                ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT;\n"
            "                break;\n"
            "            }\n",
            "lost_branch")
    # 3) 窗口下降沿记录: 放在函数末尾(ctrl_last_path_state 更新旁边)
    t = sub(t,
            "    ctrl_last_path_state = path_state;\n",
            "    /* [V5.37] 记环岛窗口的下降沿, 给 LOST 宽限用 */\n"
            "    {\n"
            "        uint8 win = ctrl_ring_window();\n"
            "\n"
            "        if((0 == win) && (0 != ctrl_ring_win_last)) { ctrl_ring_exit_ms = now; }\n"
            "        ctrl_ring_win_last = win;\n"
            "    }\n"
            "\n"
            "    ctrl_last_path_state = path_state;\n",
            "ring_falling_edge")
    # 4) reset: 清宽限状态
    t = sub(t,
            "        ctrl_trend_lag_f = 0.0f;\n        ctrl_dev_rate_reset();",
            "        ctrl_trend_lag_f = 0.0f;\n"
            "        ctrl_ring_exit_ms = 0;\n"
            "        ctrl_ring_win_last = 0;\n"
            "        ctrl_dev_rate_reset();",
            "reset_grace")
    save(p, t)
    print("ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
