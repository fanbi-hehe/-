#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_port_v533.py -- 把 V5.32（13:07 那版能过的环岛）移植到 2026-12-08 夜间重构的
基础循迹上。

背景（为什么要动这么多处）：
  * 12-08 夜间把基础循迹重写了：dev 用实测、trend 改成"看前方"、加了 dev 速率(微分)项、
    LOST 头 60 ms 保持。环岛判据依赖的观测量（left/right/mid_fixed/open_rows）**没有变**，
    所以识别不会漂；变的是**转向律**——环岛窗口里多了一份 D 项和一份"看前方"的 trend，
    而环岛的阶段偏置(100/0/100/50 milli)、出环帧数(EXIT1 10 / EXIT2 15)、补线偏移
    全是在"纯 P + 后方 trend + base 12.6~17.1"那套下标定的。
  * 另外 20:2x 有人把 ELEMENT_ENABLE / ELEMENT_REF_FUSE 关成了 0（"复刻 12-02 稳定那套"），
    环岛层整层没编译进去。

本脚本做四件事：
  1. element.h: ELEMENT_ENABLE 0->1, ELEMENT_REF_FUSE 0->1（环岛层重新参与）。
  2. track.h/.c: 额外导出 track_trend_lag（老定义 trend = mid(la)-mid(la+30)），
     并给环岛窗口留一个 dev 帧间限幅的旧值 12（TRACK_DEV_STEP_MAX_RING）。
  3. control.h: 新增 CTRL_RING_LEGACY_STEER(1) —— 环岛窗口内改用 13:07 那版转向律。
  4. control.c: 环岛窗口(候选+active)内 target_ratio = Kd*dev + Kt*trend_lag + Kff*trend_lag
     + bias，**不加 D 项**；窗口外一切照新基础环。
原文件 GBK + CRLF，改完保持原编码。
"""
import io
import os
import shutil
import sys
import time

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BK = os.path.join(os.environ.get("TEMP", "."), "v533_" + time.strftime("%H%M%S"))


def load(rel):
    p = os.path.join(PROJ, rel)
    raw = open(p, "rb").read()
    return p, raw.decode("gbk").replace("\r\n", "\n")


def save(p, text):
    open(p, "wb").write(text.replace("\n", "\r\n").encode("gbk"))


def sub(text, old, new, label, count=1):
    n = text.count(old)
    if n != count:
        raise SystemExit("锚点[%s] 命中 %d 次(期望 %d)\n---\n%s\n---" % (label, n, count, old[:300]))
    return text.replace(old, new, count)


def main():
    os.makedirs(BK, exist_ok=True)

    # ---------------- element.h ----------------
    p, t = load("code/element.h")
    shutil.copy(p, os.path.join(BK, "element.h"))
    t = sub(t,
            "#define ELEMENT_ENABLE              (0)   /* 2026-12-08: 1 -> 0. 复刻 12-02 \"非常稳定\" 那套:",
            "#define ELEMENT_ENABLE              (1)   /* [V5.33] 0 -> 1: 环岛层重新参与（2026-12-08 夜间重构基础循迹后移植 V5.32 环岛）。\n"
            "                                          * 原注释保留: 0 = 复刻 12-02 \"非常稳定\" 那套:",
            "element_enable")
    t = sub(t, "#define ELEMENT_REF_FUSE            (0)",
            "#define ELEMENT_REF_FUSE            (1)   /* [V5.33] 0 -> 1: V5.14 判到环岛时点火参考八态(13:07 那版就是 1) */",
            "element_fuse")
    save(p, t)

    # ---------------- track.h ----------------
    p, t = load("code/track.h")
    shutil.copy(p, os.path.join(BK, "track.h"))
    t = sub(t,
            "#define TRACK_DEV_STEP_MAX             (6)       // dev 每帧最大变化(px).",
            "#define TRACK_DEV_STEP_MAX             (6)       // dev 每帧最大变化(px).\n"
            "#define TRACK_DEV_STEP_MAX_RING        (12)      /* [V5.33] 环岛窗口内回到 13:07 那版的 12:\n"
            "                                                   * 入环/出环时中线一步跳 40+ px, 6 会把基础环的响应拖后 ~7 帧,\n"
            "                                                   * 而环岛的偏置/帧数就是按 12 标定的. 环岛外仍是 6. */",
            "track_dev_step_ring")
    t = sub(t,
            "extern int16  track_trend;",
            "extern int16  track_trend;                              // 远处相对近处的横向变化(px), 用来看弯的急缓\n"
            "extern int16  track_trend_lag;                          // [V5.33] 老定义 trend = mid(la)-mid(la+30),\n"
            "                                                        //   只给环岛窗口的 13:07 转向律用; 基础环用上面那个(看前方)",
            "track_trend_lag_decl")
    save(p, t)

    # ---------------- track.c ----------------
    p, t = load("code/track.c")
    shutil.copy(p, os.path.join(BK, "track.c"))
    t = sub(t,
            "int16 track_trend              = 0;\n",
            "int16 track_trend              = 0;\n"
            "int16 track_trend_lag          = 0;             // [V5.33] 老定义 trend(后方两点差), 环岛窗口专用\n",
            "track_trend_lag_def")
    t = sub(t,
            "    int16 trend = track_last_good_trend;\n",
            "    int16 trend = track_last_good_trend;\n"
            "    int16 trend_lag = track_last_good_trend;    // [V5.33] 老定义 trend, 不受\"看前方\"改写\n",
            "trend_lag_local")
    t = sub(t,
            "        dev = far_mid - (TRACK_W / 2);\n        trend = far_mid - near_mid;\n",
            "        dev = far_mid - (TRACK_W / 2);\n        trend = far_mid - near_mid;\n"
            "        trend_lag = trend;                          // [V5.33] 老定义: 后面那个点减前面\n",
            "trend_lag_meas")
    t = sub(t,
            "            // trend = far_mid - near_mid. Scale it by the actual row distance of the edge cluster.\n",
            "            trend_lag = trend;                          // [V5.33]\n\n"
            "            // trend = far_mid - near_mid. Scale it by the actual row distance of the edge cluster.\n",
            "trend_lag_wfol")
    t = sub(t,
            "                dev = track_last_good_dev;\n"
            "                norm = track_last_good_norm;\n"
            "                trend = track_last_good_trend;\n",
            "                dev = track_last_good_dev;\n"
            "                norm = track_last_good_norm;\n"
            "                trend = track_last_good_trend;\n"
            "                trend_lag = trend;                      // [V5.33]\n",
            "trend_lag_hold")
    t = sub(t,
            "            dev   = track_last_good_dev;\n"
            "            norm  = track_last_good_norm;\n"
            "            trend = track_last_good_trend;\n",
            "            dev   = track_last_good_dev;\n"
            "            norm  = track_last_good_norm;\n"
            "            trend = track_last_good_trend;\n"
            "            trend_lag = trend;                          // [V5.33]\n",
            "trend_lag_lost_hold")
    t = sub(t,
            "            dev = 0;\n"
            "            norm = 0;\n"
            "            trend = 0;\n",
            "            dev = 0;\n"
            "            norm = 0;\n"
            "            trend = 0;\n"
            "            trend_lag = 0;                              // [V5.33]\n",
            "trend_lag_lost_zero")
    t = sub(t,
            "    track_trend = trend;\n",
            "    track_trend = trend;\n    track_trend_lag = trend_lag;\n",
            "track_trend_lag_out")
    # dev 帧间限幅: 环岛窗口用 12
    t = sub(t,
            "        if(track_dev_lim_valid)\n"
            "        {\n"
            "            int16 d = (int16)(dev - track_dev_lim);\n"
            "\n"
            "            if(d > TRACK_DEV_STEP_MAX)  { dev = (int16)(track_dev_lim + TRACK_DEV_STEP_MAX); }\n"
            "            if(d < -TRACK_DEV_STEP_MAX) { dev = (int16)(track_dev_lim - TRACK_DEV_STEP_MAX); }\n"
            "        }\n",
            "        if(track_dev_lim_valid)\n"
            "        {\n"
            "            int16 d = (int16)(dev - track_dev_lim);\n"
            "            /* [V5.33] 环岛窗口(候选/active)回到 13:07 那版的 12 px/帧:\n"
            "               入环时中线一步跳 40~60 px, 6 会把基础环拖后 7 帧, 而环岛的偏置与出环帧数按 12 标定. */\n"
            "            int16 step_max = TRACK_DEV_STEP_MAX;\n"
            "\n"
            "            if((0 != element_ref_ring_active()) || (0U != element_ref_ring_candidate()))\n"
            "            {\n"
            "                step_max = TRACK_DEV_STEP_MAX_RING;\n"
            "            }\n"
            "            if(d > step_max)  { dev = (int16)(track_dev_lim + step_max); }\n"
            "            if(d < -step_max) { dev = (int16)(track_dev_lim - step_max); }\n"
            "        }\n",
            "dev_step_ring")
    save(p, t)

    # ---------------- control.h ----------------
    p, t = load("code/control.h")
    shutil.copy(p, os.path.join(BK, "control.h"))
    t = sub(t,
            "#define CTRL_DEV_RATE_ENABLE    (1)\n",
            "#define CTRL_DEV_RATE_ENABLE    (1)\n"
            "/* [V5.33] 环岛窗口内改用 13:07 那版转向律(纯 P + 后方 trend, 不加 D 项).\n"
            " * 为什么: 环岛的阶段偏置(入环 100/环内 0/EXIT1 100/EXIT2 50 milli)、出环帧数、\n"
            " *   补线偏移都是在\"没有 D 项 + trend 看后方 + base 12.6~17.1\"那套下标定的;\n"
            " *   新基础环的 D 项在入环那一下能多给 30~60 milli(dev 被 120 px/s 限幅),\n"
            " *   等于把 AB 实测调好的偏置又加了一档. 想用新律试环岛就把它改 0. */\n"
            "#define CTRL_RING_LEGACY_STEER  (1)\n",
            "ctrl_ring_legacy")
    save(p, t)

    # ---------------- control.c ----------------
    p, t = load("code/control.c")
    shutil.copy(p, os.path.join(BK, "control.c"))
    t = sub(t,
            "static float ctrl_trend_f = 0.0f;\n",
            "static float ctrl_trend_f = 0.0f;\n"
            "static float ctrl_trend_lag_f = 0.0f;   // [V5.33] 老定义 trend 的同类滤波(环岛窗口用)\n",
            "trend_lag_f")
    t = sub(t,
            "extern uint8 element_ref_ring_candidate (void);   /* [V5.31] 环岛候选(锁上之前 10 帧)也要降速 */\n",
            "extern uint8 element_ref_ring_candidate (void);   /* [V5.31] 环岛候选(锁上之前 10 帧)也要降速 */\n"
            "\n"
            "/* [V5.33] 环岛窗口 = 环岛 active 或 已进入候选(锁定前 10 帧).\n"
            "   窗口内: 速度锁 18x相位系数 + 转向走 13:07 那版律; 窗口外一切照新基础环. */\n"
            "static uint8 ctrl_ring_window (void)\n"
            "{\n"
            "    if((0 != element_guidance.active) && (ELEMENT_TYPE_RING == element_guidance.type)) { return 1U; }\n"
            "    return (0U != element_ref_ring_candidate()) ? 1U : 0U;\n"
            "}\n",
            "ring_window_fn")
    t = sub(t,
            "    ctrl_dev_f = 0.0f;\n    ctrl_trend_f = 0.0f;\n    ctrl_turn_ratio = 0.0f;",
            "    ctrl_dev_f = 0.0f;\n    ctrl_trend_f = 0.0f;\n    ctrl_trend_lag_f = 0.0f;\n    ctrl_turn_ratio = 0.0f;",
            "reset1")
    t = sub(t,
            "        ctrl_dev_f = 0.0f;\n        ctrl_trend_f = 0.0f;\n        ctrl_dev_rate_reset();",
            "        ctrl_dev_f = 0.0f;\n        ctrl_trend_f = 0.0f;\n        ctrl_trend_lag_f = 0.0f;\n        ctrl_dev_rate_reset();",
            "reset2")
    t = sub(t,
            "            ctrl_dev_f = 0.0f;\n            ctrl_trend_f = 0.0f;\n",
            "            ctrl_dev_f = 0.0f;\n            ctrl_trend_f = 0.0f;\n"
            "            ctrl_trend_lag_f = 0.0f;\n",
            "reset3")
    t = sub(t,
            "            ctrl_trend_f += filter_alpha * ((float)trend_sample - ctrl_trend_f);\n",
            "            ctrl_trend_f += filter_alpha * ((float)trend_sample - ctrl_trend_f);\n"
            "            ctrl_trend_lag_f += filter_alpha * ((float)track_trend_lag - ctrl_trend_lag_f);\n",
            "lag_filter")
    t = sub(t,
            "            target_ratio = ((ctrl_dev_kp * ctrl_dev_f + dev_rate_term) * dev_gain +\n"
            "                            ctrl_trend_kp * ctrl_trend_f +\n"
            "                            ctrl_trend_ff * (float)track_trend +\n"
            "                            ctrl_curv_ff_term()) * ctrl_steer_sign;\n",
            "#if CTRL_RING_LEGACY_STEER\n"
            "            if(0 != ctrl_ring_window())\n"
            "            {\n"
            "                /* [V5.33] 移植 13:07 那版(V5.24 环岛)的转向律:\n"
            "                 *   ratio = Kd*dev + Kt*trend_lag + Kff*trend_lag  (无 D 项, trend 看后方)\n"
            "                 * 环岛阶段偏置与出环帧数就是按这套标定的; la2 增益默认 1.0, 不改变结果. */\n"
            "                target_ratio = ((ctrl_dev_kp * ctrl_dev_f) * dev_gain +\n"
            "                                ctrl_trend_kp * ctrl_trend_lag_f +\n"
            "                                ctrl_trend_ff * (float)track_trend_lag +\n"
            "                                ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
            "            }\n"
            "            else\n"
            "#endif\n"
            "            {\n"
            "                target_ratio = ((ctrl_dev_kp * ctrl_dev_f + dev_rate_term) * dev_gain +\n"
            "                                ctrl_trend_kp * ctrl_trend_f +\n"
            "                                ctrl_trend_ff * (float)track_trend +\n"
            "                                ctrl_curv_ff_term()) * ctrl_steer_sign;\n"
            "            }\n",
            "ring_legacy_steer")
    # 速度锁条件改用同一个 helper
    t = sub(t,
            "    if(((0 != element_guidance.active) && (ELEMENT_TYPE_RING == element_guidance.type))\n"
            "       || (0U != element_ref_ring_candidate()))\n",
            "    if(0 != ctrl_ring_window())        /* [V5.33] 与转向律同一个窗口判据 */\n",
            "ring_speed_lock")
    save(p, t)

    print("patched. backups in", BK)
    return 0


if __name__ == "__main__":
    sys.exit(main())
