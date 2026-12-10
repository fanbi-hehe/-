#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_white_straight_ring_v540.py -- "全白直行"不许在环岛里生效。

用户的原话是对的：**"感觉是控制律那边一改给这个改错了"**。

追到的提交：
    fe41031  2026-12-08 22:21  feat(track): 全白直行 —— 十字/大片白期间走直线, 不做补线

它做的事（`track.c` track_deviation 尾部，状态机之后做最后覆盖）：

    if(((0 == track_control_valid) || (whiteout_rows >= 12)) &&
       (whiteout_rows >= 8) && (0 == overexposed) && (0 != has_valid_path))
        -> 连续 40 ms 后:
             dev = 0; norm = 0; trend = 0;
             track_path_state = TRACK_PATH_NORMAL;   // 强制 NORMAL
             track_white_straight = 1;               // 最长 1500 ms

而环岛口正是 `control_valid == 0`（前瞻带里没有实测中线）+ 一大片白 ——
**于是环岛里 dev/trend 被强行归零、状态还被钉成 NORMAL**，与 2026-12-10 的实车 osc
完全对得上：

    car_ms  dev  turn  la_src  w_fit  path  open
    66783    0    2     0     100     1     61     <- dev=0 而 path=1(NORMAL)，open_rows=61

时间线也解释了"为什么 12-08 13:07 能过、之后就不行"：13:07 那版还没有这个功能（22:21 才加）。

改法：加了环岛窗口判断 —— 环岛 active / 已进入候选时，全白直行**不生效**（ws=0 并清计时），
环岛里就按补出来的中线 + 偏置走。十字不受影响。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "track.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = """        if(((0 == track_control_valid) ||
            (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS)) &&
           (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 == track_overexposed) &&
           (0 != track_has_valid_path))
"""
new = """        /* [V5.40] 环岛里不许"全白直行"：环岛口就是 control_valid==0 + 一大片白,
         * 这条会把环岛里的 dev/trend 强行归零、状态钉成 NORMAL(2026-12-10 11:02 osc:
         * dev=0 / la_src=0 / path=1 / open_rows=61), 车于是直着冲出环岛口。
         * 十字仍然照旧(十字不在环岛窗口里)。 */
        if(((0 == track_control_valid) ||
            (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS)) &&
           (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 == track_overexposed) &&
           (0 != track_has_valid_path) &&
           (0 == element_ref_ring_active()) &&
           (0U == element_ref_ring_candidate()))
"""
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)

data = t.replace("\n", "\r\n").encode("gbk")
assert len(data) > 1000
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("全白直行已在环岛窗口内禁用（V5.40）")
