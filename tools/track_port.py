#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""track_port.py -- 车载视觉观测链的忠实 Python 移植（离线元素算法调参用）。

对应固件
========
工作区 C:\\car\\reworkelement-v2\\znc2-20261202，**2026-12-03 工作副本**：
  * ``code/track.h``  401 行（常量、枚举、外部量全部抄自这里）
  * ``code/track.c``  2922 行（行为逐步对照：L152~L2913）
开关按固件当前**默认值**（track.h / track.c 里的宏）：
  * ``TRACK_W_A_FREEZE = 1``      -> a 冻结在 1390，w_fit/w_resid 只记诊断
  * ``TRACK_GEOM_ENABLE = 1``     -> geom_scan 每帧跑
  * ``TRACK_RING_ENABLE = 0``     -> 环岛状态机被隔离（只留拐点诊断）
  * ``TRACK_CROSS_ENABLE = 0``    -> 十字只做 scan 诊断，不 build、不改中线
  * ``TRACK_THR_MANUAL = 0``      -> 自动大津法
这是"默认不按任何串口键"时车载真正跑的观测链，即 V5.4.6 行为 + V5.12 观测层。

调用
====
    import track_port as tp
    port = tp.TrackPort()                 # 一份独立状态（每个序列一个）
    f0 = port.process(img0)               # img: (120,188) uint8
    f1 = port.process(img1)               # 帧间状态（path_state / 限幅 / a）自动保持
    port.process(img, tick_ms=1234)       # 或显式喂系统时间（ms）

或用 ``make_port()``；``load_frame(path)`` 读 PGM/PNG 成 (120,188) uint8。

已知偏差（用结果下结论前必读）
==============================
1. **时间基准**：固件用 ``system_tick_ms``（1 ms tick，isr 里累加）。本移植默认
   每帧 +20 ms（50 fps 视觉帧）；要精确复现某次录制的毫秒阈值，请显式传
   ``tick_ms=``。受影响的量：``path_state`` / HOLD 120 ms / RECOVERY 60 ms /
   WFOL 400 ms 衰减 / 环岛 900/9000 ms / 十字 3500 ms。
2. **十字锚点的固件 bug（照抄）**：``track_cross_scan()`` 在
   ``track_complete()`` **之前**调用（这是有意设计：要看到补线之前的"实测/
   贴边/断线"三态），但它在入口/出口锚点、斜率拟合里读的是
   ``track_mid_fixed[]`` —— 而该数组此刻还停在 ``track_edges()`` 开头写的
   ``TRACK_W/2 == 94``。于是固件里恒有::

       x_entry == 94, s_entry == 0     （入口斜率永远 0）
       x_exit  == 94, s_exit  == 0
       cross_type 恒为 TRACK_CROSS_TYPE_STRAIGHT（斜入永远判不出来）

   本移植**按源码照抄**，并在 ``Frame.cross_x_entry`` 等字段里保留可核对的值。
   修它应改用 ``track_mid[]`` 或左右边线中点，但那属于改固件行为，不在本移植。
3. ``uint8`` 回绕：固件里 ``uint8`` 减/乘会回绕。唯一影响行为的一处是
   ``track_row_runs()`` 的暗缝合并 ``(uint8)(st[i]-en[m]) <= TRACK_RUN_MERGE_GAP+1``；
   两段有序（st > en）且都在 0..187，回绕等价于整数差，本移植直接写整数比较，
   其余位置按 C 整数提升算。注意 ``track_w_ratio[]`` 在固件里是 **uint16**（a*1000
   约 1390），移植里没有按 uint8 截断。
4. **整数除法方向**：C 的 ``int/int`` 向零截断，Python ``//`` 向下取整。
   凡是可能为负的除法都走 ``idiv()``（向零截断），与固件一致。
5. 大津法用 Python double 复算；固件是 float32。类间方差仍是"严格 > 才更新"，
   阈值仍限幅 ``[50,235]``，灰度平局附近可能差 1 级灰度（不影响阈值限幅后的行为）。
6. 固件里 ``track_geometry_scan()`` 一帧跑两次（``track_width_model()`` 开头一次、
   ``track_complete()`` 之后再一次），本移植保持同样的顺序与参数。
7. 固件 ``track_process()`` 里 ``track_ring_process()`` 之前会先算环岛拐点；本移
   植同样每帧算（即使 RING_ENABLE=0 只有诊断意义）。
8. ``tick_ms`` 不做 uint32 回绕模拟（离线序列不会跑 49 天）。
9. 源码注释与宏值不符（照抄宏值）：``TRACK_CROSS_SINGLE_OPEN_PCT`` 的注释写
   "单边贴边实测宽 >= 模型 150% 才算张开"，但 ``track.h`` L266 的宏值是
   **125**；本移植用 125（与固件编译结果一致）。
"""

from __future__ import annotations

import os
import struct

import numpy as np

# =====================================================================================================================
# 1. 常量（逐条抄自 code/track.h，括号里是 track.h 行号）
# =====================================================================================================================
TRACK_W = 188                       # L23 MT9V03X_W
TRACK_H = 120                       # L24 MT9V03X_H
TRACK_ROI_TOP = 0                   # L25
TRACK_MID_STEP = 6                  # L26
TRACK_UNIFORM_NUM = 20              # L27

TRACK_LOOKAHEAD_ROW = 59            # L30
TRACK_LOOKAHEAD_MIN = 28            # L33
TRACK_LOOKAHEAD_MAX = 119           # L34
TRACK_MIN_WIDTH = 25                # L35
TRACK_MAX_WIDTH = 150               # L36
TRACK_MAX_RUNS = 8                  # L37
TRACK_RUN_MERGE_GAP = 8             # L38
TRACK_BREAK_TOL = 30                # L44
TRACK_SLOPE_LIMIT = 3               # L45
TRACK_LOST_ROWS = 5                 # L46
TRACK_OBSTACLE_PCT = 60             # L47
TRACK_OBSTACLE_ROWS = 8             # L48
TRACK_OBSTACLE_EDGE = 4             # L49

TRACK_THR_MIN = 50                  # L52
TRACK_THR_MANUAL = 0                # L53
TRACK_THR_MAX = 235                 # L54
TRACK_DARK_LEVEL = 120              # L55
TRACK_OVER_MEAN = 225               # L56
TRACK_OVER_THR = 230                # L57
TRACK_OVER_DARK_PCT = 2             # L58

TRACK_WHITEOUT_ROW_PCT = 95         # L61
TRACK_CONTROL_BAND_HALF = 2         # L62
TRACK_CONTROL_MIN_ROWS = 2          # L63
TRACK_PATH_HOLD_MAX_MS = 120        # L64
TRACK_PATH_RECOVERY_MS = 60         # L65
TRACK_WHITEOUT_FOLLOW_MIN_ROWS = 2  # L66
TRACK_WHITEOUT_FOLLOW_SPAN = 5      # L67
TRACK_WHITEOUT_TREND_LIMIT = 60     # L68
TRACK_WHITEOUT_DEV_JUMP_MAX = 60    # L69

TRACK_DEV_STEP_MAX = 12             # L72
TRACK_WFOL_TREND_DECAY_MS = 400     # L73
TRACK_WFOL_TREND_DECAY_NUM = 97     # L74
TRACK_WFOL_TREND_DECAY_DEN = 100    # L75

TRACK_W_VVP = -27                   # L87
TRACK_W_A_DEFAULT = 1390            # L88
TRACK_W_A_FREEZE = 1                # L90
TRACK_W_A_ABS_MIN = 300             # L94
TRACK_W_A_ABS_MAX = 4000            # L95
TRACK_W_A_RATCHET_LO = 50           # L96
TRACK_W_A_RATCHET_HI = 200          # L97
TRACK_W_A_CONFIRM = 3               # L98
TRACK_W_A_LP_DEN = 8                # L99
TRACK_W_SPAN_MIN = 20               # L100
TRACK_W_ROW_MIN = 10                # L101
TRACK_W_FIT_MIN_ROWS = 10           # L102
TRACK_W_FIT_MIN_PCT = 80            # L103
TRACK_W_MIN_PX = 3                  # L104
TRACK_W_MODEL_MAX = 480             # L108

TRACK_OPEN_ROW_LO = 28              # L126
TRACK_OPEN_ROW_HI = 88              # L127
TRACK_OPEN_NEAR_ROW = 59            # L128
TRACK_OPEN_WIDE_PCT = 125           # L129
TRACK_FILL_OPEN_MIN_ROWS = 4        # L130

TRACK_GEOM_ENABLE = 1               # L143
TRACK_GEOM_SCAN_LO = 10             # L144
TRACK_GEOM_SCAN_HI = 118            # L145
TRACK_GEOM_JUMP_PX = 6              # L146
TRACK_GEOM_LANE_PCT_LO = 50         # L147
TRACK_GEOM_LANE_PCT_HI = 170        # L148
TRACK_GEOM_CLIP_EDGE = 2            # L149

TRACK_RING_ENABLE = 0               # L196
TRACK_RING_DIR_DEFAULT = 1          # L201
TRACK_CORNER_GAP_MIN = 6            # L202
TRACK_CORNER_GAP_MAX = 70           # L203
TRACK_CORNER_GAP_OPEN_MAX = 100     # L204
TRACK_CORNER_GAP_OPEN_TOP = 84      # L205
TRACK_CORNER_ROW_MIN = 6            # L207
TRACK_CORNER_ROW_MAX = 112          # L208
TRACK_CORNER_MID_PROM = 7           # L209
TRACK_RING_CONFIRM_FRAMES = 3       # L210
TRACK_RING_INNER_MIN_MS = 800       # L211
TRACK_RING_EXIT_GAP_MIN = 10        # L212
TRACK_RING_ENTER_ROW = 44           # L213
TRACK_RING_INNER_ROW = 60           # L214
TRACK_RING_EXIT_ROW = 46            # L215
TRACK_RING_ALIGN_ROW = 58           # L216
TRACK_RING_PULL_ENTER_BIAS = 30     # L217
TRACK_RING_PULL_EXIT_BIAS = 30      # L218
TRACK_RING_PULL_UP_ROWS = 25        # L219
TRACK_RING_TIMEOUT_MS = 9000        # L220
TRACK_RING_ENTER_TIMEOUT_MS = 900   # L221

TRACK_CROSS_ENABLE = 0              # L250
TRACK_CROSS_ROW_LO = 34             # L251
TRACK_CROSS_ROW_HI = 88             # L252
TRACK_CROSS_TRUST_ROW_HI = 107      # L253
TRACK_CROSS_GAP_MIN = 5             # L254
TRACK_CROSS_GAP_NEAR_ROW = 28       # L255
TRACK_CROSS_OK_BELOW_MIN = 4        # L260
TRACK_CROSS_OK_BELOW_SPAN = 8       # L261
TRACK_CROSS_FIT_MIN = 60            # L262
TRACK_CROSS_KEEP_ROWS = 3           # L264
TRACK_CROSS_SINGLE_OPEN_PCT = 125   # L266
TRACK_CROSS_CONFIRM_FRAMES = 2      # L273
TRACK_CROSS_CLEAR_FRAMES = 4        # L274
TRACK_CROSS_BLEND_FRAMES = 3        # L275
TRACK_CROSS_MAX_MS = 3500           # L276
TRACK_CROSS_FIT_ROWS = 6            # L277
TRACK_CROSS_EXIT_FIT_ROWS = 3       # L278
TRACK_CROSS_SLOPE_LIMIT = 4000      # L279
TRACK_CROSS_MAX_DRIFT = 70          # L280
TRACK_CROSS_OBLIQUE_SLOPE = 2000    # L281
TRACK_CROSS_OBLIQUE_OFFSET = 20     # L282
TRACK_W_SKIP_OPEN_ROWS = 8          # L314

# =====================================================================================================================
# 2. 枚举（track.h L328~L355, track.c L2303~L2305）
# =====================================================================================================================
EDGE_INVALID = 0
EDGE_MEASURED = 1
EDGE_CLIPPED = 2
EDGE_EXTRAPOLATED = 3

MID_INVALID = 0
MID_BOTH_MEASURED = 1
MID_SINGLE_ESTIMATED = 2
MID_EXTRAPOLATED = 3
MID_WHITEOUT = 4
MID_ELEMENT = 5

PATH_LOST = 0
PATH_NORMAL = 1
PATH_HOLD = 2
PATH_RECOVERY = 3
PATH_WHITEOUT_FOLLOW = 4

RING_NONE = 0
RING_SEE = 1
RING_STRAIGHT = 2
RING_ENTER = 3
RING_INNER = 4
RING_EXIT = 5
RING_ALIGN = 6
RING_GO = 7

CROSS_NONE = 0
CROSS_APPROACH = 1
CROSS_RUN = 2
CROSS_EXIT = 3
CROSS_TYPE_NONE = 0
CROSS_TYPE_STRAIGHT = 1
CROSS_TYPE_OBLIQUE = 2
CROSS_CLS_OK = 0
CROSS_CLS_OPEN = 1
CROSS_CLS_OTHER = 2


# =====================================================================================================================
# 3. 小工具：C 语义整数运算
# =====================================================================================================================
def idiv(a, b):
    """C 的 ``int / int``：向零截断（Python ``//`` 是向下取整，负数是错的）。"""
    q = abs(a) // abs(b)
    return q if (a < 0) == (b < 0) else -q


def u8(x):
    """C 的 ``(uint8)`` 强转：低 8 位。"""
    return int(x) & 0xFF


def i16(x):
    """C 的 ``(int16)`` 强转：低 16 位按补码解释。"""
    v = int(x) & 0xFFFF
    return v - 0x10000 if v >= 0x8000 else v


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def med3(a, b, c):
    if ((a <= b) and (b <= c)) or ((c <= b) and (b <= a)):
        return b
    if ((b <= a) and (a <= c)) or ((c <= a) and (a <= b)):
        return a
    return c


# =====================================================================================================================
# 4. Frame：一帧观测量快照
# =====================================================================================================================
ROW_ARRAYS = (
    "left", "right", "mid", "mid_fixed", "mid_filled",
    "left_src", "right_src", "mid_src", "edge_valid", "half_width",
)
SCALARS = (
    # 帧级 / 大津法
    "thr", "mean", "dark_pct", "overexposed",
    # 开口观测
    "open_rows", "open_near", "open_run", "open_pct", "open_white", "open_side",
    # 原始白段几何
    "geom_lane_rows", "geom_full_rows", "geom_clip_l_run", "geom_clip_r_run",
    "geom_lost_l_run", "geom_lost_r_run", "geom_break_l", "geom_break_r",
    "geom_corner_l_row", "geom_corner_l_col", "geom_corner_r_row", "geom_corner_r_col",
    "geom_valley_row", "geom_valley_w", "geom_open_side", "geom_run_max",
    # 宽度模型
    "w_fit", "w_resid", "w_a_milli", "w_valid", "w_est",
    # 十字
    "cross_phase", "cross_type", "cross_gap_lo", "cross_gap_len", "cross_gap_hi",
    "cross_ok_below", "cross_entry_ok", "cross_exit_found", "cross_exit_row",
    "cross_slope", "cross_path_rows",
    # 环岛（诊断）
    "ring_phase", "ring_gap_len_l", "ring_gap_len_r", "ring_gap_open_l", "ring_gap_open_r",
    # 偏差 / 路径
    "la_src", "curv_d2", "curv_ok", "curv_n",
    "dev", "dev_norm", "dev_raw", "trend", "lost_flag", "narrow_flag", "obstacle_side",
    "lookahead_row", "whiteout_rows", "whiteout_run_max", "measured_rows",
    "control_valid", "far_rows", "near_rows", "path_state", "path_confidence",
    "path_hold_ms", "frame_stamp_ms",
    "whiteout_follow_side", "whiteout_follow_rows", "whiteout_follow_ms",
    "tick_ms",
)


class Frame:
    """一帧的观测量快照。字段名 = 固件全局量去掉 ``track_`` 前缀。

    逐行数组是 ``numpy.uint8``（长度 120），标量是 int。
    ``bin_pct`` 是长度 5 的 list（固件 ``track_bin_pct[5]``）。
    """

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def as_dict(self):
        return dict(self.__dict__)

    def __repr__(self):
        return ("Frame(tick=%d thr=%d mean=%d dev=%+d trend=%+d path=%d "
                "open_rows=%d open_pct=%d w_fit=%d la_src=%d)" % (
                    self.tick_ms, self.thr, self.mean, self.dev, self.trend,
                    self.path_state, self.open_rows, self.open_pct, self.w_fit,
                    self.la_src))


class Corner:
    """固件 ``track_corner_struct``。"""

    __slots__ = ("found", "row", "x")

    def __init__(self):
        self.found = 0
        self.row = 0
        self.x = 0


# =====================================================================================================================
# 5. 移植主体
# =====================================================================================================================
class TrackPort:
    """``track_process()`` 的 Python 复刻，一份实例对应固件的一组静态变量。

    生命周期与固件一致：``TrackPort()`` 等价于上电（a 冻结在 1390）；
    逐帧调用 ``process(img)``；``clear()`` 等价于 ``track_clear()``。
    """

    # 可调开关（默认取固件当前宏值；改这些值即"改固件行为"，本移植只为实验方便）
    def __init__(self):
        self.cross_enable = bool(TRACK_CROSS_ENABLE)
        self.ring_enable = bool(TRACK_RING_ENABLE)
        self.geom_enable = bool(TRACK_GEOM_ENABLE)
        self.thr_manual = TRACK_THR_MANUAL
        self.lookahead_row = TRACK_LOOKAHEAD_ROW
        self.running = False                # 固件 track_running（发车才 1）
        self.ring_dir = TRACK_RING_DIR_DEFAULT
        self.ring_row_shift = 0
        self.tick_ms = 0                    # system_tick_ms 的离线替身
        self._tick_step = 20                # 50 fps 视觉帧

        self.img = np.zeros((TRACK_H, TRACK_W), np.uint8)
        self._hist = np.zeros(256, np.int64)

        # 逐行数组（track.c L14~L27）
        self.left = np.zeros(TRACK_H, np.uint8)
        self.right = np.zeros(TRACK_H, np.uint8)
        self.mid = np.zeros(TRACK_H, np.uint8)
        self.mid_fixed = np.zeros(TRACK_H, np.uint8)
        self.half_width = np.zeros(TRACK_H, np.uint8)
        self.edge_valid = np.zeros(TRACK_H, np.uint8)
        self.left_src = np.zeros(TRACK_H, np.uint8)
        self.right_src = np.zeros(TRACK_H, np.uint8)
        self.mid_src = np.zeros(TRACK_H, np.uint8)
        self.mid_filled = np.zeros(TRACK_H, np.uint8)
        self.mid_uniform = np.zeros(TRACK_UNIFORM_NUM, np.uint8)

        # 标量（track.c L29~L122）
        self.threshold = 0
        self.bin_pct = [0, 0, 0, 0, 0]
        self.dev = 0
        self.dev_norm = 0
        self.trend = 0
        self.lost_flag = 0
        self.narrow_flag = 0
        self.overexposed = 0
        self.obstacle_side = 0
        self.mean = 0
        self.dark_pct = 0
        self.whiteout_rows = 0
        self.whiteout_run_max = 0
        self.measured_rows = 0
        self.control_valid = 0
        self.path_state = PATH_LOST
        self.path_confidence = 0
        self.path_hold_ms = 0
        self.frame_stamp_ms = 0
        self.whiteout_follow_side = 0
        self.whiteout_follow_rows = 0
        self.whiteout_follow_ms = 0
        self.far_rows = 0
        self.near_rows = 0

        # 静态状态（track.c L52~L85）
        self.has_valid_path = 0
        self.last_valid_ms = 0
        self.last_evidence_ms = 0
        self.whiteout_follow_since_ms = 0
        self.recovery_since_ms = 0
        self.last_good_dev = 0
        self.last_good_norm = 0
        self.last_good_trend = 0
        self.last_good_half_width = TRACK_W // 2
        self.hold_confidence = 0
        self.sample_last_src = 0
        self.dev_lim = 0
        self.dev_lim_valid = 0
        self.wfol_trend_hold = 0

        self.w_est = 0
        self.la_src = 0
        self.dev_raw = 0

        self.w_a_milli = TRACK_W_A_DEFAULT
        self.w_a_valid = TRACK_W_A_FREEZE
        self.w_a_pending = 0
        self.w_a_hits = 0
        self.w_ratio = np.zeros(TRACK_H, np.uint16)
        self.w_fit = 0
        self.w_resid = 0
        self.curv_d2 = 0
        self.curv_ok = 0
        self.curv_n = 0

        # 开口观测
        self.open_rows = 0
        self.open_near = 0
        self.open_run = 0
        self.open_pct = 0
        self.open_white = 0
        self.open_side = 0

        # geom 观测
        self.geom_lane_rows = 0
        self.geom_full_rows = 0
        self.geom_clip_l_run = 0
        self.geom_clip_r_run = 0
        self.geom_lost_l_run = 0
        self.geom_lost_r_run = 0
        self.geom_break_l = 0
        self.geom_break_r = 0
        self.geom_corner_l_row = 0
        self.geom_corner_l_col = 0
        self.geom_corner_r_row = 0
        self.geom_corner_r_col = 0
        self.geom_valley_row = 0
        self.geom_valley_w = 0
        self.geom_open_side = 0
        self.geom_run_max = 0

        # 十字（track.c L114~L141）
        self.cross_phase = CROSS_NONE
        self.cross_type = CROSS_TYPE_NONE
        self.cross_gap_lo = 255
        self.cross_gap_len = 0
        self.cross_gap_hi = 255
        self.cross_exit_row = 255
        self.cross_slope = 0
        self.cross_path_rows = 0
        self.cross_cls = np.zeros(TRACK_H, np.uint8)
        self.cross_ok_below = 0
        self.cross_entry_ok = 0
        self.cross_y_entry = 0
        self.cross_x_entry = TRACK_W // 2
        self.cross_y_exit = 0
        self.cross_x_exit = TRACK_W // 2
        self.cross_slope_entry = 0
        self.cross_slope_exit = 0
        self.cross_exit_found = 0
        self.cross_last_path = np.zeros(TRACK_H, np.int16)
        self.cross_last_lo = 255
        self.cross_last_hi = 255
        self.cross_last_valid = 0
        self.cross_state_ms = 0
        self.cross_confirm = 0
        self.cross_clear = 0
        self.cross_exit_cnt = 0

        # 环岛（track.c L1883~L1898）
        self.ring_phase = RING_NONE
        self.corner_low_l = Corner()
        self.corner_low_r = Corner()
        self.corner_mid_l = Corner()
        self.corner_mid_r = Corner()
        self.corner_up_l = Corner()
        self.corner_up_r = Corner()
        self.ring_gap_len_l = 0
        self.ring_gap_len_r = 0
        self.ring_gap_open_l = 0
        self.ring_gap_open_r = 0
        self.ring_phase_ms = 0
        self.ring_see_ms = 0
        self.ring_confirm = 0
        self.ring_gap_gone = 0

    # ---------------------------------------------------------------------------------------------------------------
    # 对外接口
    # ---------------------------------------------------------------------------------------------------------------
    def clear(self):
        """等价 ``track_clear()``（track.c L1804~L1873）。a 不清（安装常量）。"""
        self.left[:] = 0
        self.right[:] = TRACK_W - 1
        self.mid[:] = TRACK_W // 2
        self.mid_fixed[:] = TRACK_W // 2
        self.half_width[:] = TRACK_W // 2
        self.edge_valid[:] = 0
        self.left_src[:] = EDGE_INVALID
        self.right_src[:] = EDGE_INVALID
        self.mid_src[:] = MID_INVALID
        self.mid_filled[:] = 0
        self.mid_uniform[:] = TRACK_W // 2
        self.curv_d2 = 0
        self.curv_ok = 0
        self.curv_n = 0
        self.dev = 0
        self.dev_norm = 0
        self.trend = 0
        self.lost_flag = 1
        self.narrow_flag = 0
        self.overexposed = 0
        self.obstacle_side = 0
        self.whiteout_rows = 0
        self.whiteout_run_max = 0
        self.measured_rows = 0
        self.control_valid = 0
        self.path_state = PATH_LOST
        self.path_confidence = 0
        self.path_hold_ms = 0
        self.frame_stamp_ms = 0
        self.whiteout_follow_side = 0
        self.whiteout_follow_rows = 0
        self.whiteout_follow_ms = 0
        self.has_valid_path = 0
        self.last_valid_ms = 0
        self.last_evidence_ms = 0
        self.whiteout_follow_since_ms = 0
        self.recovery_since_ms = 0
        self.last_good_dev = 0
        self.last_good_norm = 0
        self.last_good_trend = 0
        self.last_good_half_width = TRACK_W // 2
        self.hold_confidence = 0
        self.far_rows = 0
        self.near_rows = 0
        self.dev_lim = 0
        self.dev_lim_valid = 0
        self.wfol_trend_hold = 0
        self.w_est = 0
        self.la_src = 0
        self.w_fit = 0
        self.w_valid = self.w_a_valid
        self.open_rows = 0
        self.open_near = 0
        self.open_run = 0
        self.open_pct = 0
        self.open_white = 0
        self.open_side = 0
        self._ring_reset()
        self._cross_reset()

    def set_lookahead(self, row):
        """``track_set_lookahead()``（track.c L1793）。"""
        self.lookahead_row = clamp(int(row), TRACK_LOOKAHEAD_MIN, TRACK_LOOKAHEAD_MAX)

    def set_manual_threshold(self, thr):
        """``track_set_manual_threshold()``（track.c L2919）。0 = 回自动。"""
        self.thr_manual = int(thr) & 0xFF

    def set_running(self, running):
        """``track_set_running()``（track.c L1900）。停车时环岛状态机不推进。"""
        self.running = bool(running)

    def process(self, img, tick_ms=None):
        """单帧入口，严格按 ``track_process()``（track.c L2877~L2913）的顺序。

        参数
        ----
        img      : (120,188) uint8，或可转成该形状的数组（list/np）
        tick_ms  : 系统时间（ms）。None = 上一帧 +20 ms（50 fps）。
        返回
        ----
        Frame
        """
        arr = np.asarray(img)
        if arr.shape != (TRACK_H, TRACK_W):
            raise ValueError("img 形状应为 (%d,%d)，实际 %s" % (TRACK_H, TRACK_W, arr.shape))
        if arr.dtype != np.uint8:
            arr = np.clip(arr, 0, 255).astype(np.uint8)
        self.img = arr

        if tick_ms is None:
            now = self.tick_ms
            self.tick_ms += self._tick_step
        else:
            now = int(tick_ms)
            self.tick_ms = now

        self._otsu()
        if 0 != self.thr_manual:
            self.threshold = self.thr_manual

        self.overexposed = int((self.mean >= TRACK_OVER_MEAN) and
                               (self.threshold >= TRACK_OVER_THR) and
                               (self.dark_pct < TRACK_OVER_DARK_PCT))

        self._edges()
        self._cross_scan()                 # 必须在 _complete() 之前（见模块 docstring 偏差 2）
        self._complete()
        self._geometry_scan(self.w_a_milli)  # 用本帧最终 a 再算一次
        if self.geom_enable:
            self._geom_scan()
        self._ring_process()
        self._limit_slew()
        self._smooth_mid()
        self._cross_process()
        self._resample()
        self._curvature_scan()
        self._count_lost()
        self._detect_narrow()
        self._deviation(now)
        return self._frame(now)

    # ---------------------------------------------------------------------------------------------------------------
    # 4.1 大津法（track.c L186~L272）
    # ---------------------------------------------------------------------------------------------------------------
    def _otsu(self):
        img = self.img
        hist = self._hist
        hist[:] = 0
        flat = img[TRACK_ROI_TOP:TRACK_H, :].reshape(-1)
        np.add.at(hist, flat, 1)

        total = int(hist.sum())
        dark = int(hist[:TRACK_DARK_LEVEL].sum())
        t_idx = np.arange(256, dtype=np.float64)
        fsum = float((t_idx * hist).sum())

        if total > 0:
            self.mean = u8(fsum / float(total) + 0.5)
            self.dark_pct = u8((dark * 100) // total)
            b = [int(hist[:100].sum()), int(hist[100:150].sum()),
                 int(hist[150:190].sum()), int(hist[190:215].sum()),
                 int(hist[215:].sum())]
            self.bin_pct = [u8((bb * 100) // total) for bb in b]
        else:
            self.mean = 0
            self.dark_pct = 0
            # 固件 total==0 时不更新 track_bin_pct[]（保留上一次值），这里照抄。

        # 类间方差，严格 '>' 才更新；w_f <= 0 时 break
        w_b = 0.0
        sum_b = 0.0
        best = -1.0
        best_thr = 100
        for t in range(256):
            ht = int(hist[t])
            w_b += float(ht)
            if w_b <= 0.0:
                continue
            w_f = float(total) - w_b
            if w_f <= 0.0:
                break
            sum_b += float(t) * float(ht)
            m_b = sum_b / w_b
            m_f = (fsum - sum_b) / w_f
            between = w_b * w_f * (m_b - m_f) * (m_b - m_f)
            if between > best:
                best = between
                best_thr = t

        self.threshold = u8(clamp(best_thr, TRACK_THR_MIN, TRACK_THR_MAX))

    # ---------------------------------------------------------------------------------------------------------------
    # 4.2 逐行白段（track.c L281~L317）
    # ---------------------------------------------------------------------------------------------------------------
    @staticmethod
    def _row_runs(row, thr):
        """返回 [(st, en), ...]，最多 TRACK_MAX_RUNS 段，暗缝 <=8 px 的合并。

        固件用全局 track_run_st/en[]；本移植返回 list，语义相同。
        合并判据源码：``(uint8)((uint8)(st[i]-en[m]) <= (uint8)(GAP+1))``，
        两段有序（st > en），等价于整数差 ``st - en <= GAP + 1``（即暗缝 <= 8）。
        """
        runs = []
        x = 0
        n = 0
        while x < TRACK_W:
            while (x < TRACK_W) and (row[x] < thr):
                x += 1
            if x >= TRACK_W:
                break
            st = x
            while (x < TRACK_W) and (row[x] >= thr):
                x += 1
            runs.append([st, x - 1])
            n += 1
            if n >= TRACK_MAX_RUNS:
                break
        if n == 0:
            return []
        m = 0
        for i in range(1, n):
            if (runs[i][0] - runs[m][1]) <= (TRACK_RUN_MERGE_GAP + 1):
                runs[m][1] = runs[i][1]
            else:
                m += 1
                runs[m] = runs[i]
        return [(int(a), int(b)) for a, b in runs[:m + 1]]

    @staticmethod
    def _row_white_pct(row, thr):
        """track.c L152~L165。"""
        return u8((int((row >= thr).sum()) * 100) // TRACK_W)

    def _mid_observed(self, y):
        """track.c L167~L178。"""
        if MID_ELEMENT == self.mid_src[y]:
            return 1
        return int(bool(self.edge_valid[y]) and
                   ((MID_BOTH_MEASURED == self.mid_src[y]) or
                    (MID_SINGLE_ESTIMATED == self.mid_src[y])))

    # ---------------------------------------------------------------------------------------------------------------
    # 4.3 边线跟踪（track.c L326~L562）
    # ---------------------------------------------------------------------------------------------------------------
    def _edges(self):
        left = self.left
        right = self.right
        mid = self.mid
        mid_fixed = self.mid_fixed
        half_width = self.half_width
        edge_valid = self.edge_valid
        left_src = self.left_src
        right_src = self.right_src
        mid_src = self.mid_src
        mid_filled = self.mid_filled
        img = self.img
        thr = self.threshold

        for y in range(TRACK_H):
            edge_valid[y] = 0
            left_src[y] = EDGE_INVALID
            right_src[y] = EDGE_INVALID
            mid_src[y] = MID_INVALID
            mid_filled[y] = 0
            left[y] = 0
            right[y] = TRACK_W - 1
            mid[y] = TRACK_W // 2
            mid_fixed[y] = TRACK_W // 2
            half_width[y] = TRACK_W // 2

        have_prev = 0
        prev_l = 0
        prev_r = TRACK_W - 1
        prev_mid = TRACK_W // 2
        last_y = 0
        slope_l = 0
        slope_r = 0

        for y in range(TRACK_H - 1, TRACK_ROI_TOP - 1, -1):
            row = img[y]
            runs = self._row_runs(row, thr)
            run_n = len(runs)
            found = 0
            pick = 0

            if run_n > 0:
                if 0 == have_prev:
                    # 底行: 优先取包含图像中心的白段, 没有就取最宽的一段
                    for i in range(run_n):
                        if (runs[i][0] <= (TRACK_W // 2)) and (runs[i][1] >= (TRACK_W // 2)):
                            pick = i
                            found = 1
                            break
                    if 0 == found:
                        widest = 0
                        for i in range(run_n):
                            ww = runs[i][1] - runs[i][0]
                            if ww >= widest:
                                widest = ww
                                pick = i
                                found = 1
                else:
                    # 先看有没有白段"包含上一行的中点"
                    for i in range(run_n):
                        if (runs[i][0] <= prev_mid) and (runs[i][1] >= prev_mid):
                            pick = i
                            found = 1
                            break
                    if 0 == found:
                        best_ov = -1000
                        for i in range(run_n):
                            a = runs[i][0]
                            b = runs[i][1]
                            ov = ((b if b < prev_r else prev_r)
                                  - (a if a > prev_l else prev_l))
                            if ov > best_ov:
                                best_ov = ov
                                pick = i
                        if best_ov >= -TRACK_BREAK_TOL:
                            found = 1

            whiteout_row = 0
            if found:
                l = runs[pick][0]
                r = runs[pick][1]
                # 满幅坐标只是候选; 还要验证整行真的够白
                if (l <= 1) and (r >= (TRACK_W - 2)) and \
                        (self._row_white_pct(row, thr) >= TRACK_WHITEOUT_ROW_PCT):
                    found = 0
                    whiteout_row = 1

            if found:
                left_clipped = int(l <= 1)
                right_clipped = int(r >= (TRACK_W - 2))

                if (0 == have_prev) or (last_y <= y):
                    slope_l = 0
                    slope_r = 0
                else:
                    dy = last_y - y
                    dl = idiv(int(l) - int(prev_l), dy)
                    dr = idiv(int(r) - int(prev_r), dy)
                    slope_l = clamp(dl, -TRACK_SLOPE_LIMIT, TRACK_SLOPE_LIMIT)
                    slope_r = clamp(dr, -TRACK_SLOPE_LIMIT, TRACK_SLOPE_LIMIT)

                prev_l = l
                prev_r = r
                prev_mid = (int(l) + int(r)) >> 1
                last_y = y
                have_prev = 1

                left[y] = prev_l
                right[y] = prev_r
                mid[y] = (int(prev_l) + int(prev_r)) >> 1
                left_src[y] = EDGE_CLIPPED if left_clipped else EDGE_MEASURED
                right_src[y] = EDGE_CLIPPED if right_clipped else EDGE_MEASURED
                mid_src[y] = MID_SINGLE_ESTIMATED if (left_clipped or right_clipped) \
                    else MID_BOTH_MEASURED
                edge_valid[y] = 1
                continue

            # ---- 外推分支（白化行与"没找到白段"共用，只有 mid_src 不同）----
            if 0 == have_prev:
                left[y] = 0
                right[y] = TRACK_W - 1
                mid[y] = TRACK_W // 2
                mid_src[y] = MID_WHITEOUT if whiteout_row else MID_INVALID
                left_src[y] = EDGE_INVALID
                right_src[y] = EDGE_INVALID
                continue

            dy = last_y - y
            el = int(prev_l) + slope_l * dy
            er = int(prev_r) + slope_r * dy
            el = clamp(el, 0, TRACK_W - 2)
            er = clamp(er, 1, TRACK_W - 1)
            if el >= er:
                el = prev_l
                er = prev_r
            left[y] = el
            right[y] = er
            mid[y] = (el + er) >> 1
            left_src[y] = EDGE_EXTRAPOLATED
            right_src[y] = EDGE_EXTRAPOLATED
            mid_src[y] = MID_WHITEOUT if whiteout_row else MID_EXTRAPOLATED
            edge_valid[y] = 0
            prev_mid = int(mid[y])
            # 注意: 外推分支**不更新** prev_l/prev_r/last_y/have_prev/slope（固件如此）

    # ---------------------------------------------------------------------------------------------------------------
    # 4.4 宽度模型 + 开口扫描（track.c L573~L716 / L1100~L1171）
    # ---------------------------------------------------------------------------------------------------------------
    def _width_model(self):
        self._geometry_scan(self.w_a_milli)      # 先用当前 a 算本帧开口量

        n = 0
        for y in range(TRACK_H - 1, TRACK_ROI_TOP - 1, -1):
            if MID_BOTH_MEASURED != self.mid_src[y]:
                continue
            if (EDGE_MEASURED != self.left_src[y]) or (EDGE_MEASURED != self.right_src[y]):
                continue
            w = u8(int(self.right[y]) - int(self.left[y]))
            span = int(y) - TRACK_W_VVP
            if (w < TRACK_W_ROW_MIN) or (w > (TRACK_W - 2)):
                continue
            if span < TRACK_W_SPAN_MIN:
                continue
            self.w_ratio[n] = (w * 1000) // span     # uint16（a*1000，约 1390），不能按 uint8 截断
            n += 1
            if n >= TRACK_H:
                break

        self.w_fit = 0
        self.w_resid = 0
        if n < TRACK_W_FIT_MIN_ROWS:
            return

        ratios = np.sort(self.w_ratio[:n].astype(np.int64))
        a_fit = int(ratios[n >> 1])

        good = 0
        good_ref = 0
        for y in range(TRACK_H - 1, TRACK_ROI_TOP - 1, -1):
            if MID_BOTH_MEASURED != self.mid_src[y]:
                continue
            if (EDGE_MEASURED != self.left_src[y]) or (EDGE_MEASURED != self.right_src[y]):
                continue
            w = u8(int(self.right[y]) - int(self.left[y]))
            span = int(y) - TRACK_W_VVP
            if (w < TRACK_W_ROW_MIN) or (w > (TRACK_W - 2)):
                continue
            if span < TRACK_W_SPAN_MIN:
                continue
            w_model = (a_fit * span) // 1000
            tol = w >> 3
            if tol < 4:
                tol = 4
            d = (w - w_model) if w > w_model else (w_model - w)
            if d <= tol:
                good += 1
            w_ref = (self.w_a_milli * span) // 1000
            d_ref = (w - w_ref) if w > w_ref else (w_ref - w)
            if d_ref <= tol:
                good_ref += 1

        if good > 0:
            self.w_fit = u8((good * 100) // n)
        self.w_resid = u8((good_ref * 100) // n)
        if self.w_fit < TRACK_W_FIT_MIN_PCT:
            return
        if TRACK_W_A_FREEZE:
            return
        if self.open_rows >= TRACK_W_SKIP_OPEN_ROWS:
            return

        if self.w_a_valid:
            if (a_fit < (self.w_a_milli * TRACK_W_A_RATCHET_LO) // 100) or \
                    (a_fit > (self.w_a_milli * TRACK_W_A_RATCHET_HI) // 100):
                return
            self.w_a_milli = ((self.w_a_milli * (TRACK_W_A_LP_DEN - 1) + a_fit)
                              // TRACK_W_A_LP_DEN)
        elif (a_fit >= TRACK_W_A_ABS_MIN) and (a_fit <= TRACK_W_A_ABS_MAX):
            if (self.w_a_hits > 0) and \
                    (a_fit >= (self.w_a_pending * 85) // 100) and \
                    (a_fit <= (self.w_a_pending * 115) // 100):
                self.w_a_hits += 1
                self.w_a_pending = (self.w_a_pending * 3 + a_fit) // 4
            else:
                self.w_a_pending = a_fit
                self.w_a_hits = 1
            if self.w_a_hits >= TRACK_W_A_CONFIRM:
                self.w_a_milli = self.w_a_pending
                self.w_a_valid = 1
                self.w_a_hits = 0
        else:
            self.w_a_hits = 0

    def _geometry_scan(self, a_milli):
        """track.c L1100~L1171（开口/几何失效观测量）。"""
        rows = 0
        near = 0
        run = 0
        run_max = 0
        white = 0
        pct_max = 0
        side = 0

        for y in range(TRACK_OPEN_ROW_HI, TRACK_OPEN_ROW_LO - 1, -1):
            span_a = int(y) - TRACK_W_VVP
            if span_a < TRACK_W_SPAN_MIN:
                span_a = TRACK_W_SPAN_MIN
            w_model = (int(a_milli) * span_a) // 1000

            is_open = 0
            pct = 0
            if MID_WHITEOUT == self.mid_src[y]:
                is_open = 1
                pct = 250
                white += 1
                l_clip = 1
                r_clip = 1
            else:
                l_clip = int(self.left[y] <= 1)
                r_clip = int(self.right[y] >= (TRACK_W - 2))
                if self.edge_valid[y] and (w_model > 0):
                    span = int(self.right[y]) - int(self.left[y])
                    p = (span * 100) // w_model
                    if p > 250:
                        p = 250
                    pct = u8(p)
                    if pct >= TRACK_OPEN_WIDE_PCT:
                        is_open = 1

            if 0 == is_open:
                run = 0
                continue

            rows += 1
            if y >= TRACK_OPEN_NEAR_ROW:
                near += 1
            if pct > pct_max:
                pct_max = pct
            run += 1
            if run > run_max:
                run_max = run

            # 张开偏向: 只有单边贴边时才投票
            if l_clip and (0 == r_clip):
                side -= 1
            elif r_clip and (0 == l_clip):
                side += 1

        self.open_rows = u8(rows)
        self.open_near = u8(near)
        self.open_run = u8(run_max)
        self.open_pct = u8(pct_max)
        self.open_white = u8(white)
        self.open_side = 1 if side > 0 else (-1 if side < 0 else 0)

    # ---------------------------------------------------------------------------------------------------------------
    # 4.5 补线 + 中线（track.c L728~L893）
    # ---------------------------------------------------------------------------------------------------------------
    def _fill_open_mid(self):
        if (0 == self.open_white) and (self.open_pct < 240):
            return

        open_rows = 0
        y_low = -1
        for y in range(TRACK_OPEN_ROW_LO, TRACK_OPEN_ROW_HI + 1):
            is_open = 0
            if MID_WHITEOUT == self.mid_src[y]:
                is_open = 1
            elif self.edge_valid[y]:
                span = int(self.right[y]) - int(self.left[y])
                wm = int(self.half_width[y]) * 2
                if (wm > 0) and ((span * 100) >= (wm * TRACK_OPEN_WIDE_PCT)):
                    is_open = 1
            if is_open:
                open_rows += 1
                if y > y_low:
                    y_low = y
        if open_rows < TRACK_FILL_OPEN_MIN_ROWS:
            return

        y_anchor = -1
        for y in range(y_low + 1, TRACK_H):
            if (MID_BOTH_MEASURED == self.mid_src[y]) and self.edge_valid[y]:
                y_anchor = y
                break
        if y_anchor < 0:
            return

        slope = 0
        if ((y_anchor + 1) < TRACK_H) and \
                (MID_BOTH_MEASURED == self.mid_src[y_anchor + 1]) and self.edge_valid[y_anchor + 1]:
            slope = int(self.mid_fixed[y_anchor]) - int(self.mid_fixed[y_anchor + 1])
            slope = clamp(slope, -3, 3)

        base = int(self.mid_fixed[y_anchor])
        for y in range(y_low, TRACK_OPEN_ROW_LO - 1, -1):
            is_open = 0
            if MID_WHITEOUT == self.mid_src[y]:
                is_open = 1
            elif self.edge_valid[y]:
                span = int(self.right[y]) - int(self.left[y])
                wm = int(self.half_width[y]) * 2
                if (wm > 0) and ((span * 100) >= (wm * TRACK_OPEN_WIDE_PCT)):
                    is_open = 1
            if 0 == is_open:
                continue
            m = base + (y_anchor - y) * slope
            m = clamp(m, 0, TRACK_W - 1)
            self.mid_fixed[y] = m
            self.mid_src[y] = MID_SINGLE_ESTIMATED
            self.edge_valid[y] = 1
            self.mid_filled[y] = 1

    def _complete(self):
        """track.c L829~L893。"""
        self._width_model()
        a = int(self.w_a_milli)             # track_debug_w_a_milli = track_w_a_milli

        for y in range(TRACK_H - 1, TRACK_ROI_TOP - 1, -1):
            l = int(self.left[y])
            r = int(self.right[y])
            span = y - TRACK_W_VVP
            if span < TRACK_W_SPAN_MIN:
                span = TRACK_W_SPAN_MIN
            w_row = (a * span) // 1000
            if w_row < TRACK_W_MIN_PX:
                w_row = TRACK_W_MIN_PX
            if w_row > TRACK_W_MODEL_MAX:
                w_row = TRACK_W_MODEL_MAX
            self.half_width[y] = u8(w_row >> 1)

            if (MID_WHITEOUT == self.mid_src[y]) or (MID_EXTRAPOLATED == self.mid_src[y]):
                self.mid_fixed[y] = self.mid[y]
            elif (EDGE_CLIPPED == self.left_src[y]) and (EDGE_MEASURED == self.right_src[y]):
                m = r - int(self.half_width[y])
                self.mid_fixed[y] = u8(0 if m < 0 else m)
                self.mid_src[y] = MID_SINGLE_ESTIMATED
            elif (EDGE_CLIPPED == self.right_src[y]) and (EDGE_MEASURED == self.left_src[y]):
                m = l + int(self.half_width[y])
                self.mid_fixed[y] = u8(TRACK_W - 1 if m > (TRACK_W - 1) else m)
                self.mid_src[y] = MID_SINGLE_ESTIMATED
            else:
                self.mid_fixed[y] = self.mid[y]

        self._fill_open_mid()

        la = clamp(int(self.lookahead_row), TRACK_ROI_TOP, TRACK_H - 1)
        self.w_est = (int(self.half_width[la]) * 2) & 0xFFFF

    # ---------------------------------------------------------------------------------------------------------------
    # 4.6 原始白段几何扫描（track.c L916~L1098）
    # ---------------------------------------------------------------------------------------------------------------
    def _geom_scan(self):
        img = self.img
        thr = self.threshold
        have_prev = 0
        prev_l = 0
        prev_r = TRACK_W - 1
        prev_mid = TRACK_W // 2
        lost_l = lost_r = 0
        lost_l_max = lost_r_max = 0
        clip_l = clip_r = 0
        clip_l_max = clip_r_max = 0
        lane_rows = 0
        full_rows = 0
        run_max = 0
        break_l = 0
        break_r = 0
        cor_l_row = cor_l_col = 0
        cor_r_row = cor_r_col = 0
        valley_row = 0
        valley_w = 0
        side = 0

        for y in range(TRACK_GEOM_SCAN_HI, TRACK_GEOM_SCAN_LO - 1, -1):
            row = img[y]
            runs = self._row_runs(row, thr)
            run_n = len(runs)

            span_a = y - TRACK_W_VVP
            if span_a < TRACK_W_SPAN_MIN:
                span_a = TRACK_W_SPAN_MIN
            w_model = (int(self.w_a_milli) * span_a) // 1000

            left_src = int(self.left_src[y])
            right_src = int(self.right_src[y])

            # 每侧贴边段 / 丢线段
            clip_l = clip_l + 1 if EDGE_CLIPPED == left_src else 0
            clip_r = clip_r + 1 if EDGE_CLIPPED == right_src else 0
            if clip_l > clip_l_max:
                clip_l_max = clip_l
            if clip_r > clip_r_max:
                clip_r_max = clip_r

            lost_l = lost_l + 1 if EDGE_MEASURED != left_src else 0
            lost_r = lost_r + 1 if EDGE_MEASURED != right_src else 0
            if lost_l > lost_l_max:
                lost_l_max = lost_l
            if lost_r > lost_r_max:
                lost_r_max = lost_r

            if run_n > run_max:
                run_max = run_n

            if 0 == run_n:
                have_prev = 0
                continue

            # 选主段：含上一行中点 > 重叠最大 > 最宽
            pick = 0
            if have_prev:
                found = 0
                best = 0
                for i in range(run_n):
                    if (runs[i][0] <= prev_mid) and (prev_mid <= runs[i][1]):
                        best = i
                        found = 1
                        break
                if 0 == found:
                    best_ov = -1000
                    for i in range(run_n):
                        a = runs[i][0]
                        b = runs[i][1]
                        lo = a if a > prev_l else prev_l
                        hi = b if b < prev_r else prev_r
                        ov = hi - lo
                        if ov > best_ov:
                            best_ov = ov
                            best = i
                    found = 1 if best_ov >= -TRACK_BREAK_TOL else 0
                if 0 == found:
                    have_prev = 0
                    continue
                pick = best
            else:
                widest = 0
                for i in range(run_n):
                    ww = runs[i][1] - runs[i][0]
                    if ww > widest:
                        widest = ww
                        pick = i

            l = runs[pick][0]
            r = runs[pick][1]
            w = r - l
            clipped = int((l <= TRACK_GEOM_CLIP_EDGE) or
                          (r >= (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)))
            full = int((l <= 1) and (r >= (TRACK_W - 2)) and
                       (self._row_white_pct(row, thr) >= TRACK_WHITEOUT_ROW_PCT))

            if full:
                full_rows += 1
            if w > valley_w:
                valley_w = w
                valley_row = y

            if (0 == clipped) and (w_model > 0):
                p = (w * 100) // w_model
                if (p >= TRACK_GEOM_LANE_PCT_LO) and (p <= TRACK_GEOM_LANE_PCT_HI):
                    lane_rows += 1

            if have_prev:
                dl = l - prev_l
                dr = r - prev_r
                if dl >= TRACK_GEOM_JUMP_PX:
                    break_l += 1
                    if 0 == cor_l_row:
                        cor_l_row = y
                        cor_l_col = l
                elif dl <= -TRACK_GEOM_JUMP_PX:
                    break_l += 1
                if dr <= -TRACK_GEOM_JUMP_PX:
                    break_r += 1
                    if 0 == cor_r_row:
                        cor_r_row = y
                        cor_r_col = r
                elif dr >= TRACK_GEOM_JUMP_PX:
                    break_r += 1

            if clipped:
                if (l <= TRACK_GEOM_CLIP_EDGE) and (r < (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)):
                    side -= 1
                elif (r >= (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)) and (l > TRACK_GEOM_CLIP_EDGE):
                    side += 1

            prev_l = l
            prev_r = r
            prev_mid = (l + r) // 2
            have_prev = 1

        self.geom_lane_rows = u8(lane_rows)
        self.geom_full_rows = u8(full_rows)
        self.geom_clip_l_run = u8(clip_l_max)
        self.geom_clip_r_run = u8(clip_r_max)
        self.geom_lost_l_run = u8(lost_l_max)
        self.geom_lost_r_run = u8(lost_r_max)
        self.geom_break_l = u8(break_l)
        self.geom_break_r = u8(break_r)
        self.geom_corner_l_row = u8(cor_l_row)
        self.geom_corner_l_col = u8(cor_l_col)
        self.geom_corner_r_row = u8(cor_r_row)
        self.geom_corner_r_col = u8(cor_r_col)
        self.geom_valley_row = u8(valley_row)
        self.geom_valley_w = u8(valley_w)
        self.geom_run_max = u8(run_max)
        self.geom_open_side = 1 if side > 0 else (-1 if side < 0 else 0)

    # ---------------------------------------------------------------------------------------------------------------
    # 4.7 中线限幅 / 中值 / 均匀化（track.c L1191~L1252）
    # ---------------------------------------------------------------------------------------------------------------
    def _limit_slew(self):
        for y in range(TRACK_H - 2, TRACK_ROI_TOP - 1, -1):
            cur = int(self.mid_fixed[y])
            below = int(self.mid_fixed[y + 1])
            delta = cur - below
            if delta > TRACK_MID_STEP:
                cur = below + TRACK_MID_STEP
            elif delta < -TRACK_MID_STEP:
                cur = below - TRACK_MID_STEP
            cur = clamp(cur, 0, TRACK_W - 1)
            self.mid_fixed[y] = cur

    def _smooth_mid(self):
        buf = self.mid_fixed.copy()
        for y in range(TRACK_ROI_TOP + 1, TRACK_H - 1):
            self.mid_fixed[y] = med3(int(buf[y - 1]), int(buf[y]), int(buf[y + 1]))

    @staticmethod
    def _uniform_row(i):
        y = (TRACK_H - 1) - (i * (TRACK_H - 1 - TRACK_ROI_TOP)) // (TRACK_UNIFORM_NUM - 1)
        return clamp(y, TRACK_ROI_TOP, TRACK_H - 1)

    def _resample(self):
        for i in range(TRACK_UNIFORM_NUM):
            self.mid_uniform[i] = self.mid_fixed[self._uniform_row(i)]

    # ---------------------------------------------------------------------------------------------------------------
    # 4.8 曲率（track.c L1262~L1306）
    # ---------------------------------------------------------------------------------------------------------------
    def _curv_point(self, i):
        y = self._uniform_row(i)
        src = int(self.mid_src[y])
        if (MID_BOTH_MEASURED != src) and (MID_SINGLE_ESTIMATED != src):
            return None
        if 0 != self.mid_filled[y]:
            return None
        if (EDGE_MEASURED != self.left_src[y]) and (EDGE_MEASURED != self.right_src[y]):
            return None
        x = int(self.mid_uniform[i])
        if (x <= 6) or (x >= (TRACK_W - 6)):
            return None
        return x

    def _curvature_scan(self):
        tri = ((7, 10, 13), (8, 11, 14), (9, 12, 15))
        d2 = []
        for t in range(3):
            x0 = self._curv_point(tri[t][0])
            if x0 is None:
                continue
            x1 = self._curv_point(tri[t][1])
            if x1 is None:
                continue
            x2 = self._curv_point(tri[t][2])
            if x2 is None:
                continue
            d2.append(i16(x0 - 2 * x1 + x2))

        self.curv_n = u8(len(d2))
        self.curv_ok = 1 if len(d2) > 0 else 0
        if 0 == len(d2):
            return
        if 1 == len(d2):
            self.curv_d2 = d2[0]
            return
        if 2 == len(d2):
            self.curv_d2 = i16((d2[0] + d2[1]) // 2)
            return
        d2.sort()
        self.curv_d2 = d2[1]

    # ---------------------------------------------------------------------------------------------------------------
    # 4.9 丢线 / 窄道（track.c L1313~L1425）
    # ---------------------------------------------------------------------------------------------------------------
    def _count_lost(self):
        valid_rows = 0
        white_rows = 0
        white_run = 0
        white_max = 0
        far_rows = 0
        near_rows = 0
        la = int(self.lookahead_row)
        near = la + 30
        if near > (TRACK_H - 1):
            near = TRACK_H - 1

        for y in range(TRACK_LOOKAHEAD_MIN, TRACK_H):
            if self._mid_observed(y):
                valid_rows += 1
            if MID_WHITEOUT == self.mid_src[y]:
                white_rows += 1
                white_run += 1
                if white_run > white_max:
                    white_max = white_run
            else:
                white_run = 0

        for y in range(la - TRACK_CONTROL_BAND_HALF, la + TRACK_CONTROL_BAND_HALF + 1):
            if (y >= TRACK_ROI_TOP) and (y < TRACK_H) and self._mid_observed(y):
                far_rows += 1
        for y in range(near - TRACK_CONTROL_BAND_HALF, near + TRACK_CONTROL_BAND_HALF + 1):
            if (y >= TRACK_ROI_TOP) and (y < TRACK_H) and self._mid_observed(y):
                near_rows += 1

        self.measured_rows = u8(valid_rows)
        self.whiteout_rows = u8(white_rows)
        self.whiteout_run_max = u8(white_max)
        self.far_rows = u8(far_rows)
        self.near_rows = u8(near_rows)
        self.control_valid = int((valid_rows >= TRACK_LOST_ROWS) and
                                 (far_rows >= TRACK_CONTROL_MIN_ROWS) and
                                 (near_rows >= TRACK_CONTROL_MIN_ROWS) and
                                 (0 == self.overexposed))

    def _detect_narrow(self):
        narrow_rows = 0
        left_rows = 0
        right_rows = 0
        self.narrow_flag = 0
        self.obstacle_side = 0
        for y in range(60, TRACK_H - 15):
            if self.edge_valid[y] and self.edge_valid[y + 15]:
                w0 = int(self.right[y]) - int(self.left[y])
                w1 = int(self.right[y + 15]) - int(self.left[y + 15])
                if (w1 > 20) and ((w0 * 100) < (w1 * TRACK_OBSTACLE_PCT)):
                    dl = int(self.left[y]) - int(self.left[y + 15])
                    dr = int(self.right[y]) - int(self.right[y + 15])
                    narrow_rows += 1
                    if dl > TRACK_OBSTACLE_EDGE:
                        left_rows += 1
                    elif dr < -TRACK_OBSTACLE_EDGE:
                        right_rows += 1
        if narrow_rows >= TRACK_OBSTACLE_ROWS:
            self.narrow_flag = 1
            if left_rows > right_rows:
                self.obstacle_side = -1
            elif right_rows > left_rows:
                self.obstacle_side = 1

    # ---------------------------------------------------------------------------------------------------------------
    # 4.10 偏差 / 路径状态机（track.c L1433~L1791）
    # ---------------------------------------------------------------------------------------------------------------
    def _sample_mid(self, center):
        """track.c L1433~L1458。返回 (ok, mid, half_width)。"""
        for d in range(TRACK_CONTROL_BAND_HALF + 1):
            y1 = center + d
            y2 = center - d
            if (y1 >= TRACK_ROI_TOP) and (y1 < TRACK_H) and self._mid_observed(y1):
                self.sample_last_src = int(self.mid_src[y1])
                return 1, int(self.mid_fixed[y1]), int(self.half_width[y1])
            if (d > 0) and (y2 >= TRACK_ROI_TOP) and (y2 < TRACK_H) and self._mid_observed(y2):
                self.sample_last_src = int(self.mid_src[y2])
                return 1, int(self.mid_fixed[y2]), int(self.half_width[y2])
        return 0, 0, 0

    def _single_edge_row(self, y):
        """track.c L1465~L1484。返回 0 或 (1, side)。"""
        if (0 == self.edge_valid[y]) or (MID_SINGLE_ESTIMATED != self.mid_src[y]):
            return None
        left_measured = (EDGE_MEASURED == self.left_src[y])
        right_measured = (EDGE_MEASURED == self.right_src[y])
        if left_measured == right_measured:
            return None
        return -1 if left_measured else 1

    def _sample_whiteout_edge(self, near):
        """track.c L1486~L1541。返回 (ok, mid, mean_y, side, rows)。"""
        anchor = -1
        anchor_distance = TRACK_H
        anchor_side = 0
        for y in range(60, TRACK_H):
            s = self._single_edge_row(y)
            if s is not None:
                distance = y - near
                if distance < 0:
                    distance = -distance
                if distance < anchor_distance:
                    anchor = y
                    anchor_distance = distance
                    anchor_side = s
        if anchor < 0:
            return None

        mid_sum = 0
        y_sum = 0
        rows = 0
        for y in range(anchor - TRACK_WHITEOUT_FOLLOW_SPAN,
                       anchor + TRACK_WHITEOUT_FOLLOW_SPAN + 1):
            s = self._single_edge_row(y) if (60 <= y < TRACK_H) else None
            if (s is not None) and (s == anchor_side):
                mid_sum += int(self.mid_fixed[y])
                y_sum += y
                rows += 1
        if rows < TRACK_WHITEOUT_FOLLOW_MIN_ROWS:
            return None
        mid = (mid_sum + (rows // 2)) // rows
        mean_y = (y_sum + (rows // 2)) // rows
        return 1, mid, mean_y, anchor_side, rows

    def _deviation(self, now):
        la = int(self.lookahead_row)
        far_mid = TRACK_W // 2
        near_mid = TRACK_W // 2
        hw = TRACK_W // 2
        near_hw = TRACK_W // 2
        dev = self.last_good_dev
        norm = self.last_good_norm
        trend = self.last_good_trend
        observation_valid = 0
        edge_follow_valid = 0
        edge_follow_side = 0
        edge_follow_rows = 0
        la_ok = 0
        la_src = 0

        self.la_src = MID_INVALID
        self.frame_stamp_ms = now

        la = clamp(la, TRACK_ROI_TOP, TRACK_H - 1)
        near = la + 30
        if near > (TRACK_H - 1):
            near = TRACK_H - 1

        if self.control_valid:
            ok, far_mid, hw = self._sample_mid(la)
            la_ok = ok
            la_src = self.sample_last_src

        if la_ok:
            ok, near_mid, near_hw = self._sample_mid(near)
            if ok:
                observation_valid = 1
                self.la_src = la_src
                dev = far_mid - (TRACK_W // 2)
                trend = far_mid - near_mid
                if hw < 1:
                    hw = 1
                norm = clamp(idiv(dev * 100, hw), -100, 100)

        # V5.3: 普通中线不可用时, 要求另一侧有新鲜证据 (WFOL)
        if (0 == observation_valid) and self.has_valid_path and \
                (PATH_LOST != self.path_state) and \
                (self.whiteout_rows > 0) and (0 == self.overexposed):
            res = self._sample_whiteout_edge(near)
            if res is not None:
                _, edge_mid, edge_y, edge_side, edge_rows = res
                trend = self.last_good_trend
                trend = clamp(trend, -TRACK_WHITEOUT_TREND_LIMIT, TRACK_WHITEOUT_TREND_LIMIT)

                if (PATH_WHITEOUT_FOLLOW == self.path_state) and \
                        (0 != self.whiteout_follow_since_ms) and \
                        ((now - self.whiteout_follow_since_ms) > TRACK_WFOL_TREND_DECAY_MS):
                    self.wfol_trend_hold = i16(
                        idiv(self.wfol_trend_hold * TRACK_WFOL_TREND_DECAY_NUM,
                             TRACK_WFOL_TREND_DECAY_DEN))
                    trend = self.wfol_trend_hold
                else:
                    self.wfol_trend_hold = trend

                # trend = far_mid - near_mid, 按边簇实际行距缩放
                offset = idiv(trend * (la - edge_y), (la - near))
                far_mid = clamp(edge_mid + offset, 0, TRACK_W - 1)

                dev = far_mid - (TRACK_W // 2)
                jump = dev - self.last_good_dev
                if (-TRACK_WHITEOUT_DEV_JUMP_MAX <= jump <= TRACK_WHITEOUT_DEV_JUMP_MAX):
                    hw = self.last_good_half_width
                    if hw < 1:
                        hw = 1
                    norm = clamp(idiv(dev * 100, hw), -100, 100)
                    edge_follow_valid = 1
                    edge_follow_side = edge_side
                    edge_follow_rows = edge_rows

        if observation_valid:
            self.has_valid_path = 1
            self.last_valid_ms = now
            self.last_evidence_ms = now
            self.last_good_dev = dev
            self.last_good_norm = norm
            self.last_good_trend = trend
            self.last_good_half_width = hw
            self.whiteout_follow_side = 0
            self.whiteout_follow_rows = 0
            self.whiteout_follow_ms = 0

            if PATH_NORMAL == self.path_state:
                conf = u8(50 + (self.measured_rows * 2))
                self.path_confidence = 100 if conf > 100 else conf
                self.path_hold_ms = 0
                self.recovery_since_ms = 0
            else:
                if 0 == self.recovery_since_ms:
                    self.recovery_since_ms = now
                recovery_elapsed = now - self.recovery_since_ms
                if recovery_elapsed >= TRACK_PATH_RECOVERY_MS:
                    self.path_state = PATH_NORMAL
                    self.path_confidence = 70
                    self.path_hold_ms = 0
                    self.recovery_since_ms = 0
                else:
                    self.path_state = PATH_RECOVERY
                    self.path_confidence = u8(
                        60 + idiv(40 * recovery_elapsed, TRACK_PATH_RECOVERY_MS))
                    self.path_hold_ms = 0
        elif edge_follow_valid:
            conf = u8(40 + edge_follow_rows * 5)
            if PATH_WHITEOUT_FOLLOW != self.path_state:
                self.whiteout_follow_since_ms = now
            self.path_state = PATH_WHITEOUT_FOLLOW
            self.path_confidence = 60 if conf > 60 else conf
            self.path_hold_ms = now - self.last_valid_ms
            self.recovery_since_ms = 0
            self.last_evidence_ms = now
            self.whiteout_follow_side = edge_follow_side
            self.whiteout_follow_rows = u8(edge_follow_rows)
            self.whiteout_follow_ms = now - self.whiteout_follow_since_ms
        else:
            self.recovery_since_ms = 0
            self.whiteout_follow_side = 0
            self.whiteout_follow_rows = 0
            self.whiteout_follow_ms = 0

            if 0 == self.has_valid_path:
                self.path_state = PATH_LOST
                self.path_confidence = 0
            else:
                lost_elapsed = now - self.last_evidence_ms
                if lost_elapsed > TRACK_PATH_HOLD_MAX_MS:
                    self.path_state = PATH_LOST
                    self.path_confidence = 0
                else:
                    if PATH_HOLD != self.path_state:
                        self.hold_confidence = self.path_confidence
                    self.path_state = PATH_HOLD
                    self.path_hold_ms = lost_elapsed
                    self.path_confidence = u8(
                        idiv(self.hold_confidence * (TRACK_PATH_HOLD_MAX_MS - lost_elapsed),
                             TRACK_PATH_HOLD_MAX_MS))
                    dev = self.last_good_dev
                    norm = self.last_good_norm
                    trend = self.last_good_trend

        if PATH_LOST == self.path_state:
            self.lost_flag = 1
            self.path_hold_ms = 0
            dev = 0
            norm = 0
            trend = 0
        else:
            self.lost_flag = 0

        self.dev_raw = dev

        if self.path_state in (PATH_NORMAL, PATH_RECOVERY, PATH_WHITEOUT_FOLLOW):
            if self.dev_lim_valid:
                d = dev - self.dev_lim
                if d > TRACK_DEV_STEP_MAX:
                    dev = self.dev_lim + TRACK_DEV_STEP_MAX
                if d < -TRACK_DEV_STEP_MAX:
                    dev = self.dev_lim - TRACK_DEV_STEP_MAX
            self.dev_lim = dev
            self.dev_lim_valid = 1
            if hw >= 1:
                norm = clamp(idiv(dev * 100, hw), -100, 100)
        else:
            self.dev_lim_valid = 0

        self.dev = dev
        self.dev_norm = norm
        self.trend = trend

    # ---------------------------------------------------------------------------------------------------------------
    # 4.11 环岛（track.c L1902~L2294）。ENABLE=0 时只保留拐点诊断。
    # ---------------------------------------------------------------------------------------------------------------
    def _ring_reset(self):
        self.ring_phase = RING_NONE
        self.ring_phase_ms = 0
        self.ring_see_ms = 0
        self.ring_confirm = 0
        self.ring_gap_gone = 0
        for c in (self.corner_low_l, self.corner_low_r, self.corner_mid_l,
                  self.corner_mid_r, self.corner_up_l, self.corner_up_r):
            c.found = 0
            c.row = 0
            c.x = 0
        self.ring_gap_len_l = 0
        self.ring_gap_len_r = 0
        self.ring_gap_open_l = 0
        self.ring_gap_open_r = 0

    def _ring_row(self, base_row):
        return base_row + self.ring_row_shift

    def _ring_corner_side(self, e, src, low, mid, up):
        """track.c L1943~L2044。返回 (gap_len, gap_open)。"""
        low.found = 0
        low.row = 0
        low.x = 0
        mid.found = 0
        mid.row = 0
        mid.x = 0
        up.found = 0
        up.row = 0
        up.x = 0
        gap_len = 0
        gap_open = 0

        s = -1
        best_len = 0
        best_up_row = -1
        best_low_row = -1
        for y in range(TRACK_CORNER_ROW_MIN, TRACK_CORNER_ROW_MAX + 1):
            if EDGE_MEASURED != src[y]:
                if s < 0:
                    s = y
                if y == TRACK_CORNER_ROW_MAX:
                    ln = y - s + 1
                    if (ln >= TRACK_CORNER_GAP_MIN) and (ln <= TRACK_CORNER_GAP_OPEN_MAX) and \
                            (ln > best_len) and (s > TRACK_CORNER_ROW_MIN) and \
                            ((s - 1) <= TRACK_CORNER_GAP_OPEN_TOP):
                        best_len = ln
                        best_up_row = s - 1
                        best_low_row = -1
                    s = -1
            else:
                if s >= 0:
                    ln = y - s
                    if (ln >= TRACK_CORNER_GAP_MIN) and (ln <= TRACK_CORNER_GAP_MAX) and \
                            (ln > best_len) and (s > TRACK_CORNER_ROW_MIN):
                        best_len = ln
                        best_up_row = s - 1
                        best_low_row = y
                    s = -1

        if best_len > 0:
            up.found = 1
            up.row = u8(best_up_row)
            up.x = int(e[best_up_row])
            gap_len = u8(best_len)
            if best_low_row >= 0:
                low.found = 1
                low.row = u8(best_low_row)
                low.x = int(e[best_low_row])
            else:
                gap_open = 1

        # 中拐点(鼓包) 只做诊断
        first_v = -1
        last_v = -1
        vmin = 255
        vmax = 0
        ymin = -1
        ymax = -1
        for y in range(TRACK_CORNER_ROW_MIN, TRACK_CORNER_ROW_MAX + 1):
            if EDGE_MEASURED != src[y]:
                continue
            v = int(e[y])
            if first_v < 0:
                first_v = v
            last_v = v
            if v < vmin:
                vmin = v
                ymin = y
            if v > vmax:
                vmax = v
                ymax = y
        if (ymin >= 0) and (first_v >= 0):
            ref_lo = first_v if first_v < last_v else last_v
            ref_hi = first_v if first_v > last_v else last_v
            prom_valley = ref_lo - vmin
            prom_peak = vmax - ref_hi
            if (prom_peak >= prom_valley) and (prom_peak >= TRACK_CORNER_MID_PROM):
                mid.found = 1
                mid.row = u8(ymax)
                mid.x = u8(vmax)
            elif prom_valley >= TRACK_CORNER_MID_PROM:
                mid.found = 1
                mid.row = u8(ymin)
                mid.x = u8(vmin)

        return gap_len, gap_open

    def _ring_pull_line(self, row_a, x_a, row_b, x_b):
        """track.c L2050~L2072。"""
        if row_a == row_b:
            return
        den = row_b - row_a
        if row_a < row_b:
            r0, r1 = row_a, row_b
        else:
            r0, r1 = row_b, row_a
        r0 = r0 - TRACK_RING_PULL_UP_ROWS
        if r0 < TRACK_ROI_TOP:
            r0 = TRACK_ROI_TOP
        if r1 > TRACK_H - 1:
            r1 = TRACK_H - 1
        if r1 <= r0:
            return
        for y in range(r0, r1 + 1):
            v = x_a + idiv((x_b - x_a) * (y - row_a), den)
            v = clamp(v, 0, TRACK_W - 1)
            self.mid_fixed[y] = v
            self.mid_src[y] = MID_SINGLE_ESTIMATED
            self.edge_valid[y] = 1
            self.mid_filled[y] = 1

    def _ring_anchor_row(self, from_row):
        """track.c L2077~L2090。返回 (y, x)。"""
        for y in range(from_row + 2, TRACK_H - 1):
            if (MID_BOTH_MEASURED == self.mid_src[y]) and self.edge_valid[y]:
                return y, int(self.mid_fixed[y])
        return TRACK_H - 8, TRACK_W // 2

    def _ring_state_machine(self, now):
        """track.c L2096~L2262。"""
        if self.ring_dir >= 0:      # 右环岛: 岛在右, 出口开口在左
            island_up = self.corner_up_r
            island_gap = self.ring_gap_len_r
            island_open = self.ring_gap_open_r
            outer_up = self.corner_up_l
            outer_gap = self.ring_gap_len_l
            outer_open = self.ring_gap_open_l
            outer_len = self.ring_gap_len_l
        else:                       # 左环岛镜像
            island_up = self.corner_up_l
            island_gap = self.ring_gap_len_l
            island_open = self.ring_gap_open_l
            outer_up = self.corner_up_r
            outer_gap = self.ring_gap_len_r
            outer_open = self.ring_gap_open_r
            outer_len = self.ring_gap_len_r

        ph = self.ring_phase
        if (RING_NONE == ph) or ph not in (RING_SEE, RING_STRAIGHT, RING_ENTER,
                                          RING_INNER, RING_EXIT, RING_ALIGN, RING_GO):
            if 0 != island_gap:
                self.ring_confirm += 1
            else:
                self.ring_confirm = 0
            if self.ring_confirm >= TRACK_RING_CONFIRM_FRAMES:
                self.ring_phase = RING_SEE
                self.ring_see_ms = now
                self.ring_phase_ms = now
                self.ring_confirm = 0
        elif RING_SEE == ph:
            self.ring_phase = RING_STRAIGHT
            self.ring_phase_ms = now
        elif RING_STRAIGHT == ph:
            if (0 != island_gap) and \
                    ((island_up.row >= self._ring_row(TRACK_RING_ENTER_ROW)) or
                     (0 != island_open)):
                self.ring_phase = RING_ENTER
                self.ring_phase_ms = now
            elif (now - self.ring_phase_ms) > TRACK_RING_ENTER_TIMEOUT_MS:
                self.ring_phase = RING_ENTER
                self.ring_phase_ms = now
        elif RING_ENTER == ph:
            if 0 != island_gap:
                if self.ring_dir >= 0:
                    x_corner = int(island_up.x) - TRACK_RING_PULL_ENTER_BIAS
                else:
                    x_corner = int(island_up.x) + TRACK_RING_PULL_ENTER_BIAS
                y_anchor, x_anchor = self._ring_anchor_row(int(island_up.row))
                self._ring_pull_line(int(island_up.row), x_corner, y_anchor, x_anchor)
                self.ring_gap_gone = 0
            else:
                self.ring_gap_gone += 1
            if (self.ring_gap_gone >= TRACK_RING_CONFIRM_FRAMES) or \
                    ((0 != island_gap) and
                     (island_up.row >= self._ring_row(TRACK_RING_INNER_ROW))) or \
                    ((now - self.ring_phase_ms) > TRACK_RING_ENTER_TIMEOUT_MS):
                self.ring_phase = RING_INNER
                self.ring_phase_ms = now
                self.ring_confirm = 0
        elif RING_INNER == ph:
            if (0 != outer_gap) and (0 == outer_open) and (outer_len >= TRACK_RING_EXIT_GAP_MIN):
                self.ring_confirm += 1
            else:
                self.ring_confirm = 0
            if (self.ring_confirm >= TRACK_RING_CONFIRM_FRAMES) and \
                    ((now - self.ring_phase_ms) >= TRACK_RING_INNER_MIN_MS) and \
                    (outer_up.row >= self._ring_row(TRACK_RING_EXIT_ROW)):
                self.ring_phase = RING_EXIT
                self.ring_phase_ms = now
            elif (now - self.ring_see_ms) > TRACK_RING_TIMEOUT_MS:
                self.ring_phase = RING_ALIGN
                self.ring_phase_ms = now
        elif RING_EXIT == ph:
            if 0 != outer_gap:
                if self.ring_dir >= 0:
                    x_corner = int(outer_up.x) + TRACK_RING_PULL_EXIT_BIAS
                else:
                    x_corner = int(outer_up.x) - TRACK_RING_PULL_EXIT_BIAS
                y_anchor, x_anchor = self._ring_anchor_row(int(outer_up.row))
                self._ring_pull_line(int(outer_up.row), x_corner, y_anchor, x_anchor)
                if outer_up.row < self._ring_row(TRACK_RING_ALIGN_ROW):
                    self.ring_phase = RING_ALIGN
                    self.ring_phase_ms = now
            else:
                self.ring_phase = RING_ALIGN
                self.ring_phase_ms = now
        elif RING_ALIGN == ph:
            if 0 != outer_gap:
                if self.ring_dir >= 0:
                    x_corner = int(outer_up.x) + TRACK_RING_PULL_EXIT_BIAS
                else:
                    x_corner = int(outer_up.x) - TRACK_RING_PULL_EXIT_BIAS
                y_anchor, x_anchor = self._ring_anchor_row(int(outer_up.row))
                self._ring_pull_line(int(outer_up.row), x_corner, y_anchor, x_anchor)
            if ((now - self.ring_phase_ms) > 400) or \
                    ((0 == outer_gap) and
                     (MID_BOTH_MEASURED == self.mid_src[self.lookahead_row])):
                self.ring_phase = RING_GO
                self.ring_phase_ms = now
        elif RING_GO == ph:
            if MID_BOTH_MEASURED == self.mid_src[self.lookahead_row]:
                self.ring_phase = RING_NONE
            elif (now - self.ring_phase_ms) > 700:
                self.ring_phase = RING_NONE

    def _ring_process(self):
        """track.c L2268~L2294。"""
        self.ring_gap_len_l, self.ring_gap_open_l = self._ring_corner_side(
            self.left, self.left_src,
            self.corner_low_l, self.corner_mid_l, self.corner_up_l)
        self.ring_gap_len_r, self.ring_gap_open_r = self._ring_corner_side(
            self.right, self.right_src,
            self.corner_low_r, self.corner_mid_r, self.corner_up_r)

        if 0 == self.running:
            self._ring_reset()
            return
        if not self.ring_enable:
            # 固件 TRACK_RING_ENABLE=0: 仍然调用一次状态机（保持静态函数被引用）,
            # 然后每帧把相位打回 NONE, 所以永远不会拉线/入环。
            self._ring_state_machine(self.tick_ms)
            self.ring_phase = RING_NONE
            self.ring_phase_ms = self.tick_ms
            self.ring_confirm = 0
            self.ring_gap_gone = 0
            return
        self._ring_state_machine(self.tick_ms)

    # ---------------------------------------------------------------------------------------------------------------
    # 4.12 十字（track.c L2310~L2875）
    # ---------------------------------------------------------------------------------------------------------------
    def _cross_reset(self):
        self.cross_phase = CROSS_NONE
        self.cross_type = CROSS_TYPE_NONE
        self.cross_gap_lo = 255
        self.cross_gap_len = 0
        self.cross_gap_hi = 255
        self.cross_exit_row = 255
        self.cross_slope = 0
        self.cross_path_rows = 0
        self.cross_ok_below = 0
        self.cross_entry_ok = 0
        self.cross_exit_found = 0
        self.cross_confirm = 0
        self.cross_clear = 0
        self.cross_exit_cnt = 0
        self.cross_last_valid = 0
        self.cross_state_ms = 0

    def _cross_row_class(self, y):
        """track.c L2335~L2369。"""
        if (y < TRACK_ROI_TOP) or (y >= TRACK_H):
            return CROSS_CLS_OTHER
        if MID_WHITEOUT == self.mid_src[y]:
            return CROSS_CLS_OPEN
        if 0 == self.edge_valid[y]:
            return CROSS_CLS_OTHER

        l_clip = int(self.left[y] <= 1)
        r_clip = int(self.right[y] >= (TRACK_W - 2))
        w = int(self.right[y]) - int(self.left[y])

        span = y - TRACK_W_VVP
        if span < TRACK_W_SPAN_MIN:
            span = TRACK_W_SPAN_MIN
        w_model = (int(self.w_a_milli) * span) // 1000
        if 0 == w_model:
            w_model = 1

        if (0 == l_clip) and (0 == r_clip):
            return CROSS_CLS_OPEN if (w * 100 >= w_model * TRACK_OPEN_WIDE_PCT) else CROSS_CLS_OK
        if (0 != l_clip) and (0 != r_clip):
            return CROSS_CLS_OPEN
        # 单边贴边: 只有宽到 150% 以上才算张开
        return CROSS_CLS_OPEN if (w * 100 >= w_model * TRACK_CROSS_SINGLE_OPEN_PCT) \
            else CROSS_CLS_OTHER

    def _cross_row_ok(self, y):
        return int(CROSS_CLS_OK == self._cross_row_class(y))

    def _cross_mean_ok(self, y0, step, max_n):
        """track.c L2380~L2404。返回 (ok, x_mean, y_mean, n)。"""
        sx = 0
        sy = 0
        n = 0
        for i in range(1, int(max_n) + 1):
            y = y0 + i * step
            if (y < TRACK_ROI_TOP) or (y >= TRACK_H):
                break
            if 0 == self._cross_row_ok(y):
                continue
            sx += int(self.mid_fixed[y])
            sy += y
            n += 1
        if 0 == n:
            return 0, 0, 0, 0
        return 1, (sx + (n >> 1)) // n, (sy + (n >> 1)) // n, n

    def _cross_slope_at(self, y0, step, max_n):
        """track.c L2410~L2432。返回 (ok, slope 千分制)。"""
        ok, x_mean, y_mean, n = self._cross_mean_ok(y0, step, max_n)
        if 0 == ok:
            return 0, 0
        if n < 2:
            return 0, 0
        dy = y0 - y_mean
        if 0 == dy:
            return 0, 0
        num = int(self.mid_fixed[y0]) - x_mean
        s = idiv(num * 1000, dy)
        s = clamp(s, -TRACK_CROSS_SLOPE_LIMIT, TRACK_CROSS_SLOPE_LIMIT)
        return 1, s

    def _cross_scan(self):
        """track.c L2440~L2595。诊断部分（与 ENABLE 无关, 每帧都跑）。"""
        self.cross_gap_lo = 255
        self.cross_gap_len = 0
        self.cross_gap_hi = 255
        self.cross_exit_row = 255
        self.cross_ok_below = 0
        self.cross_entry_ok = 0
        self.cross_exit_found = 0
        self.cross_path_rows = 0
        self.cross_type = CROSS_TYPE_NONE

        self.cross_cls[:] = CROSS_CLS_OTHER
        for y in range(TRACK_CROSS_ROW_LO, TRACK_CROSS_ROW_HI + 1):
            self.cross_cls[y] = self._cross_row_class(y)

        # 从近端往远端找第一段够长的连续 OPEN
        found_lo = 255
        found_hi = 255
        found_len = 0
        y = TRACK_CROSS_ROW_HI
        while y >= TRACK_CROSS_ROW_LO:
            if CROSS_CLS_OPEN != self.cross_cls[y]:
                y -= 1
                continue
            run_lo = y
            run_hi = y
            while (run_hi > TRACK_CROSS_ROW_LO) and \
                    (CROSS_CLS_OPEN == self.cross_cls[run_hi - 1]):
                run_hi -= 1
            run_len = run_lo - run_hi + 1
            if run_len >= TRACK_CROSS_GAP_MIN:
                found_lo = run_lo
                found_hi = run_hi
                found_len = run_len
                break
            y = run_hi - 1

        if 0 == found_len:
            return

        self.cross_gap_lo = u8(found_lo)
        self.cross_gap_hi = u8(found_hi)
        self.cross_gap_len = u8(found_len)

        # 口部下方 OK 行数（窗口内计数, 不要求连续）
        ok_below = 0
        for y in range(found_lo + 1,
                       min(found_lo + TRACK_CROSS_OK_BELOW_SPAN, TRACK_CROSS_TRUST_ROW_HI) + 1):
            if self._cross_row_ok(y):
                ok_below += 1
        self.cross_ok_below = u8(ok_below)

        # 入口锚点: 口部下沿往下最近的一行 OK
        y_entry = -1
        for y in range(found_lo + 1, TRACK_CROSS_TRUST_ROW_HI + 1):
            if self._cross_row_ok(y):
                y_entry = y
                break
        if y_entry < 0:
            return
        x_entry = int(self.mid_fixed[y_entry])
        ok_s, s_entry = self._cross_slope_at(y_entry, 1, TRACK_CROSS_FIT_ROWS)
        if 0 == ok_s:
            s_entry = 0

        # 出口锚点: 口部上沿往上最近的一行 OK
        y_exit = -1
        for y in range(found_hi - 1, TRACK_CROSS_ROW_LO - 1, -1):
            if self._cross_row_ok(y):
                y_exit = y
                break
        exit_found = 0
        x_exit = TRACK_W // 2
        s_exit = 0
        if y_exit >= 0:
            ok_s, s_exit_v = self._cross_slope_at(y_exit, -1, TRACK_CROSS_EXIT_FIT_ROWS)
            if 0 != ok_s:
                x_exit = int(self.mid_fixed[y_exit])
                s_exit = s_exit_v
                exit_found = 1
        if 0 == exit_found:
            y_exit = TRACK_CROSS_ROW_LO        # 虚拟出口: 落在 band 下界
            s_exit = s_entry

        self.cross_entry_ok = 1
        self.cross_y_entry = y_entry
        self.cross_x_entry = x_entry
        self.cross_slope_entry = s_entry
        self.cross_exit_found = exit_found
        self.cross_y_exit = y_exit
        self.cross_x_exit = x_exit
        self.cross_slope_exit = s_exit
        self.cross_slope = s_entry

        # 斜入判定
        self.cross_type = CROSS_TYPE_STRAIGHT
        if (s_entry >= TRACK_CROSS_OBLIQUE_SLOPE) or (s_entry <= -TRACK_CROSS_OBLIQUE_SLOPE):
            self.cross_type = CROSS_TYPE_OBLIQUE
        elif 0 != exit_found:
            span0 = y_entry - y_exit
            pred = x_entry - idiv(s_entry * span0, 1000)
            diff = x_exit - pred
            if (diff >= TRACK_CROSS_OBLIQUE_OFFSET) or (diff <= -TRACK_CROSS_OBLIQUE_OFFSET):
                self.cross_type = CROSS_TYPE_OBLIQUE

    def _cross_build(self):
        """track.c L2603~L2727。只有 cross_enable=1 才会被调用。"""
        self.cross_path_rows = 0
        self.cross_exit_row = 255
        if 0 == self.cross_entry_ok:
            return 0
        span = self.cross_y_entry - self.cross_y_exit
        if span < 2:
            return 0

        m0 = -idiv(self.cross_slope_entry * span, 1000)
        exit_found = self.cross_exit_found
        x_exit = self.cross_x_exit
        if 0 != exit_found:
            dx = x_exit - self.cross_x_entry
            if (dx > 100) or (dx < -100):
                exit_found = 0
        if 0 != exit_found:
            m1 = -idiv(self.cross_slope_exit * span, 1000)
            self.cross_exit_row = u8(self.cross_y_exit)
        else:
            xv = self.cross_x_entry + m0
            lim = TRACK_CROSS_MAX_DRIFT
            if (xv - self.cross_x_entry) > lim:
                xv = self.cross_x_entry + lim
            if (xv - self.cross_x_entry) < -lim:
                xv = self.cross_x_entry - lim
            x_exit = xv
            m1 = x_exit - self.cross_x_entry

        prev = self.cross_x_entry
        rows = 0
        for y in range(self.cross_y_entry, self.cross_y_exit - 1, -1):
            t = idiv((self.cross_y_entry - y) * 1000, span)
            t2 = (t * t) // 1000
            t3 = (t2 * t) // 1000
            h00 = 1000 - 3 * t2 + 2 * t3
            h10 = t - 2 * t2 + t3
            h01 = 3 * t2 - 2 * t3
            h11 = t3 - t2
            acc = (h00 * self.cross_x_entry + h10 * m0 +
                   h01 * x_exit + h11 * m1)
            acc = idiv(acc + 500, 1000) if acc >= 0 else idiv(acc - 500, 1000)
            x = acc
            x = clamp(x, 1, TRACK_W - 2)
            if (x - prev) > TRACK_MID_STEP:
                x = prev + TRACK_MID_STEP
            if (x - prev) < -TRACK_MID_STEP:
                x = prev - TRACK_MID_STEP
            prev = x
            self.mid_fixed[y] = x
            self.mid_src[y] = MID_ELEMENT
            self.cross_last_path[y] = x
            rows += 1

        # 从入口锚点继续往近端延伸同一条直线
        acc = 0
        prev = int(self.mid_fixed[self.cross_y_entry])
        for y in range(self.cross_y_entry + 1, TRACK_H):
            acc += self.cross_slope_entry
            x = self.cross_x_entry + (idiv(acc + 500, 1000) if acc >= 0
                                      else idiv(acc - 500, 1000))
            x = clamp(x, 1, TRACK_W - 2)
            if (x - prev) > TRACK_MID_STEP:
                x = prev + TRACK_MID_STEP
            if (x - prev) < -TRACK_MID_STEP:
                x = prev - TRACK_MID_STEP
            prev = x
            self.mid_fixed[y] = x
            self.mid_src[y] = MID_ELEMENT
            self.cross_last_path[y] = x
            rows += 1

        self.cross_last_lo = u8(self.cross_y_exit)
        self.cross_last_hi = u8(TRACK_H - 1)
        self.cross_last_valid = 1 if rows > 0 else 0
        self.cross_path_rows = u8(rows)
        return 1 if rows > 0 else 0

    def _cross_process(self):
        """track.c L2734~L2875。默认 TRACK_CROSS_ENABLE=0 -> 相位打回 NONE。"""
        now = self.tick_ms
        if not self.cross_enable:
            self.cross_phase = CROSS_NONE
            self.cross_path_rows = 0
            self.cross_last_valid = 0
            return
        if 0 == self.running:
            self._cross_reset()
            return
        if RING_NONE != self.ring_phase:
            self._cross_reset()
            return

        seen = int((self.cross_gap_len >= TRACK_CROSS_GAP_MIN) and
                   (0 != self.cross_entry_ok) and
                   (0 == self.open_near) and
                   (self.w_fit >= TRACK_CROSS_FIT_MIN))

        ph = self.cross_phase
        if CROSS_NONE == ph:
            if (0 != seen) and (self.cross_ok_below >= TRACK_CROSS_OK_BELOW_MIN) and \
                    (0 == self.overexposed):
                self.cross_confirm += 1
                if self.cross_confirm >= TRACK_CROSS_CONFIRM_FRAMES:
                    self.cross_phase = CROSS_RUN
                    self.cross_state_ms = now
                    self.cross_confirm = 0
                    self.cross_clear = 0
                    self.cross_exit_cnt = 0
                    self.cross_last_valid = 0
            else:
                self.cross_confirm = 0
        elif CROSS_RUN == ph:
            built = self._cross_build()
            if 0 != built:
                self.cross_clear = 0
            elif 0 != self.cross_last_valid:
                for y in range(self.cross_last_lo, self.cross_last_hi + 1):
                    self.mid_fixed[y] = u8(self.cross_last_path[y])
                    self.mid_src[y] = MID_ELEMENT
                self.cross_path_rows = u8(self.cross_last_hi - self.cross_last_lo + 1)
            if self.open_rows >= TRACK_CROSS_KEEP_ROWS:
                self.cross_clear = 0
            elif self.cross_clear < 255:
                self.cross_clear += 1
            if (self.cross_clear >= TRACK_CROSS_CLEAR_FRAMES) or \
                    ((now - self.cross_state_ms) >= TRACK_CROSS_MAX_MS):
                self.cross_phase = CROSS_EXIT
                self.cross_state_ms = now
                self.cross_exit_cnt = TRACK_CROSS_BLEND_FRAMES
        else:  # CROSS_EXIT
            if 0 != self.cross_last_valid:
                k = TRACK_CROSS_BLEND_FRAMES - self.cross_exit_cnt + 1
                if k > TRACK_CROSS_BLEND_FRAMES:
                    k = TRACK_CROSS_BLEND_FRAMES
                for y in range(self.cross_last_lo, self.cross_last_hi + 1):
                    base = int(self.mid_fixed[y])
                    elem = int(self.cross_last_path[y])
                    out = elem * (TRACK_CROSS_BLEND_FRAMES - k) + base * k
                    v = idiv(out, TRACK_CROSS_BLEND_FRAMES)
                    v = clamp(v, 0, TRACK_W - 1)
                    self.mid_fixed[y] = u8(v)
                    self.mid_src[y] = MID_ELEMENT
            if self.cross_exit_cnt > 0:
                self.cross_exit_cnt -= 1
            else:
                self.cross_phase = CROSS_NONE

    # ---------------------------------------------------------------------------------------------------------------
    # 4.13 Frame 快照
    # ---------------------------------------------------------------------------------------------------------------
    def _frame(self, now):
        f = Frame(
            tick_ms=now,
            thr=int(self.threshold),
            mean=int(self.mean),
            dark_pct=int(self.dark_pct),
            bin_pct=list(self.bin_pct),
            overexposed=int(self.overexposed),
            open_rows=int(self.open_rows),
            open_near=int(self.open_near),
            open_run=int(self.open_run),
            open_pct=int(self.open_pct),
            open_white=int(self.open_white),
            open_side=int(self.open_side),
            geom_lane_rows=int(self.geom_lane_rows),
            geom_full_rows=int(self.geom_full_rows),
            geom_clip_l_run=int(self.geom_clip_l_run),
            geom_clip_r_run=int(self.geom_clip_r_run),
            geom_lost_l_run=int(self.geom_lost_l_run),
            geom_lost_r_run=int(self.geom_lost_r_run),
            geom_break_l=int(self.geom_break_l),
            geom_break_r=int(self.geom_break_r),
            geom_corner_l_row=int(self.geom_corner_l_row),
            geom_corner_l_col=int(self.geom_corner_l_col),
            geom_corner_r_row=int(self.geom_corner_r_row),
            geom_corner_r_col=int(self.geom_corner_r_col),
            geom_valley_row=int(self.geom_valley_row),
            geom_valley_w=int(self.geom_valley_w),
            geom_open_side=int(self.geom_open_side),
            geom_run_max=int(self.geom_run_max),
            w_fit=int(self.w_fit),
            w_resid=int(self.w_resid),
            w_a_milli=int(self.w_a_milli),
            w_valid=int(self.w_a_valid),
            w_est=int(self.w_est),
            cross_phase=int(self.cross_phase),
            cross_type=int(self.cross_type),
            cross_gap_lo=int(self.cross_gap_lo),
            cross_gap_len=int(self.cross_gap_len),
            cross_gap_hi=int(self.cross_gap_hi),
            cross_ok_below=int(self.cross_ok_below),
            cross_entry_ok=int(self.cross_entry_ok),
            cross_exit_found=int(self.cross_exit_found),
            cross_exit_row=int(self.cross_exit_row),
            cross_slope=int(self.cross_slope),
            cross_path_rows=int(self.cross_path_rows),
            cross_x_entry=int(self.cross_x_entry),
            cross_y_entry=int(self.cross_y_entry),
            cross_x_exit=int(self.cross_x_exit),
            cross_y_exit=int(self.cross_y_exit),
            cross_slope_entry=int(self.cross_slope_entry),
            cross_slope_exit=int(self.cross_slope_exit),
            ring_phase=int(self.ring_phase),
            ring_gap_len_l=int(self.ring_gap_len_l),
            ring_gap_len_r=int(self.ring_gap_len_r),
            ring_gap_open_l=int(self.ring_gap_open_l),
            ring_gap_open_r=int(self.ring_gap_open_r),
            ring_up_row_l=int(self.corner_up_l.row),
            ring_up_row_r=int(self.corner_up_r.row),
            la_src=int(self.la_src),
            curv_d2=int(self.curv_d2),
            curv_ok=int(self.curv_ok),
            curv_n=int(self.curv_n),
            dev=int(self.dev),
            dev_norm=int(self.dev_norm),
            dev_raw=int(self.dev_raw),
            trend=int(self.trend),
            lost_flag=int(self.lost_flag),
            narrow_flag=int(self.narrow_flag),
            obstacle_side=int(self.obstacle_side),
            lookahead_row=int(self.lookahead_row),
            whiteout_rows=int(self.whiteout_rows),
            whiteout_run_max=int(self.whiteout_run_max),
            measured_rows=int(self.measured_rows),
            control_valid=int(self.control_valid),
            far_rows=int(self.far_rows),
            near_rows=int(self.near_rows),
            path_state=int(self.path_state),
            path_confidence=int(self.path_confidence),
            path_hold_ms=int(self.path_hold_ms),
            frame_stamp_ms=int(self.frame_stamp_ms),
            whiteout_follow_side=int(self.whiteout_follow_side),
            whiteout_follow_rows=int(self.whiteout_follow_rows),
            whiteout_follow_ms=int(self.whiteout_follow_ms),
        )
        for name in ROW_ARRAYS:
            setattr(f, name, getattr(self, name).copy())
        f.mid_uniform = self.mid_uniform.copy()
        return f


# =====================================================================================================================
# 6. 便捷入口 / 图像读取
# =====================================================================================================================
def make_port():
    """新建一份独立状态的移植实例。"""
    return TrackPort()


_default_port = None


def track_process(img, tick_ms=None):
    """模块级``track_process(img)``：用模块内默认实例，帧间状态自动保持。

    等价于固件的全局变量（``track_left[]`` / ``path_state`` / a ...）。
    **一条连续序列一个默认实例**；要在同一个进程里跑多条序列 / 多组参数，
    请显式 ``port = TrackPort()`` 再 ``port.process(img)``，或先 ``reset_default_port()``。
    """
    global _default_port
    if _default_port is None:
        _default_port = TrackPort()
    return _default_port.process(img, tick_ms=tick_ms)


def reset_default_port():
    """清掉模块级默认实例（等价重新上电）。返回新的 TrackPort。"""
    global _default_port
    _default_port = TrackPort()
    return _default_port


def read_pgm(path):
    """读 PGM（P5/P2，8bit）。返回 (120,188) uint8；不是 120x188 时抛错。"""
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(b"P5") and not data.startswith(b"P2"):
        raise ValueError("not a PGM: %s" % path)
    pos = 2
    tokens = []
    while len(tokens) < 3:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if pos < len(data) and data[pos:pos + 1] == b"#":
            while pos < len(data) and data[pos:pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    w, h, maxv = int(tokens[0]), int(tokens[1]), int(tokens[2])
    if maxv != 255:
        raise ValueError("only 8-bit PGM supported (maxval=%d)" % maxv)
    pos += 1
    arr = np.frombuffer(data[pos:pos + w * h], dtype=np.uint8)
    if arr.size != w * h:
        raise ValueError("truncated PGM: %s" % path)
    return arr.reshape(h, w).copy()


def read_png(path):
    """读 PNG/其他格式（Pillow），转 8bit 灰度，必要时缩到 188x120。"""
    from PIL import Image
    im = Image.open(path).convert("L")
    if im.size != (TRACK_W, TRACK_H):
        im = im.resize((TRACK_W, TRACK_H), Image.BILINEAR)
    return np.asarray(im, dtype=np.uint8).copy()


def load_frame(path):
    """按扩展名读一帧成 (120,188) uint8。"""
    ext = os.path.splitext(str(path))[1].lower()
    if ext == ".pgm":
        return read_pgm(path)
    return read_png(path)


def frame_index(path):
    """从文件名里取帧号（**第一组**数字）；没有数字返回 None。

    仓库里的帧命名都是"帧号在前"：``frame_164399.pgm``、``f_152184.pgm``、
    ``v0015.pgm``、``clean_0015.pgm``、``frame_0067_mean214_3x.png``；
    取第一组数字才能把 ``frame_0067_mean214`` 读成 67 而不是 214，
    把 ``frame_210378_3x`` 读成 210378 而不是 3。
    """
    import re
    nums = re.findall(r"\d+", os.path.basename(str(path)))
    return int(nums[0]) if nums else None
