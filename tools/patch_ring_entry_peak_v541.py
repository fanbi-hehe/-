#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_entry_peak_v541.py -- 右环"锁上了但进不去"的修法 + 入环判据遥测。

实车数据（`logs/serial_20261210_112201.log`，固件 11:21:42；用户确认那次右环是真的）：

  #2 右环 11:22:49 锁定(br=58)，APPROACH 跑满 220 帧后被清，没进环。
  R 行（每 6 帧取 1，字段 fr/valley/open/wfit/bl/br）:
     fr=20  v=39  open=4   wfit=75  bl=0  br=24
     fr=44  v=54  open=35  wfit=73  bl=0  br=42
     fr=68  v=25  open=38  wfit=83  bl=0  br=50
     fr=92  v=75  open=0   wfit=89  bl=0  br=0     <- 本侧丢线消失(近距离口掠过)
     fr=116 v=88  open=12  wfit=87  bl=0  br=12
     fr=140 v=95  open=27  wfit=0   bl=0  br=61     <- 本侧又整片丢 61 行
     fr=164 v=95  open=0   wfit=0   bl=0  br=61
     fr=188 v=95  open=12  wfit=73  bl=9  br=26
     fr=212 v=95  open=41  wfit=0   bl=40 br=15

入口三条判据的最后一条是

    home_lost + EREF_ENTRY_LOST_TOL(8) >= s_ring_home_lost_peak

而峰值是**同一帧先更新、再比较**的：本侧一旦创下新高(61)，下一帧回落到 50 就永远差 3 行，
于是等到 220 帧超时清窗口 —— 正好对上 fr=140→212 那一段。

改法：
  1. 用**上一帧的峰值**（peak_prev）做比较：本帧创下的新高不会立刻把门槛抬到自己头上。
  2. R 行追加 3 个诊断字段：本侧丢线(20..70 口径)、峰值、是否已掠过近口。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def sub(t, old, new, label):
    n = t.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n---\n%s\n---" % (label, n, old[:220]))
    return t.replace(old, new, 1)


# ---- 1) 诊断量 ----
t = sub(t,
        "static uint8  s_ring_near_mouth_passed = 0U;        /* V5.19: 已经掠过近处那个出环口 */\n",
        "static uint8  s_ring_near_mouth_passed = 0U;        /* V5.19: 已经掠过近处那个出环口 */\n"
        "/* [V5.41] 诊断: APPROACH 入口判据的三条输入, 只给 R 行遥测用 */\n"
        "static uint8  s_dbg_home_lost = 0U;\n"
        "static uint8  s_dbg_peak      = 0U;\n"
        "static uint8  s_dbg_near      = 0U;\n",
        "dbg_vars")

# ---- 2) APPROACH: 留一份旧峰值 + 打诊断 ----
t = sub(t,
        "        if(home_lost > s_ring_home_lost_peak) { s_ring_home_lost_peak = home_lost; }\n"
        "        if(home_lost < EREF_NEAR_MOUTH_LOST_TH)\n",
        "        /* [V5.41] 峰值先留一份旧值: 下面用\"上一帧的峰值\"做比较。\n"
        "         * 原来是同帧先抬峰值再比较, 本帧创下新高(右环实测 61 行)之后,\n"
        "         * 下一帧本侧回落到 50 就永远差 3 行进不去 —— 2026-12-10 11:22 右环就这么超时。 */\n"
        "        peak_prev = s_ring_home_lost_peak;\n"
        "        if(home_lost > s_ring_home_lost_peak) { s_ring_home_lost_peak = home_lost; }\n"
        "        s_dbg_home_lost = home_lost;\n"
        "        s_dbg_peak      = s_ring_home_lost_peak;\n"
        "        if(home_lost < EREF_NEAR_MOUTH_LOST_TH)\n",
        "approach_peak")

# peak_prev 声明（APPROACH case 的开头）
t = sub(t,
        "    case EREF_RING_APPROACH:\n"
        "    {\n"
        "        uint8 home_lost = (1U == direction) ? s_band_lost_l : s_band_lost_r;",
        "    case EREF_RING_APPROACH:\n"
        "    {\n"
        "        uint8 peak_prev;\n"
        "        uint8 home_lost = (1U == direction) ? s_band_lost_l : s_band_lost_r;",
        "peak_prev_decl")

# ---- 3) 比较用 peak_prev ----
t = sub(t,
        "                       (uint16)s_ring_home_lost_peak)\n",
        "                       (uint16)peak_prev)\n",
        "compare_peak_prev")

# ---- 4) near_mouth_passed 变化时同步诊断量 ----
t = sub(t,
        "        if(s_ring_approach_close_frames >= EREF_NEAR_MOUTH_FRAMES)\n"
        "        {\n"
        "            s_ring_near_mouth_passed = 1U;\n"
        "        }\n",
        "        if(s_ring_approach_close_frames >= EREF_NEAR_MOUTH_FRAMES)\n"
        "        {\n"
        "            s_ring_near_mouth_passed = 1U;\n"
        "        }\n"
        "        s_dbg_near = s_ring_near_mouth_passed;\n",
        "dbg_near")

# ---- 5) R 行加三个字段 ----
t = sub(t,
        "            printf(\"R,%lu,%u,%d,%u,%d,%u,%u,%d,%d,%d,%u,%u,%d,%u,%u\\r\\n\",\n",
        "            printf(\"R,%lu,%u,%d,%u,%d,%u,%u,%d,%d,%d,%u,%u,%d,%u,%u,%u,%u,%u\\r\\n\",\n",
        "r_fmt")
t = sub(t,
        "                   (unsigned)s_band_lost_r);\n",
        "                   (unsigned)s_band_lost_r,\n"
        "                   (unsigned)s_dbg_home_lost, (unsigned)s_dbg_peak, (unsigned)s_dbg_near);\n",
        "r_args")

data = t.replace("\n", "\r\n").encode("gbk")
assert len(data) > 1000
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("V5.41 applied, %d bytes" % len(data))
