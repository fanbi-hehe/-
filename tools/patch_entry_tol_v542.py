#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_entry_tol_v542.py -- 放宽入环的本侧丢线容差 8 -> 18（数据驱动）。

用 `tools/version_scoreboard.py` 把四版实车日志排成一张表之后，规律非常干净：

  进了 ENTRY 的窗口：APPROACH 里本侧丢线一路升到 61（整侧饱和）
  没进的窗口：      本侧丢线只到 25~28 / 39~42

  版本         方向 结果  锁定 bl/br open   APPROACH 本侧
  23:03        左   没进  27/0   31          27 -> 25
  23:03        右   进     0/58  10          58 -> 61
  23:03        左   进    56/0   33          56 -> 61
  23:05 基线   右   没进   0/56  12          56 -> 40
  23:05 基线   左   进    41/0   33          41 -> 61
  11:02 V5.37  右   没进   0/57  10          57 -> 39
  11:02 V5.37  左   进    55/0   30          55 -> 61
  11:22 V5.40  左   没进  30/0   28          30 -> 28
  11:22 V5.40  右   没进   0/58  10          58 -> 42
  11:22 V5.40  左   进    55/0   12          55 -> 61

入口判据是 `home_lost + EREF_ENTRY_LOST_TOL >= 峰值`。峰值在锁定那几帧就被抬到 56~58，
所以本侧只回到 39~42 的窗口永远差 14~19 行进不去 —— 4 个"没进"里 3 个是右环，
正好对上用户说的"右环是真的，它没拐进去"。

改法：容差 8 -> 18。仍然保留"比峰值少太多就不拐"的保护
（出环口那种"本侧掉到 20~25"的情况：25 + 18 = 43 < 56，照样拒绝）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = ("#define EREF_ENTRY_LOST_TOL        8                /* [V5.17] ENTRY 时本侧丢线不得比峰值少 8 行以上: "
       "少了 = 这个口正在被甩到车后(出口口), 不拐 */")
new = ("#define EREF_ENTRY_LOST_TOL        18               /* [V5.42] 8 -> 18. 实车(12-10 四版对比):\n"
       "                                                     * 进了 ENTRY 的窗口本侧丢线都升到 61(饱和);\n"
       "                                                     * 没进的只到 25~28 / 39~42, 而峰值在锁定那几帧就到 56~58,\n"
       "                                                     * 8 的容差让它们永远差 14~19 行。18 让 39~42 能进,\n"
       "                                                     * 而出环口那种\"本侧掉到 20~25\"仍然被挡(25+18=43 < 56).\n"
       "                                                     * 原注释: 少了 = 这个口正在被甩到车后(出口口), 不拐 */")

assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)
data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("EREF_ENTRY_LOST_TOL 8 -> 18")
