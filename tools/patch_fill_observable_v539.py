#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_fill_observable_v539.py -- 让"补出来的中线"对控制层可见（环岛里 dev=0 的根因）。

实车证据（`logs/serial_20261210_110123.log` + `osc_20261210_110123.csv`，固件 11:00:55）：

  11:02:17 左环 ENTRY（偏置应为 -100）：
      car_ms  dev  turn  la_src  w_fit  path  open
      66783   -2   39     2      80     1     34      <- 还在测量着
      66783    0   39     2     100     1     51
      66783    0    2     0     100     1     61      <- la_src 变 0(无效), open_rows=61 整幅白
      66783    0  -14     0     100     1     61      <- 之后 dev 恒 0，turn 只剩 bias+trend
      66783    0  -25     0      90     1     61

根因：`element_ref.c` 的补线写 `track_mid_fixed[]`，但把 `track_mid_src[]` 标成
`TRACK_MID_SINGLE_ESTIMATED`，而 `track.c` 的 `track_mid_observed()` 只认

    （TRACK_MID_ELEMENT）  或  （track_edge_valid && (BOTH_MEASURED || SINGLE_ESTIMATED)）

环岛里整幅白，`track_edge_valid`=0，`SINGLE_ESTIMATED` 又不满足第一条 —— 于是**补了线也读不到**：
`track_sample_mid()` 失败 → `la_src=0`、`dev=0` → P 项（Kd*dev）整段失效，环岛里只剩
阶段偏置 + trend 项，所以"补了也不拐"。

改法：三处补线写入统一走 `eref_mark_mid_src()`：
  * 该行有实测边线（`track_edge_valid`）→ 仍标 SINGLE_ESTIMATED（语义不变）；
  * 该行没有实测边线（纯规划线）→ 标 **TRACK_MID_ELEMENT**（track.h 里就写着"元素层规划的路径：
    不是实测但控制层可以据此转向"），这样 dev/la_src 就正常了。
宽度模型/曲率/单边跟随本来就排除了 ELEMENT 行，不受影响。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def sub(t, old, new, label, count=1):
    n = t.count(old)
    if n != count:
        raise SystemExit("锚点[%s] 命中 %d 次(期望 %d)\n%s" % (label, n, count, old[:200]))
    return t.replace(old, new, count)


# 1) 新增 helper（放在 eref_write_mid 之前）
helper = """/* [V5.39] 补线写完之后统一标"来源"。
   原来一律标 TRACK_MID_SINGLE_ESTIMATED，但 track.c 的 track_mid_observed() 要求
   (TRACK_MID_ELEMENT) 或 (track_edge_valid && 实测/单边估计)；
   环岛整幅白时 track_edge_valid=0，于是补了线控制层也读不到 -> la_src=0、dev=0、
   P 项失效（2026-12-10 11:02 左环 ENTRY: dev 恒 0，turn 只剩 bias+trend，车没拐进去）。 */
static void eref_mark_mid_src (uint8 row)
{
    track_mid_src[row] = (uint8)((0 != track_edge_valid[row]) ?
                                 (uint8)TRACK_MID_SINGLE_ESTIMATED :
                                 (uint8)TRACK_MID_ELEMENT);
    track_mid_filled[row] = 1;
}

"""
t = sub(t, "static void eref_write_mid (int row, int x)\n",
        helper + "static void eref_write_mid (int row, int x)\n", "helper")

# 2) eref_write_mid 里的两行
t = sub(t,
        "    track_mid_fixed[row] = (uint8)x;\n"
        "    track_mid_src[row]   = TRACK_MID_SINGLE_ESTIMATED;\n"
        "    track_mid_filled[row] = 1;\n",
        "    track_mid_fixed[row] = (uint8)x;\n"
        "    eref_mark_mid_src((uint8)row);\n",
        "eref_write_mid")

# 3) Ring_Rebuild_Recovery_Border 里的
t = sub(t,
        "        track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);\n"
        "        track_mid_src[row] = TRACK_MID_SINGLE_ESTIMATED;\n"
        "        track_mid_filled[row] = 1;\n",
        "        track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);\n"
        "        eref_mark_mid_src((uint8)row);\n",
        "recovery_border")

# 4) Ring_Rebuild_Fill 里的
t = sub(t,
        "                track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);\n"
        "                track_mid_src[row] = TRACK_MID_SINGLE_ESTIMATED;\n"
        "                track_mid_filled[row] = 1;\n",
        "                track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);\n"
        "                eref_mark_mid_src((uint8)row);\n",
        "rebuild_fill")

data = t.replace("\n", "\r\n").encode("gbk")
assert len(data) > 1000
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("补线来源已修正（V5.39），%d 字节" % len(data))
