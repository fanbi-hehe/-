#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""docs_v539.py -- 记录"环岛里 dev 恒为 0"这个根因（V5.39）。"""
import io
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(p):
    return io.open(p, encoding="utf-8").read()


def write(p, t):
    io.open(p, "w", encoding="utf-8", newline="\n").write(t)


HAND = os.path.join(PROJ, "docs", "环岛与遥测_开发与诊断手册.md")
TODO = os.path.join(PROJ, "docs", "待修改清单.md")

sec = """
### 8.20 2026-12-10 11:02：环岛里 `dev` 恒为 0 —— 补的线控制层读不到（V5.39）

**现象**：11:02 左环，状态机一路走到 INSIDE/EXIT（C30/A47/E104/I160/X1 10/X2 18），
但车不拐进去。osc（固件 11:00:55）：

```
car_ms  dev  turn  la_src  w_fit  path  open
66783   -2   39     2      80     1     34      <- 还在测量着，turn 跟着 dev 走
66783    0   39     2     100     1     51
66783    0    2     0     100     1     61      <- la_src 变 0（无效），open_rows=61 整幅白
66783    0  -14     0     100     1     61      <- 之后 dev 恒 0，turn 只剩 bias(−100)+trend
66783    0  -25     0      90     1     61
```

**根因**（不是"补晚了"，是"补了也读不到"）：

| 环节 | 事实 |
| --- | --- |
| `element_ref.c` 补线 | 写 `track_mid_fixed[]`，`track_mid_src[]` 标成 `TRACK_MID_SINGLE_ESTIMATED` |
| `track.c` `track_mid_observed()` | 只认 `TRACK_MID_ELEMENT`，或 `track_edge_valid && (BOTH_MEASURED\\|SINGLE_ESTIMATED)` |
| 环岛内 | 整幅白 → `track_edge_valid` = 0，`SINGLE_ESTIMATED` 又不满足第一条 → **observed = 0** |
| 后果 | `track_sample_mid()` 失败 → `la_src=0`、`dev=0` → **P 项（Kd·dev）整段失效** |

于是环岛里只剩"阶段偏置 + trend"，而 trend 在环口又被岛体轮廓带成 ±110 px（折算 ±160 milli），
把 ±100 的偏置顶掉 —— 这就是"识别了、状态机也对、但车不拐"的完整链条。

**V5.38（同一趟之前先做的）**：补线恢复成"锁定就写"（CONFIRM/APPROACH 也写）。
**V5.39（本次）**：三处补线写入统一走 `eref_mark_mid_src()` ——
有实测边线的行仍标 `SINGLE_ESTIMATED`；**纯规划行（edge_valid=0）标 `TRACK_MID_ELEMENT`**，
`track.h` 里这个枚举的注释就是"元素层规划的路径：不是实测但控制层可以据此转向"。

**离线回归**（`leftring` 147 帧）：相位链与改前**完全一致**；
`dev / la_src` 有 53/147 帧变化，**环内 |dev| 均值 22.5 → 26.8**（原来被丢弃的规划行现在参与）。
`la_src=3` 在这组帧里没出现（这些帧的行大多还有实测边线），今天那种整幅白的场景才会触发。

**上车要看**：ENTRY 段 `la_src` 应不再是 0、`dev` 不再是恒 0；
左环 `turn` 应能到 −150~−200（右环 +150~+200）。
"""

t = read(HAND)
anchor = "## 9. 附录：数据索引（复盘用）"
assert t.count(anchor) == 1
write(HAND, t.replace(anchor, sec + "\n" + anchor, 1))

todo = """
### V5.38 + V5.39（2026-12-10 11:0x）：补线恢复 + 补线对控制层可见

- 用户定版："补线试试，S 弯几乎没有误判"。→ `element_ref.c` 恢复"只要锁定就 `Ring_Rebuild_Fill()`"
  （撤销 V5.34 的 ENTRY 门槛）。
- 11:02 左环仍然不拐：osc 显示 **`la_src=0`、`dev` 恒 0**（`open_rows=61` 整幅白）。
- [x] 根因：补线把 `track_mid_src` 标成 `SINGLE_ESTIMATED`，而 `track_mid_observed()` 在
      `track_edge_valid=0` 时不认它 → `track_sample_mid()` 失败 → P 项失效。
- [x] 修法：三处补线写入统一走 `eref_mark_mid_src()`，纯规划行标 `TRACK_MID_ELEMENT`。
- [x] 回归：`leftring` 相位链不变；环内 |dev| 22.5 → 26.8；53/147 帧 dev 变化。
- [ ] **上车复测**：①ENTRY 段 `la_src` 不再是 0、`dev` 不再恒 0；
      ②左环 `turn` 到 −150~−200、右环 +150~+200；③假锁定代价（APPROACH 4.4 s 的假补线）。
"""
t = read(TODO)
anchor2 = "## 20261208 基础环无阻尼（不是增益问题）"
assert t.count(anchor2) == 1
write(TODO, t.replace(anchor2, todo.strip() + "\n\n" + anchor2, 1))
print("docs updated")
