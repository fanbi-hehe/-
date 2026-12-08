#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""docs_v536.py -- 记录"非环岛段交回 24"这个决定（用户 22:58 定版）。"""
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
### 8.18 2026-12-08 23:00：非环岛段交回 24（V5.36）

FUSE=0（§8.17）之后，V5.14 的元素窗口还在干两件事，把车速按在 18：

1. `base_scale = ELEMENT_RING_BASE_SCALE(85)`；
2. `ctrl_sched_cap()` 一见到 `element_guidance.active` 就 `return 18`。

22:24 那批 1132 帧里这个窗口覆盖 **63.5%** 的运行时间 —— base 24 的今天等于整趟少跑 ~25%。
用户定版："非环岛段交回 24"。

**改动**

| 位置 | 改动 |
| --- | --- |
| `element.h` | `ELEMENT_RING_BASE_SCALE` 85 → **100**（只影响"V5.14 判成 RING"的旁观窗口） |
| `control.c` `ctrl_sched_cap()` | 压到 18 只对**真接管**生效：十字窗口（`ELEMENT_TYPE_CROSS`）或已到 ENTRY 的环岛窗口（`ctrl_ring_window()`）；其他情况走 d2 调度（直道 24 / 弯 24→19） |

**为什么真环岛不受影响**：环岛段 base 由 `control.c` 的环岛锁速给（18 × 相位系数 =
12.6 / 15.3 / 17.1），比 18 还低，这条 cap 本来就不生效；`element.c` 参考分支的
90/70/85/95 也没动。

**验证**（csim）

| 帧集 | 结果 |
| --- | --- |
| 22:24 那批 1132 帧 | `el base` 由 85 → **100**，环岛激活仍 **0.0%**，速度交回 d2 调度 |
| `leftring` 147 帧 | 相位链 `0(9)/2(3)/3(26)/4(82)/5(10)/6(17)` 不变；`el base` 90/70/85 不变 |
| `rightring` 81 帧 | 相位链 `0(32)/2(16)/3(16)/4(17)` 不变；`el base` 90/70/85 不变 |

**上车要看**：环岛段仍是 12.6/15.3/17.1（osc ch6 = 126/153/171）；非环岛段应能到 24（ch6=240）。
如果某些弯突然变"冲"，说明那段原来就是靠 85% 的降速撑着的，把 `ELEMENT_RING_BASE_SCALE`
退回 92~95 折中。
"""

t = read(HAND)
anchor = "## 9. 附录：数据索引（复盘用）"
assert t.count(anchor) == 1
write(HAND, t.replace(anchor, sec + "\n" + anchor, 1))

todo = """
### V5.36（2026-12-08 23:00，未编译）：非环岛段交回 24

- 用户定版："非环岛段交回 24"。FUSE=0 之后 V5.14 的窗口仍用 `base_scale=85` +
  `ctrl_sched_cap()` 的 `element → 18` 把车速按住在 18，占 22:24 那批帧的 63.5%。
- [x] `element.h`：`ELEMENT_RING_BASE_SCALE` 85 → **100**
- [x] `control.c` `ctrl_sched_cap()`：18 只对十字窗口 / 已到 ENTRY 的环岛窗口生效，其余走 d2 调度
- [x] csim：22:24 帧 `el base` 85→100、环岛激活 0.0%；`leftring/rightring` 相位链与 el base 全不变
- [ ] **上车复测**：非环岛段 base 应能到 24（osc ch6=240）；环岛段仍 126/153/171。
      若某段变"冲"，把 `ELEMENT_RING_BASE_SCALE` 退到 92~95。
"""
t = read(TODO)
anchor2 = "## 20261208 基础环无阻尼（不是增益问题）"
assert t.count(anchor2) == 1
write(TODO, t.replace(anchor2, todo.strip() + "\n\n" + anchor2, 1))
print("docs updated")
