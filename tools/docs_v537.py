#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""docs_v537.py -- 记录 22:54 那趟（环岛进得去、出环没拐、车停出口）与 V5.37 的两个修法。"""
import io
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(p):
    return io.open(p, encoding="utf-8").read()


def write(p, t):
    io.open(p, "w", encoding="utf-8", newline="\n").write(t)


HAND = os.path.join(PROJ, "docs", "环岛与遥测_开发与诊断手册.md")
TODO = os.path.join(PROJ, "docs", "待修改清单.md")
REC = os.path.join(PROJ, "docs", "记录", "20261208_环岛移植到新基础环.md")

sec = """
### 8.19 2026-12-08 22:54 实车：进得去、出环没拐、车停出口 → V5.37

固件 22:53:08（V5.35 + V5.36）。**先确认好的那部分**：4 个窗口，**0 个假锁定**（上一趟是 3 个）；
左右环都进去了（`#1 左` 2.66 s、`#2 右` 10.41 s、`#3 左` 10.62 s 都走到 RECOVERY）。

坏的两个现象，是两件独立的事：

**（1）出环没有拐弯信号**（`#2 右环`，car_ms 67110~67808，osc 控制布局）

```
path  1 → 4(WFOL) → 2(HOLD) → 0(LOST)
turn  107 → 131 → 155 → 0
```

LOST 分支用的是 `ctrl_element_hold_ratio`，而这个值是在**元素激活那一帧**（现在是 ENTRY）采的
—— 对右环那是 5 s 前的旧值，实测约 **−50**；再加 EXIT2 的 **+50**，正好 **0**。
也就是说：车在出口拿到的净转向是 0。

**（2）车停在出口**（同一窗口，car_ms 68128 起）

```
base  150 → 110(=18×0.6) → 90 → 0
spd   160/120 → 40/30 → 0/0
```

RECOVERY 跑完、`Ring_Clear_State()` 之后元素窗口结束，这时视野**还是一片白**
（`path=LOST`、`open_rows=55~61`、`w_fit=0`），于是落进"元素窗口外 + LOST = 刹车停车"。

**V5.37 改法**

| # | 位置 | 改动 |
| --- | --- | --- |
| A | `control.c` LOST 分支 | `ctrl_element_hold_ratio` 的采样时刻从"元素激活那帧"改成"**刚进入 LOST 那一帧**"（`ctrl_last_path_state` 由非 LOST 变 LOST）—— 出环白海里保持的是"进白海前的那个转向"，方向对 |
| B | `control.c/.h` | 新增 `CTRL_RING_LOST_GRACE_MS (1200)`：环岛窗口刚结束、视野还是 LOST 时，仍按"元素窗口内 LOST"处理（转向保持 + `base_cmd×60%`），最多 1.2 s；过期或视野恢复即回到原行为 |

宽限期只在**环岛窗口下降沿之后 1.2 s 内**生效，所以不会把普通的掉线也变成"盲走"。

**上车要看**：①出环那 1 s 内 `turn` 是否还保持（不再是 155→0）；②`base` 是否保持 ≥140（14.0），
不再掉到 0；③车出环后能否自己接回正常循迹。
"""

t = read(HAND)
anchor = "## 9. 附录：数据索引（复盘用）"
assert t.count(anchor) == 1
write(HAND, t.replace(anchor, sec + "\n" + anchor, 1))

todo = """
### V5.37（2026-12-08 23:05，未编译）：出环没拐弯信号 + 车停出口

- 22:53:08 那趟：4 个窗口 **0 个假锁定**（FUSE=0 生效），左右环都进去了。
- `#2 右环` 出环：`path 1→WFOL→HOLD→LOST` 时 `turn 155→0` —— LOST 用的
  `ctrl_element_hold_ratio` 是 ENTRY 那帧的旧值(≈−50)，加 EXIT2 的 +50 = 0。
- 同一窗口 `base 150→110→90→0`、轮速 →0：RECOVERY 清窗口后视野仍全白，元素不 active，
  LOST 分支按"停车"处理 → 车停在出口。
- [x] `control.c`：`ctrl_element_hold_ratio` 改成"刚进入 LOST 那帧"采样
- [x] `control.c/.h`：`CTRL_RING_LOST_GRACE_MS (1200)` —— 环岛窗口下降沿后 1.2 s 内仍 LOST 时，
      按元素窗口内 LOST 处理（保持转向 + base×60%）
- [ ] **上车复测**：出环 1 s 内 `turn` 不再掉到 0、`base` 不再掉到 0；车能自己接回循迹。
      若仍拐不出去，下一步是把 EXIT2 的 +50 在白海期间提到 +70~80，或把 `CTRL_RING_TURN_CAP` 放到 0.24。
"""
t = read(TODO)
anchor2 = "## 20261208 基础环无阻尼（不是增益问题）"
assert t.count(anchor2) == 1
write(TODO, t.replace(anchor2, todo.strip() + "\n\n" + anchor2, 1))

rec = """
## 11. 2026-12-08 22:54 实车：出环没拐、车停出口（V5.37）

好消息：**0 个假锁定**（FUSE=0 生效），左右环都进去了。

两个独立缺陷：

1. **出环没拐弯信号**：LOST 分支用 `ctrl_element_hold_ratio`，那是"元素激活那帧（ENTRY）"的旧值
   （右环实测 ≈−50），加 EXIT2 的 +50 正好 0 → 净转向 0。
   → 改成"刚进入 LOST 那一帧"采样。
2. **车停出口**：RECOVERY 清窗口后视野仍是全白（`open_rows 55~61`、`w_fit=0`、`path=LOST`），
   元素不 active → LOST 走"停车" → `base 150→0`、轮速 →0。
   → 新增 `CTRL_RING_LOST_GRACE_MS(1200)`：环岛窗口下降沿后 1.2 s 内仍 LOST 就按"元素内 LOST"走
   （保持转向 + base×60%）。

如果宽限还不够，下一档抓手：白海期间 EXIT2 的 +50 提到 +70~80，或 `CTRL_RING_TURN_CAP` 0.20→0.24。
"""
t = read(REC)
write(REC, t.rstrip() + "\n" + rec)
print("docs updated")
