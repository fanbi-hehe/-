#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""docs_v535.py -- 记录"误判的真正源头 = ELEMENT_REF_FUSE"这个结论。"""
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
### 8.17 2026-12-08 22:46：误判的源头是 `ELEMENT_REF_FUSE`，不是环岛判据

**一句话**：环岛判据一直在正确地拒绝，锁是 `element.c` V5.14 强塞给它的。

同一批帧（`frames/20261208_222501_01`，1132 帧，csim 与实车同一条相位链）里逐帧看
`element_ref_left_fail()` 的 fail 字节：

| 帧 | phase | lfail | 含义（bit 位见 `Element_Judgment_Left_Rings`） | bl / wfit |
| --- | --- | --- | --- | --- |
| f331~f343 | 0 | **12 = 0x0C** | bit2 `左跳变次数 < 3` + bit3 `右跳变+对侧丢 > 1` → **判据说"不是环岛"** | 61 / 0 |
| f344 | **1 (CONFIRM)** | 12 | 判据仍然在拒绝，但相位已经锁上了 | 61 / 0 |

也就是：**参考判据从头到尾没点头**，锁是别人点的。谁点的：

```
element.c  V5.14 C 判据:  w_fit <= 55  &&  (带内丢线 >= 30 行)   -> "几何失效"
                          el_classify(): 两侧不同时丢 -> 一律判 RING
                          element_ref_ring_force(dir)           -> 直接点火八态
```

急弯里内侧边线整片出画，就是 `bl=61/61 行、w_fit=0` —— 这三条判据**必然成立**。
所以"每个急弯都是环岛"，跟环岛判据的严格程度无关。

**为什么 13:07 那版不这样**：`ELEMENT_REF_FUSE` 从 2026-12-03 起一直是 **0**，
理由就写在 `element.h` 自己的注释里（"V5.14 会把十字/整片白判成 RING，直接融合会让车在
十字里按环岛补线拐弯"）。13:07 能过的固件是 **`ELEMENT_ENABLE=1 + ELEMENT_REF_FUSE=0`**：
八态只由参考判据自己点火。V5.33 为了"还原 13:07"把 FUSE 改成 1，等于多接了一条粗暴的
点火路径 —— 这次误判是**我引入的**。

**V5.35**：`ELEMENT_REF_FUSE` 1 → **0**。其余（V5.34 的三道闸）保留，作为纵深防御。

**验证**

| 帧集 | FUSE=1（V5.33） | FUSE=0（V5.35） |
| --- | --- | --- |
| `leftring` 147 帧 | `0(9)/2(3)/3(26)/4(82)/5(10)/6(17)` | **完全一致** |
| `rightring` 81 帧 | `0(32)/2(16)/3(16)/4(17)` | **完全一致** |
| 22:24 那次 1132 帧 | 环岛激活 **50.4%**（3 个假窗口） | 环岛激活 **0.0%** |
| `ring_full` 139 帧 | `0(75)/1(30)/2(34)`（力点火） | 不再锁（它本来也是力点火） |

真环岛照样能锁能走完 → 说明"参考判据 + `EREF_LOCK_CONFIRM_FRAMES=10`"这套是够用的。

**还剩一件事**：FUSE=0 以后 V5.14 仍然会开它自己的"元素窗口"（`el_type=2`、`base_scale=85~90`、
最长 `ELEMENT_RING_MAX_MS=12 s`），`ctrl_sched_cap()` 见到 element active 就把 base 压到 18。
22:24 那批帧里这个窗口覆盖 **63.5%** 的运行时间。base 24 的今天，这是一段实打实的减速；
要不要把这些窗口也放行到 24，是下一个决定（见清单 V5.35 的待办）。
"""

t = read(HAND)
anchor = "## 9. 附录：数据索引（复盘用）"
assert t.count(anchor) == 1
write(HAND, t.replace(anchor, sec + "\n" + anchor, 1))

todo = """
### V5.35（2026-12-08 22:50，未编译）：`ELEMENT_REF_FUSE` 0 —— 误判真源头

- 逐帧看 `lfail`：f331~f343 是 **12(0x0C)**（`左跳变<3` + `右跳变+对侧丢>1`），参考判据一直在拒绝；
  f344 相位却已经是 CONFIRM → **锁不是判据点亮的**。
- 点它的是 `element.c` V5.14 的 C 判据：`w_fit<=55 && 某侧带内丢>=30 行` → `el_classify()` 判 RING
  → `element_ref_ring_force()`。急弯内侧整片出画必然满足（`bl=61/61`、`w_fit=0`）。
- 历史：`ELEMENT_REF_FUSE` 自 12-03 起就是 0（注释里写着 V5.14 会把十字/白海判成 RING）；
  13:07 能过的固件是 `ELEMENT_ENABLE=1 + FUSE=0`。V5.33 把它改回 1 = 我引入的误判路径。
- [x] `element.h`：`ELEMENT_REF_FUSE` 1 → **0**
- [x] 验证：`leftring`/`rightring` 相位链与改前逐帧一致（真环岛照样锁）；
      22:24 那批 1132 帧环岛激活 **50.4% → 0.0%**
- [ ] **待决定**：FUSE=0 后 V5.14 仍会开自己的元素窗口（85~90%、最长 12 s），
      `ctrl_sched_cap()` 因此把 base 压到 18；22:24 那批帧里覆盖 63.5% 的运行时间。
      base 24 的今天这是实打实的减速。要么把 `ELEMENT_RING_BASE_SCALE` 提到 100（只留十字降速），
      要么接受"非环岛段也常驻 18"。
"""
t = read(TODO)
anchor2 = "## 20261208 基础环无阻尼（不是增益问题）"
assert t.count(anchor2) == 1
write(TODO, t.replace(anchor2, todo.strip() + "\n\n" + anchor2, 1))

rec = """
## 10. 2026-12-08 22:46 追加：误判的源头（V5.35）

按帧看 `lfail` 就知道：`f331~f343 lfail=12(0x0C)`（`左跳变<3`、`右跳变+对侧丢>1`）——
参考判据一直在说"不是环岛"；`f344` 相位却已经进了 CONFIRM。
点火的是 `element.c` V5.14 的 C 判据（`w_fit<=55 && 某侧带内丢>=30 行` → 判 RING →
`element_ref_ring_force()`），而急弯内侧出画必然满足它（`bl=61/61`、`w_fit=0`）。

`ELEMENT_REF_FUSE` 自 12-03 起是 0，13:07 那版也是 0 —— 八态由参考判据自己点火。
V5.33 把它改回 1 是我引入的误判路径。**V5.35 = FUSE 0**。

验证：`leftring`/`rightring` 相位链逐帧不变（真环岛照样锁）；22:24 的 1132 帧
环岛激活 50.4% → **0.0%**。

遗留：V5.14 自己的元素窗口（85~90%、最长 12 s）仍会把 base 压到 18，占 22:24 那批帧的 63.5%。
"""
t = read(REC)
write(REC, t.rstrip() + "\n" + rec)
print("docs updated")
