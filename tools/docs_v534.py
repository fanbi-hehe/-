#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""docs_v534.py -- 把 22:24 那次实车结果与 V5.34 的两个修法写进三份文档。

数据来源：
  logs/serial_20261208_222459.log（RSET/RCLR/RXM 相位链 + RVER=V5.32/22:24:40）
  logs/osc_20261208_222459.csv（dev/trend/turn/base/la_src/w_fit/path）
  frames/20261208_222501_01（1132 帧，csim 复现同一条相位链）
"""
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

# ---------------- 手册 §8.16 ----------------
sec = """
### 8.16 2026-12-08 22:24 实车复盘 → V5.34（假锁定 + 出环打满）

首次把 V5.33 上车（`RVER V5.32 / 22:24:40` 可确认是这版），一串现象两个根因。

**现象一：几乎每个弯道都误触发。** 95 s 里 7 个环岛窗口，**3 个是假锁定**，全部死在 APPROACH：

| # | 时刻 | 方向 | CONFIRM | APPROACH | 结局 | 该窗口的 open_rows / bl / br / wfit |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 22:25:29 | 左 | 30 | 220 | RCLR | 0 / 61 / 0 / 0 |
| 2 | 22:25:38 | 左 | 15 | 220 | RCLR | 30 / 36 / 0 / 97 |
| 4 | 22:25:51 | 右 | 30 | 220 | RCLR | 0 / 0 / 61 / 0 |

用 `frames/20261208_222501_01`（1132 帧）做 csim 离线复现，同一条相位链，统计：

```
环岛接管 50.4% 的运行时间；其中 CONFIRM/APPROACH 占 29.5%
```

而这 29.5% 里 `element_ref.c` 的 `eref_element_handle()` **只要 s_rings!=0 就调
`Ring_Rebuild_Fill()`** —— 也就是假锁定期间基础循迹拿到的是"想象中的环岛中线"，
外加 base_scale=70（12.6）和"环岛窗口关 D 项"。**这才是"每个弯道都怪"的主因，不是速度。**

**现象二：出右环打太多、直接飘。** 真右环 #5 相位链 `25/115/64/266/10/60/1`，和 13:07 那版
`30/137/63/267/10/60/1` 几乎一致 —— **判据没漂**。但 osc 显示 EXIT2 里：

```
22:26:08.1  dev 0→24→48→72→93（顶到 DEV_USE_MAX 88）  turn 105→135→194→241→283→292 milli
            la_src=2（单边估计） w_fit=0（宽度模型不成立）
```

`0.0020×93 = 186 milli` 的 P 项 + EXIT2 的 `+50` + trend 项 = **292 milli ≈ 0.30 满舵**。
出环实际只需要 ~0.15。P 项吃的是一条 `la_src=2 & w_fit=0` 的不可信中线。

**V5.34 改法（三处，都很小）**

| # | 位置 | 改动 |
| --- | --- | --- |
| A | `element_ref.c` `eref_element_handle()` | 补线 `Ring_Rebuild_Fill()` 从 **ENTRY 起**才生效；CONFIRM/APPROACH 用回基础循迹自己的线 |
| B | `control.c` `ctrl_ring_window()` | 接管门槛抬到 **ENTRY**（不再含候选/CONFIRM/APPROACH）；速度锁、老律、dev 限幅 12 全部跟着一起抬 |
| C | `control.c` + `control.h` | 环岛窗口内总转向封顶 `CTRL_RING_TURN_CAP (0.20)` |
| D | `element.c` | CONFIRM/APPROACH 的 `base_scale` 70 → **90**（真环岛也别在 5 s 里磨） |

**回归**：4 个环岛帧集 csim 相位链与改前**逐帧一致**（`leftring` 9/2(3)/3(26)/4(82)/5(10)/6(17)），
说明 FSM 判据没被动过；改的只是"什么时候开始接管"和"接管时命令多大"。

**代价**：假锁定跑满 APPROACH 仍会占 220 帧、仍把 sched 压到 18（`ctrl_sched_cap` 见到
element active 就给 18），但不再改中线、不再关 D、不再按 12.6 走 —— 从"每个弯都怪"
降到"过弯只是慢一点点"。
"""

t = read(HAND)
anchor = "## 9. 附录：数据索引（复盘用）"
assert t.count(anchor) == 1
t = t.replace(anchor, sec + "\n" + anchor, 1)
write(HAND, t)

# ---------------- 待修改清单 ----------------
todo = """
### V5.34（2026-12-08 22:40，未编译）：治假锁定 + 出环打满（22:24 实车复盘）

- 实车（`RVER V5.32/22:24:40`）：95 s 内 7 个环岛窗口，3 个假锁定（全死在 APPROACH，
  各 220 帧 ≈ 4.4 s）；真右环相位链 `25/115/64/266/10/60/1` 与 13:07 的 `30/137/63/267/10/60/1`
  基本一致 → **判据没漂，问题都在"接管时机"和"接管幅度"**。
- 离线复现：`frames/20261208_222501_01` 1132 帧 → 环岛接管占 **50.4%**，其中 CONFIRM/APPROACH 占 **29.5%**。
- [x] `element_ref.c`：`Ring_Rebuild_Fill()` 改成 **ENTRY 起**才补线（原来 CONFIRM/APPROACH 就在改中线）
- [x] `control.c`：`ctrl_ring_window()` 门槛抬到 **ENTRY**（速度锁 / 13:07 老律 / dev 限幅 12 一起抬）
- [x] `control.c/.h`：环岛窗口内总转向封顶 `CTRL_RING_TURN_CAP (0.20f)`
      —— 22:26:08 EXIT2 里 `turn` 冲到 **292 milli**（`dev=93`，`la_src=2`、`w_fit=0`），接近满舵
- [x] `element.c`：CONFIRM/APPROACH 的 base_scale 70 → **90**
- [x] csim 回归：4 个环岛帧集相位链与改前逐帧一致
- [ ] **上车复测**：①弯道里还会不会"整个弯都怪"（期望只是慢一点、不再画龙）；
      ②右环出环 `turn` 峰值应 ≤200 milli（osc ch2），不再飘；
      ③真环岛 ENTRY 是否还来得住（ENTRY 是 12.6 + bias 100）。
"""
t = read(TODO)
anchor2 = "## 20261208 基础环无阻尼（不是增益问题）"
assert t.count(anchor2) == 1
t = t.replace(anchor2, todo.strip() + "\n\n" + anchor2, 1)
write(TODO, t)

# ---------------- 记录 ----------------
rec = """
## 9. 2026-12-08 22:24 实车：V5.33 的两个问题与 V5.34

### 9.1 假锁定（"几乎每个弯道都误触发"）

`serial_20261208_222459.log` 的 7 个窗口里 3 个是假锁定，都在 APPROACH 跑满 220 帧被清
（22:25:29 左 / 22:25:38 左 / 22:25:51 右）。这些窗口 `bias=0`，但：

- `element_ref.c` 的 `eref_element_handle()` 只要 `s_rings != 0` 就调 `Ring_Rebuild_Fill()`
  → **假锁定期间中线被按环岛逻辑重画**；
- `element.c` 给 `base_scale=70` → base 12.6；
- V5.33 的窗口判据把 CONFIRM/APPROACH 也算"窗口内" → D 项被关、dev 限幅放到 12。

离线复现（`frames/20261208_222501_01`，1132 帧，csim 与实车同一条相位链）：
**接管占 50.4%，其中 CONFIRM/APPROACH 占 29.5%**。也就是说整趟有一半时间在按环岛逻辑走，
其中近三成根本没进环。

### 9.2 出右环打太多（"直接飘了"）

真右环相位链 `25/115/64/266/10/60/1` ≈ 13:07 的 `30/137/63/267/10/60/1`，**判据一致**。
但 EXIT2 段 osc：

```
dev 0→24→48→72→93 px（顶 88 封顶），turn 105→135→194→241→283→292 milli
la_src=2（单边估计），w_fit=0（宽度模型不成立）
```

`Kd×dev = 0.0020×93 = 186` + `EXIT2 bias +50` + trend 项 ≈ **292 milli**，等于 0.30 满舵。
出环只需要 ~0.15。P 项吃的是不可信的单边中线。

### 9.3 V5.34

| # | 改动 |
| --- | --- |
| A | `element_ref.c`：`Ring_Rebuild_Fill()` 从 **ENTRY 起**才生效 |
| B | `control.c`：`ctrl_ring_window()` 门槛抬到 **ENTRY**（不再含候选/CONFIRM/APPROACH） |
| C | `control.c/.h`：环岛窗口内 `CTRL_RING_TURN_CAP 0.20` |
| D | `element.c`：CONFIRM/APPROACH base_scale 70 → 90 |

4 个环岛帧集 csim 相位链与改前逐帧一致；改的只是接管时机与幅度。

### 9.4 工具

| 工具 | 用途 |
| --- | --- |
| `tools/ring_window_report.py` | 从串口日志还原环岛窗口清单（真/假、每相位帧数、bias、开/丢线行数） |
| `tools/osc_window_dump.py` | 按 `car_ms` 或 PC 时间窗打印 osc 通道（CSV 是**控制布局**：ch0 dev、ch1 trend、ch2 turn、ch5 曲率、ch6 base×10、ch9 dev_rate、ch11 la_src、ch12 w_fit、ch14 path） |
"""
t = read(REC)
write(REC, t.rstrip() + "\n" + rec)

print("docs updated")
