# snap_1957 — 19:57 那一趟的源码 + 数据

## 先说结论：19:57 没有单独的编译

`serial_20261210_195405.log` 里 19:57:12 那次发车的第一帧：

```
[19:57:12.886] RVER,V5.32,Dec 10 2026,19:53:21,0,400,10
```

四次发车（19:54:30 / 19:55:58 / 19:56:32 / 19:57:12）全是 `19:53:21` 这一个镜像，
19:53:21 之后到 19:58:11 之间没有任何一次重新编译（下次编译是 20:00:03）。

所以 **19:57 那趟的机器码 = 19:53:21 那次编译的产物**，源码就是本文件夹这一套，
和现在 `znc2-20261202` 工作区里装的完全一致（MD5 见下）。

## 数据

| 文件 | 内容 |
|---|---|
| `serial_run4_1957.log` | 19:57:12 → stop 这段串口（含首帧 RVER） |
| `osc_run4_1957.csv` | 同一时间窗的 16 通道采样 |

这一趟的统计（58 Hz）：

| 项 | 值 |
|---|---|
| 时长 | 59 s（19:57:12 → 19:58:11） |
| 盲区保持段 | 12 段，段长中位 2 帧，最长 38 帧 |
| `BLD,2` 中止（看到对面拐点） | 4 次 |
| 保持值 | 非零 4 个，均值 +19‰，峰 +129‰ / -96‰ |
| `BLD,3`（环岛中止） | 0 次 |

同一镜像 21:52 又跑了一趟（`logs/serial_20261210_215134.log`，build 21:50:55）：
21:52:30 发车，一直跑到 21:54:53 会话结束 —— **143 s 没出界**，17 段保持、8 次 `BLD,2` 中止、
0 次环岛中止。这是今晚单趟最长的一次。

## 现成镜像（不用再编译）

| 文件 | 说明 |
|---|---|
| `firmware_19_53build.hex` | 21:50:55 用本文件夹这同一份源码编出来的，直接烧 |
| `firmware_19_53build.elf` | 同上，调试用 |

要改代码再烧，就把 `code\` + `user\` 里的文件盖回 `znc2-20261202` 对应目录，或直接
`python out\switch_build.py 1953`。

## 源码（本文件夹里）

| 文件 | MD5 前 12 |
|---|---|
| `code/track.c` | 83223C1216C7 |
| `code/track.h` | D477618AA832 |
| `code/control.c` | E22C431DE0A9 |
| `code/control.h` | D118E5008B8C |
| `code/element_ref.c` | 6095AF34BD89 |
| `code/element_ref.h` | 044C2547E441 |
| `code/element.c` | D4830B5EACFD |
| `code/element.h` | 9427F0C81144 |
| `user/cpu0_main.c` | 2EBB5B5E0800 |

`libraries/`、`motor_encoder.*`、`isr*`、`link_wifi.*`、`track_view.*` 从 12-02/12-08 起没动过，
直接引用主工程那份即可。

## 关键参数（这份代码里写死的）

| 宏 | 值 | 位置 |
|---|---|---|
| `TRACK_BLIND_W_PCT` | 130 | `track.h` |
| `TRACK_BLIND_HOLD_EN` | 1 | `track.h` |
| `TRACK_CROSS_FILL_EN` | 1（只在 `track_far_pair` 时补） | `track.h` |
| `TRACK_DEV_STEP_MAX` / `_RING` | 6 / 12 px 每帧 | `track.h` |
| `CTRL_CROSS_BASE_CAP` | 20 | `control.h` |
| `CTRL_CROSS_CAP_HOLD_MS` | 600 | `control.h` |
| `CTRL_STEER_SENS_DEFAULT` | 95 | `control.h` |
| `CTRL_RING_DEV_STEP` | 6 | `control.h` |
| `CTRL_RING_ONE_WAY` | 1 | `control.h` |
| `EREF_STEER_INSIDE` | 0 | `element_ref.h` |
| 曝光 `camera_expo` | 460 | `user/cpu0_main.c` |

## 怎么回到工作区

```powershell
cd C:\car\reworkelement-v2
python out\switch_build.py 1953
```
