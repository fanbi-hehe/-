# -*- coding: utf-8 -*-
import io

d = r'C:\car\reworkelement-v2\znc2-1307-best'

readme = """znc2_1307_best —— 2026-12-08 13:07:20「最好那一次」的配置复原
================================================================

一句话：这是记录里跑得最好那一次的固件配置，单独放一个工程，
用来和主工程 znc2-20261202（12-10 版）做 A/B。

完整来源、配置表、上车步骤、判据都写在：
    VERSION_1208-1307.md   ← 先看这个

要点速览
--------
- 来源：git tag v5.32-ring-best（25ed57a），code/ user/ 20 个文件与 tag 逐个 blob 一致
- 只改了两个值（复原 13:07 当时的现场配置）：
    code/element.h   ELEMENT_ENABLE      0 -> 1
    code/control.h   CTRL_BASE_DEFAULT  14 -> 18
- 环岛：V5.24 逻辑，锁速 18x相位（入环 12.6 / 环内 15.3 / RECOVERY 17.1）
- 转向：Kd 0.0020 + Kt 0.0008 + Kff 0.0006，没有 D 项，trend 看后方，slew 0.07，dev 限幅 12px/帧
- 十字锁线 TRACK_CROSS_ENABLE=0；没有盲区保持 / 对面拐点 / 补线 / 灵敏度 / 曝光键
  （这些都是 12-09~12-10 才加的，不属于这一版）
- 工程名已改成 znc2_1307_best，可以和主工程同时导入不再同名冲突

怎么用
------
1. ADS 导入本目录（工程名 znc2_1307_best）
2. Debug Build（必须 GUI 里 Build）
3. 烧录 -> 串口应打印 ready: IDLE, base=18
4. r 发车 / s 停车；w x 调 base，+ - 微调

注意
----
- tools/_later_version_tools/ 里是 12-10 那套补丁脚本，对这份代码**不适用**，
  已经移进子目录，别在新工程上跑。
- 本目录没有任何预编译产物（Debug/ 为空），必须自己 Build。
- 完全独立，删掉即可，不影响主工程。
"""

io.open(d + r'\README.md', 'w', encoding='gbk', newline='\r\n').write(readme)
print('ok')
