#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_fuse_off_v535.py -- 关掉 ELEMENT_REF_FUSE：误判的真正源头。

证据（`frames/20261208_222501_01` + csim，1132 帧，与实车同一条相位链）：

  f331~f343  lfail=12(0x0C) = 参考入口判据**两项不成立**：
             bit2 `左跳变次数 < 3`、bit3 `右跳变 + 对侧丢线 > 1`
  f344       phase=1(CONFIRM)      <- 参考判据说"不是环岛"，却已经锁上了

参考判据（`Element_Judgment_Left/Right_Rings`，8 个 fail 位）一直在**正确地拒绝**；
锁是别人干的：`element.c` V5.14 的 C 判据
  `w_fit <= 55 && (带内丢线 >= 30 行)`  -> 视为"几何失效"
  `el_classify()`: 两侧不同时丢 -> 一律判 RING
  `element_ref_ring_force(dir)` -> 直接点火参考八态

急弯里内侧边线整片出画就是 `bl=61 / w_fit=0`，于是**每个急弯都被判成环岛**。

历史依据：`ELEMENT_REF_FUSE` 从 2026-12-03 起一直是 0，理由写在 element.h 自己的注释里
（"V5.14 会把十字/整片白判成 RING，直接融合会让车在十字里按环岛补线拐弯"）。
13:07 那次能过的固件是 `ELEMENT_ENABLE=1 + ELEMENT_REF_FUSE=0` —— 环岛八态由参考判据自己点火。
V5.33 为了"还原 13:07"把 FUSE 改回 1，反而多接了一条粗暴的点火路径。

改法：`ELEMENT_REF_FUSE` 0。
"""
import io
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element.h")
t = open(p, "rb").read().decode("gbk")

old_start = "#define ELEMENT_REF_FUSE            (1)"
i = t.find(old_start)
assert i >= 0
j = t.find("\n", t.find("*/", i))
new = (
    "#define ELEMENT_REF_FUSE            (0)   /* [V5.35] 1 -> 0: 这一条是\"每个弯道都误判\"的源头。\n"
    "                                          * V5.14 的 C 判据(w_fit<=55 且某侧带内丢>=30 行)在急弯里必然成立\n"
    "                                          * (内侧边线整片出画: bl=61/w_fit=0), 然后 el_classify() 一律判 RING\n"
    "                                          * -> element_ref_ring_force() 点火八态。2026-12-08 22:24 那次\n"
    "                                          * 1132 帧里 3 个假窗口全是这么来的; 同一批帧上参考判据的 fail 位\n"
    "                                          * lfail=0x0C(左跳变<3、右跳变>1) 一直在正确拒绝。\n"
    "                                          * 13:07 那次能过的固件也是 FUSE=0: 八态由参考判据自己点火。\n"
    "                                          * 十字仍然关着(见上面 ELEMENT_REF_FUSE/CROSS 的编译期互斥);\n"
    "                                          * FUSE=0 时 V5.14 只做\"降速 + 保持\"。 */"
)
t = t[:i] + new + t[j:]
open(p, "wb").write(t.replace("\r\n", "\n").replace("\n", "\r\n").encode("gbk"))
print("ELEMENT_REF_FUSE -> 0")
