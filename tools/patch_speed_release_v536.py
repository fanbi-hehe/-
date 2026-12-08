#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_speed_release_v536.py -- FUSE=0 之后，把"非环岛段被压到 18"这件事解开。

背景：V5.14 的元素窗口（`element_guidance.active=1`）在 FUSE=0 之后已经不再点火环岛，
但还会做两件事：`base_scale = ELEMENT_RING_BASE_SCALE(85)`，以及 `ctrl_sched_cap()`
见到 active 就 `return CTRL_SCHED_BASE_ELEMENT(18)`。22:24 那批 1132 帧里这个窗口
覆盖 **63.5%** 的运行时间 —— base 24 的今天等于整趟少跑 25%。

用户定版："非环岛段交回 24"。

改法：
  1. `element.h`：`ELEMENT_RING_BASE_SCALE` 85 -> **100**
     （真正的环岛段速度由 `control.c` 的环岛锁速给：18 x 相位系数 = 12.6/15.3/17.1，
      跟这个宏无关；这个宏只影响"V5.14 自己判成 RING"的旁观窗口。）
  2. `control.c` `ctrl_sched_cap()`：只有**真的在接管**的元素才压到 18 ——
     十字窗口，或已经到 ENTRY 的环岛窗口（`ctrl_ring_window()`）。
     V5.14 那个旁观 RING 窗口不再压速度，跟着 d2 调度走（直道 24 / 弯 24->19）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel):
    p = os.path.join(PROJ, rel)
    return p, open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def save(p, text):
    open(p, "wb").write(text.replace("\n", "\r\n").encode("gbk"))


def sub(t, old, new, label):
    n = t.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:240]))
    return t.replace(old, new, 1)


def main():
    # ---- element.h: 85 -> 100 ----
    p, t = load("code/element.h")
    t = sub(t,
            "#define ELEMENT_RING_BASE_SCALE     (85U)       // 环岛：85% 速度，不压太狠（base20 -> 17）",
            "#define ELEMENT_RING_BASE_SCALE     (100U)      /* [V5.36] 85 -> 100: 这个宏只影响\"V5.14 自己判成 RING\"\n"
            "                                                      * 的旁观窗口(FUSE=0 后它不再点火八态)。真环岛段的速度由\n"
            "                                                      * control.c 的环岛锁速给(18x相位系数 = 12.6/15.3/17.1), 与此无关。\n"
            "                                                      * 22:24 那批帧里这个窗口占 63.5% 的运行时间。 */",
            "ring_base_scale")
    save(p, t)

    # ---- control.c: sched_cap 只对"真接管"生效 ----
    p, t = load("code/control.c")
    t = sub(t,
            "    if(0 != element_guidance.active)\n"
            "    {\n"
            "        return (float)CTRL_SCHED_BASE_ELEMENT;\n"
            "    }\n",
            "    if(0 != element_guidance.active)\n"
            "    {\n"
            "        /* [V5.36] 只有**真的在接管**的元素才把 base 压到 18:\n"
            "         *   - 十字窗口(V5.14 的 CROSS)\n"
            "         *   - 环岛窗口(ref 八态, 已经到 ENTRY; 那时 base 由环岛锁速直接给, 这条 cap 基本不生效)\n"
            "         * V5.14 自己那个\"几何失效 -> 判 RING\"的旁观窗口(FUSE=0 后不点火八态)不再压速度,\n"
            "         * 让它跟着 d2 调度走。2026-12-08 22:24 那批帧里它占了 63.5% 的运行时间。 */\n"
            "        if((ELEMENT_TYPE_CROSS == element_guidance.type) || (0 != ctrl_ring_window()))\n"
            "        {\n"
            "            return (float)CTRL_SCHED_BASE_ELEMENT;\n"
            "        }\n"
            "    }\n",
            "sched_cap_element")
    save(p, t)
    print("ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
