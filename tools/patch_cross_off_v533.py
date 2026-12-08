#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_cross_off_v533.py -- 落实"开环岛、不开十字"。

用户的定版：环岛层开（ELEMENT_ENABLE=1 + ELEMENT_REF_FUSE=1），十字保持关。
为什么要在代码里钉死：
  * V5.14 的几何失效判据会把十字 / 整片白判成 RING（2026-12-03 实测 cross4 f108 dir+1、
    f773 dir-1），FUSE=1 时就会点火环岛八态并按环岛补线拐弯 —— 十字里这样拐是错的。
  * 串口 `:` 只是"运行期开关"，`TRACK_CROSS_ENABLE` 是编译期默认值；两个都要挡住，
    所以这里加 (1) 编译期 #error 守卫、(2) 运行期 set_enable 直接拒绝。

改动：
  1. code/element.h: FUSE 定义后加编译期互斥守卫。
  2. code/track.c  : track_cross_set_enable() 在 FUSE=1 时恒置 0（并把状态机复位）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel):
    p = os.path.join(PROJ, rel)
    return p, open(p, "rb").read().decode("gbk").replace("\r\n", "\n")


def save(p, text):
    open(p, "wb").write(text.replace("\n", "\r\n").encode("gbk"))


def sub(text, old, new, label):
    n = text.count(old)
    if n != 1:
        raise SystemExit("锚点[%s] 命中 %d 次\n%s" % (label, n, old[:200]))
    return text.replace(old, new, 1)


def main():
    # ---------- element.h: 编译期守卫 ----------
    p, t = load("code/element.h")
    anchor = ("                                          * 会按环岛补线拐弯 —— 这是 2026-12-03 的实测结论. */\n")
    t = sub(t, anchor, anchor +
            "#if (0 != ELEMENT_REF_FUSE) && (0 != TRACK_CROSS_ENABLE)\n"
            "#error \"开环岛就不开十字: ELEMENT_REF_FUSE=1 时 TRACK_CROSS_ENABLE 必须为 0, \" \\\n"
            "       \"否则 V5.14 把十字判成 RING 时会点火环岛补线并在十字里拐弯(2026-12-03 实测)\"\n"
            "#endif\n",
            "fuse_cross_guard")
    save(p, t)

    # ---------- track.c: 运行期拒绝 ----------
    p, t = load("code/track.c")
    t = sub(t,
            "void track_cross_set_enable (uint8 en)\n"
            "{\n"
            "    track_cross_enable = (uint8)((0 != en) ? 1U : 0U);\n"
            "    if(0 == track_cross_enable) { track_cross_reset(); }\n"
            "}\n",
            "void track_cross_set_enable (uint8 en)\n"
            "{\n"
            "#if ELEMENT_REF_FUSE\n"
            "    /* [V5.33] 定版\"开环岛、不开十字\": FUSE=1 时 V5.14 会把十字/整片白判成 RING 并点火\n"
            "     * 环岛八态, 环岛补线在十字里是错的(2026-12-03 cross4 f108/f773 实测), 所以十字在\n"
            "     * 这一版里运行期也不许打开 —— 串口 `:` 按下去只会打印 cross=0. */\n"
            "    (void)en;\n"
            "    track_cross_enable = 0;\n"
            "    track_cross_reset();\n"
            "#else\n"
            "    track_cross_enable = (uint8)((0 != en) ? 1U : 0U);\n"
            "    if(0 == track_cross_enable) { track_cross_reset(); }\n"
            "#endif\n"
            "}\n",
            "cross_set_enable")
    save(p, t)
    print("done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
