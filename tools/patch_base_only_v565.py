#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_base_only_v565.py -- 关掉十字/环岛，把基础循迹拧紧 (V5.65)

用户要求（2026-12-10 晚）：
  1) 十字与环岛**暂时关掉**；
  2) 基础循迹"跟线不紧"，调参数。

依据（今晚 22:11~22:40 的 osc/serial）：
  * 元素层整晚都在插手：一次 80~135 s 的跑动里 `BLD,1`（盲区保持）触发 24~36 次、
    `RSET/RCLR`（参考实现环岛锁定/清窗口）15~19 次 —— 也就是每隔几秒就把转向
    换成一个历史值/元素偏置，基础环根本不在闭环里。
  * `la_src=1`（双边实测）帧 |dev| 均值 7~11 px；`la_src=2`（单边估计）帧 33~36 px，
    而单边帧占 57~61% 的运行时间。所以"不紧"的大头是测量（宽度模型补出来的中线），
    不是 Kd 小 —— base 24 上 base x deff 已经到 0.0378（0.0415 = 实测起振点），
    再抬增益就是 12-08 那次"24 档振幅 10->26 增长"。
  * 因此这次只做三件事：关元素、减滞后、把现场被调低的灵敏度退回 100。

改动（全部是宏，一个文件一个数）：
  code/element.h   ELEMENT_ENABLE          1 -> 0   整层静默(含 element_ref 八态)
  code/track.h     TRACK_CROSS_FILL_EN     1 -> 0   十字补线
  code/track.h     TRACK_BLIND_HOLD_EN     1 -> 0   盲区保持(锁历史转向)
  code/control.h   CTRL_ELEMENT_BIAS_EN    1 -> 0   环岛转向偏置总闸
  code/control.h   删掉重复的 CTRL_RING_DEV_STEP 定义(同一头文件定义了两次)
  code/control.h   CTRL_FILTER_ALPHA       0.50 -> 0.65   dev/trend 低通 tau 29 -> 14 ms
  code/control.h   CTRL_RATIO_SLEW_DEFAULT 0.07 -> 0.10   打满 0.30 从 86 -> 60 ms
  code/control.h   CTRL_STEER_SENS_DEFAULT 95 -> 100      从"现场调低值"退回标称

没动的（有意）：CTRL_DEV_KP_DEFAULT 0.0020、CTRL_GAIN_REF_BASE 20、Kt/Kff、
CTRL_DEV_RATE_T 0.25、前瞻行 59。这些是 12-08 用闭环辨识定下来的稳定边界。

用法: python tools/patch_base_only_v565.py [--revert]
"""
import os
import shutil
import sys

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BAK = os.path.join(PROJ, "out", "bak")

# (文件, 原文, 新文)
PATCHES = [
    ("code/element.h",
     "#define ELEMENT_ENABLE              (1)   /* [V5.33] 用户自己开的, 保持开.",
     "#define ELEMENT_ENABLE              (0)   /* [V5.65] 1 -> 0: 十字+环岛暂时整层关掉.\n"
     "                                      * 关掉的是四个消费点: element_update() 不调、\n"
     "                                      * track.c 的 element_ref_process() 不进、\n"
     "                                      * 环岛窗口(ctrl_ring_window)恒 0、十字补线/盲区保持关.\n"
     "                                      * 原来下面这段注释: 用户自己开的, 保持开."),

    ("code/track.h",
     "#define TRACK_CROSS_FILL_EN       (1)        /* 2026-12-10: 只在看到对面拐点时补 */",
     "#define TRACK_CROSS_FILL_EN       (0)        /* [V5.65] 1 -> 0: 十字暂时关掉, 补线一起关.\n"
     "                                              * 它只在 track_far_pair(看到对面拐点)时补, 实测\n"
     "                                              * 22:35 那趟 BLD,2 出现 8 次, 每次把前瞻行附近的\n"
     "                                              * 边线改成"拉满"的补线, 基础环跟着这条假线走. */"),

    ("code/track.h",
     "#define TRACK_BLIND_HOLD_EN     (1)                     /* 2026-12-10: 盲区保持原曲率(原来那套) */",
     "#define TRACK_BLIND_HOLD_EN     (0)                     /* [V5.65] 1 -> 0: 盲区保持关.\n"
     "                                                     * 实测每趟 24~36 次 BLD,1, 每次把转向\n"
     "                                                     * 换成 12~32 帧前的历史值(取自 -114~+89).\n"
     "                                                     * 十字关掉后它就是纯粹的基础环干扰. */"),

    ("code/control.h",
     "#define CTRL_ELEMENT_BIAS_EN    (1)",
     "#define CTRL_ELEMENT_BIAS_EN    (0)"),

    ("code/control.h",
     "#define CTRL_FILTER_ALPHA       (0.50f)",
     "#define CTRL_FILTER_ALPHA       (0.65f)   /* [V5.65] 0.50 -> 0.65: dev/trend 低通 tau 29 -> 14 ms.\n"
     "                                          * D1 原本就建议 0.75~0.80, 这里取中间偏保守的一档;\n"
     "                                          * 直道要是画龙了退回 0.50 (要重编译). */"),

    ("code/control.h",
     "#define CTRL_RATIO_SLEW_DEFAULT (0.07f)",
     "#define CTRL_RATIO_SLEW_DEFAULT (0.10f)   /* [V5.65] 0.07 -> 0.10: 打满 0.30 从 86 -> 60 ms.\n"
     "                                          * 实测 slew 只在 1~3% 的帧上咬住, 所以这条主要是\n"
     "                                          * 让"该拐的时候拐得到位", 不改变稳态增益. */"),

    ("code/control.h",
     "#define CTRL_STEER_SENS_DEFAULT (95U)",
     "#define CTRL_STEER_SENS_DEFAULT (100U)    /* [V5.65] 95 -> 100: 95 是元素层还在抢转向时\n"
     "                                          * 现场调低的值; 元素关掉后回到标称 100.\n"
     "                                          * 车上 `9` 每次 -5%, 觉得太灵就按两下回到 90. */"),
]

# 重复定义: 第二次出现的整段(注释 3 行 + define)
DUP_BLOCK = """/* [V5.53] 环岛窗口内 dev 每帧最多变化多少 px。2026-12-10 19:33 #1 右环环内 dev
 * 在 -56~+55 之间翻, 命令 -141~+282 来回甩(σ=110); 限到 6 让同一次翻号摊到 10+ 帧。 */
#define CTRL_RING_DEV_STEP      (6)
"""


def read_gbk(path):
    return open(path, "rb").read().decode("gbk")


def write_gbk(path, text):
    open(path, "wb").write(text.encode("gbk"))


def main():
    revert = "--revert" in sys.argv
    os.makedirs(BAK, exist_ok=True)

    if revert:
        n = 0
        for name in ("element.h", "track.h", "control.h"):
            src = os.path.join(BAK, name + ".pre_v565")
            dst = os.path.join(PROJ, "code", name)
            if os.path.exists(src):
                shutil.copyfile(src, dst)
                print("reverted", name)
                n += 1
        print("done, %d files" % n)
        return

    # 备份
    for name in ("element.h", "track.h", "control.h"):
        p = os.path.join(PROJ, "code", name)
        b = os.path.join(BAK, name + ".pre_v565")
        if not os.path.exists(b):
            shutil.copyfile(p, b)
            print("backup ->", b)

    for name, old, new in PATCHES:
        p = os.path.join(PROJ, "code", name)
        t = read_gbk(p)
        c = t.count(old)
        if c != 1:
            raise SystemExit("!! %s: 期望 1 处, 实际 %d 处: %r" % (name, c, old[:60]))
        t = t.replace(old, new)
        write_gbk(p, t)
        print("patched %-14s %s" % (name, old.split()[1]))

    # 删重复的 CTRL_RING_DEV_STEP
    p = os.path.join(PROJ, "code", "control.h")
    t = read_gbk(p)
    c = t.count(DUP_BLOCK)
    if c != 2:
        raise SystemExit("!! control.h: CTRL_RING_DEV_STEP 块期望 2 份, 实际 %d" % c)
    i = t.rfind(DUP_BLOCK)
    t = t[:i] + "/* [V5.65] 原来这里还有一份一模一样的 CTRL_RING_DEV_STEP, 同一个头文件定义两次, 已删. */\n" + t[i + len(DUP_BLOCK):]
    write_gbk(p, t)
    print("patched control.h     dup CTRL_RING_DEV_STEP removed")


if __name__ == "__main__":
    main()
