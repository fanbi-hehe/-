# -*- coding: utf-8 -*-
"""patch_back_to_best.py -- 回到 21:21 那套(实测最好的), 把 dev 兜底关掉

21:21 A (T=0.25, fit on, base<=24, 无单边降权, 无 dev 兜底) 是全晚最好的一档:
  |dev| 均值 20.2 中位 12, la_src=1 8.9, mean|ddev| 1.04, |dturn|>=30 占 2.9%,
  掉线踢腿峰值 65.

之后加的东西里只有 dev 兜底会主动改速度(而且它和 28 一起造成打摆), 其它都是
"限速下降"和"曲率不可用时不误判直道", 在 base 24 下前者只在弯里生效、后者等于空操作.
所以: dev 兜底加一个总开关, 默认关; 代码留着, 想试再开.
"""
import io

CR = "\r\n"


def sub(t, old, new, tag):
    old = old.replace("\r\n", "\n").replace("\n", CR)
    new = new.replace("\r\n", "\n").replace("\n", CR)
    if new in t:
        print("  [skip] %s" % tag)
        return t
    if t.count(old) != 1:
        raise SystemExit("%s: anchor x%d" % (tag, t.count(old)))
    print("  [ok]   %s" % tag)
    return t.replace(old, new)


p = "code/control.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define CTRL_SCHED_DEV_GUARD        (20)",
        """#define CTRL_SCHED_DEV_GUARD_EN     (0)    /* 2026-12-08 21:50: 默认关.
                                            * 它(和 STRAIGHT=28 一起)是 21:42 "使劲打摆"的来源:
                                            * base 被劈成 16/20/28 三档逐帧跳. 回到 21:21 那套
                                            * (实测最好: |dev| 中位 12, mean|ddev| 1.04) 时它不存在.
                                            * 想再试就把这个改 1, 并且必须先确认 base 已经是 24. */
#define CTRL_SCHED_DEV_GUARD        (20)""",
        "DEV_GUARD_EN 0")
io.open(p, "w", encoding="gbk", newline="").write(t)

p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "    {\n        int16 ad = (int16)((dev >= 0) ? dev : -dev);",
        "    if(0 != CTRL_SCHED_DEV_GUARD_EN)\n    {\n        int16 ad = (int16)((dev >= 0) ? dev : -dev);",
        "guard gated")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
