# -*- coding: utf-8 -*-
"""patch_speed_map.py -- 弯里降速太狠: S 弯被压到 16, 一来一回就是"磕绊"

21:21 那趟 (最好的那档) 实测:
  跑车段里 base <= 17 的帧占 20%, 那部分 |dev| 均值 23.2
  1 s 内 base 落差 p90 = 6, 最大 10  -> 每个 S 弯都是"掉 6~10 档再涨回来"
  落差 >= 6 的窗口占 11% 的帧
而 d2 的分层早就说明: |d2| 6-10 对应的 |turn| 只有 28~44, 那是缓弯, 不该掉 8 档速度.

原本: d2 <= 5 -> 24 ; d2 >= 14 -> 16
改成: d2 <= 9 -> 24 ; d2 >= 22 -> 19 (封底 16 -> 19)
下降限速 4 -> 2 档/帧 (与上升的 2/帧对称, 去掉"急刹再猛冲")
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
t = sub(t, "#define CTRL_SCHED_BASE_MIN         (16)",
        """#define CTRL_SCHED_BASE_MIN         (19)   /* 2026-12-08 21:55: 16 -> 19. 实测 base<=17 占 20% 的
                                            * 跑车时间, 那部分 |dev| 均值 23.2 —— S 弯被压到 16,
                                            * 一进一出就是掉 6~10 档再涨回来, 手感就是"磕绊". */""",
        "BASE_MIN 19")
t = sub(t, "#define CTRL_SCHED_D2_LO            (5)",
        """#define CTRL_SCHED_D2_LO            (9)    /* 2026-12-08 21:55: 5 -> 9. |d2| 6~10 分层对应的
                                            * |turn| 只有 28~44, 那是缓弯, 不该开始掉速度. */
#define CTRL_SCHED_D2_HI            (22)   /* 14 -> 22: 只有 |d2| >= 22 才压到封底 */
#define CTRL_SCHED_D2_LO_OLD        (5)""",
        "D2_LO 9 / HI 22")
t = sub(t, "#define CTRL_SCHED_D2_HI            (14)", "", "drop old HI")
t = sub(t, "#define CTRL_SCHED_D2_LO_OLD        (5)\r\n", "", "drop OLD marker")
t = sub(t, "#define CTRL_SCHED_DROP_STEP        (4.0f)",
        "#define CTRL_SCHED_DROP_STEP        (2.0f)", "DROP_STEP 2")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
