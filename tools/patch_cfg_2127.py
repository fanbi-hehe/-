# -*- coding: utf-8 -*-
"""patch_cfg_2127.py -- 按 21:27 两趟数据回退/推进两个数

1. T 0.40 -> 0.25: 同一 fit 设置下(都关)对比
     T=0.25 (21:21 B): mean|dturn| 6.6, |dturn|>=30 占 3.4%, 掉线踢腿峰值 70
     T=0.40 (21:27 A): mean|dturn| 11.6, >=30 占 10.3%, 峰值 96
   抖动 2~3 倍, 而 dev 没变好(|dev| p50 15 vs 16, <=5 占 28% vs 25%) -> 超前项在放大噪声, 回 0.25.

2. CTRL_SCHED_BASE_STRAIGHT 24 -> 28: 21:27 那趟 base_cmd 设了 28, 但 base_out 40~43% 的帧
   仍然是 24.0, 一帧都没超过 24 —— 上限把 28 吃掉了, 所以"28 那趟"其实没跑成. 要试 28 得改这里.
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
t = sub(t, "#define CTRL_DEV_RATE_T         (0.25f)",
        """#define CTRL_DEV_RATE_T         (0.25f)   /* 2026-12-08 晚: 试过 0.40, 变差 —— 同一 fit 设置下
                                           * mean|dturn| 6.6->11.6, |dturn|>=30 占比 3.4%->10.3%,
                                           * 掉线踢腿峰值 70->96, 而 dev 没变好. 超前项在放大速率噪声,
                                           * 所以回到 0.25 (实测这一档最干净). */""",
        "T back to 0.25")
t = sub(t, "#define CTRL_SCHED_BASE_STRAIGHT    (24)   /* 2026-12-08 晚: 20 -> 24.",
        "#define CTRL_SCHED_BASE_STRAIGHT    (28)   /* 2026-12-08 22:00: 24 -> 28 (第一次真提速).\r\n"
        "                                            * 21:27 那趟 base_cmd 设到 28, 但 base_out 有 40~43% 的帧\r\n"
        "                                            * 还是 24.0、一帧没超过 24 —— 上限把 28 吃掉了, 等于没试.\r\n"
        "                                            * 判据: 看干净直道的 |dev| p90 和 |dturn|>=30 占比有没有变差.\r\n"
        "                                            *\r\n"
        "                                            * [2026-12-08 晚: 20 -> 24.",
        "STRAIGHT 28")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
