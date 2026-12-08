# -*- coding: utf-8 -*-
"""patch_swing_fix.py -- 修"使劲打摆子":

1. STRAIGHT 28 -> 24: 21:42 vs 21:21 的唯一共同差异就是上限.
   21:21 (base24): |dev| 均值 20.2 中位 12, la1 8.9, mean|ddev| 1.04, |turn|>=30 占 2.9%
   21:36 (28, la2=0.7): |dev| 30.5, la1 10.1
   21:42 (28, la2=1.0 + dev 兜底): |dev| 27.6 中位 25, la1 14.9, mean|ddev| 2.23, >40 占 27%
   -> 28 对这版环路就是太快: 差速量 = 0.04*dev 与车速无关, 但弯里需要的差速 ∝ v,
      28 比 24 差 17% 权限, 车跑宽 -> dev 涨 -> 兜底一压 -> 打摆.

2. base 下降改成限速下降 (原来 clamp 是瞬间跳, 一帧能掉 6 个速度单位, 而回升是 2/帧):
   瞬间掉 -> 差速也跟着瞬间掉 -> 就是"打摆"的手感. 现在降也限 4/帧.

3. dev 兜底改成连续映射(|dev| 20~35 之间 24->18 线性), 去掉阈值开关式抖动.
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


# ------------------------------------------------------------------ control.h
p = "code/control.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define CTRL_SCHED_BASE_STRAIGHT    (28)",
        """#define CTRL_SCHED_BASE_STRAIGHT    (24)   /* 2026-12-08 21:45: 28 -> 24 回退.
                                            * 28 跑了两次(21:36 / 21:42)都比 24 差:
                                            * |dev| 均值 20.2->27.6, la1 8.9->14.9, mean|ddev| 1.04->2.23,
                                            * |dev|>40 占 19%->27%. 原因: 差速量 = 0.04*dev 与车速无关,
                                            * 但弯里需要的差速 ∝ v —— 28 比 24 少 17% 权限, 车跑宽.
                                            * 要再提速, 先把 CTRL_GAIN_REF_BASE 从 20 抬到 24 (差速 +20%),
                                            * 再改这里; 一次只动一个.
                                            *
                                            * [2026-12-08 22:00: 24 -> 28 (第一次真提速).""",
        "STRAIGHT 24")
t = sub(t, "#define CTRL_SCHED_DEV_GUARD        (30)",
        """#define CTRL_SCHED_DEV_GUARD        (20)   /* 2026-12-08: dev 兜底起点(连续, 不是阈值开关).
                                           * |dev| 从 20 线性压到 35, base 从 STRAIGHT 压到 BASE_DEV. */""",
        "DEV_GUARD 20")
t = sub(t, "#define CTRL_SCHED_BASE_DEV         (20)   /* dev 兜底档 */",
        """#define CTRL_SCHED_DEV_FULL         (35)   /* |dev| >= 此值 -> base 降到下面那档 */
#define CTRL_SCHED_BASE_DEV         (18)   /* dev 兜底档 */
#define CTRL_SCHED_DROP_STEP        (4.0f) /* 每 20 ms 允许往下掉几档.
                                            * 原来 clamp 是瞬间跳(一帧能掉 6 档), 而回升是 2/帧 ->
                                            * 速度是"瞬间掉 + 慢慢回"的锯齿, 差速跟着跳, 就是打摆. */""",
        "DEV_FULL/DROP_STEP")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()

t = sub(t, """    /* dev 兜底: 偏了这么多就别跑直道速度了, 先回来 */
    if((dev >= (int16)CTRL_SCHED_DEV_GUARD) || (dev <= -(int16)CTRL_SCHED_DEV_GUARD))
    {
        if(cap > (float)CTRL_SCHED_BASE_DEV) { cap = (float)CTRL_SCHED_BASE_DEV; }
    }
    return cap;""",
        """    /* dev 兜底: 连续映射, 不做阈值开关.
     * 2026-12-08 21:42 那趟用的是"|dev|>=30 就压到 20"的硬阈值, 车在阈值附近来回穿,
     * base 28<->20 一帧一跳 —— 这就是"使劲打摆". 改成 |dev| 20~35 之间线性从
     * STRAIGHT 压到 BASE_DEV, dev 平滑变化则速度也平滑变化. */
    {
        int16 ad = (int16)((dev >= 0) ? dev : -dev);
        float f;

        if(ad > (int16)CTRL_SCHED_DEV_GUARD)
        {
            f = ((float)ad - (float)CTRL_SCHED_DEV_GUARD) /
                ((float)CTRL_SCHED_DEV_FULL - (float)CTRL_SCHED_DEV_GUARD);
            if(f > 1.0f) { f = 1.0f; }
            {
                float cap_dev = (float)CTRL_SCHED_BASE_STRAIGHT -
                                f * ((float)CTRL_SCHED_BASE_STRAIGHT - (float)CTRL_SCHED_BASE_DEV);
                if(cap_dev < cap) { cap = cap_dev; }
            }
        }
    }
    return cap;""",
        "dev guard continuous")

t = sub(t, """        float sched = ctrl_sched_cap();
        if(ctrl_base_f > sched)
        {
            ctrl_base_f = sched;
            if(0 != element_guidance.active) { ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT; }
            else                              { ctrl_plan_limit_reason = CTRL_LIMIT_CURVE; }
        }""",
        """        float sched = ctrl_sched_cap();
        if(ctrl_base_f > sched)
        {
            /* 2026-12-08: 降也限速. 原来是一帧跳到 sched(实测一帧掉 6 档),
             * 回升是 2/帧 -> 锯齿. 差速 = base x ratio 跟着一起跳, 就是打摆. */
            ctrl_base_f -= CTRL_SCHED_DROP_STEP;
            if(ctrl_base_f < sched) { ctrl_base_f = sched; }
            if(0 != element_guidance.active) { ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT; }
            else                              { ctrl_plan_limit_reason = CTRL_LIMIT_CURVE; }
        }""",
        "base drop rate limit")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
