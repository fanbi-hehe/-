# -*- coding: utf-8 -*-
"""patch_corner_fix.py -- 修"弯道过不了": 单边降权撤掉 + 曲率不可用不再当直道 + dev 兜底

21:36 那趟 (base_cmd=28, STRAIGHT=28 已生效 42% 帧):
  la_src=1  |dev| 10.1  |turn| 28.4
  la_src=2  |dev| 40.5  |turn| 52.0        <- 21:21 是 32.9 / 76.2
  |dev|>40 占 35%                          <- 21:21 是 19%
  40.2~42.5 s 现场: dev -40~-67, d2 只有 -1~-8, base 28, turn 只有 -10~-30

两条原因, 都是自己加的:
  1. la2_gain 0.70: 单边帧(占 57%)的差速量直接砍 30%. 差速 = base x Kd_eff x dev
     = 0.04 x dev (与 base 无关, 这是 REF20 的设计), 再乘 0.7 -> 0.028 x dev.
     dev 45 时差速从 1.8 掉到 1.26 个速度单位 -> 弯里拐不够.
  2. 速度调度: `if(0 == curv_ok) return STRAIGHT` —— 曲率算不出来的帧(恰恰是最难的弯)
     直接被当成直道给 28. 实测 base>=27 且 |d2|<=5 的帧有 607 帧, |dev| 均值 26.8.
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
t = sub(t, "#define CTRL_LA2_GAIN_DEFAULT   (0.70f)",
        """#define CTRL_LA2_GAIN_DEFAULT   (1.00f)   /* 2026-12-08 21:36 实测: 0.70 过不了弯 ——
                                          * la_src=2 的 |turn| 从 76 掉到 52, |dev| 从 33 涨到 40,
                                          * |dev|>40 占比 19% -> 35%. 差速量本来就与 base 无关
                                          * (0.04 x dev), 再乘 0.7 就只剩 0.028 x dev, 拐不动.
                                          * 保留这个开关( `(` / `)` )但默认关, 想试 0.85 可以现场调 */""",
        "la2_gain 1.00")
t = sub(t, "#define CTRL_SCHED_BASE_MIN         (16)",
        """#define CTRL_SCHED_DEV_GUARD        (30)   /* 2026-12-08: dev 兜底. |dev| >= 此值时把 base 压到下面那档.
                                          * 依据: base>=27 的帧里有 299 帧 |dev|>=30(最大 67), 车在弯里
                                          * 却按直道速度跑; 曲率在那些帧又恰好算不出来, 指望不上. */
#define CTRL_SCHED_BASE_DEV         (20)   /* dev 兜底档 */
#define CTRL_SCHED_BASE_MIN         (16)""",
        "DEV_GUARD")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """static float ctrl_sched_cap (void)
{
    float d2;
    float k;

    if(0 != element_guidance.active)
    {
        return (float)CTRL_SCHED_BASE_ELEMENT;
    }
    if(0 == track_debug_curv_ok)
    {
        return (float)CTRL_SCHED_BASE_STRAIGHT;
    }

    d2 = ctrl_curv_abs_f;
    if(d2 <= (float)CTRL_SCHED_D2_LO) { return (float)CTRL_SCHED_BASE_STRAIGHT; }
    if(d2 >= (float)CTRL_SCHED_D2_HI) { return (float)CTRL_SCHED_BASE_MIN; }

    k = (d2 - (float)CTRL_SCHED_D2_LO) /
        ((float)CTRL_SCHED_D2_HI - (float)CTRL_SCHED_D2_LO);
    return (float)CTRL_SCHED_BASE_STRAIGHT -
           k * ((float)CTRL_SCHED_BASE_STRAIGHT - (float)CTRL_SCHED_BASE_MIN);
}""",
        """static float ctrl_sched_cap (void)
{
    float d2;
    float k;
    float cap;
    int16 dev = track_dev;

    if(0 != element_guidance.active)
    {
        return (float)CTRL_SCHED_BASE_ELEMENT;
    }

    /* 2026-12-08: 曲率算不出来时不再当直道.
     * ctrl_curv_abs_update() 在 curv_ok=0 时本来就"保持上一次的值", 这里直接用保持值;
     * 原先这里 return STRAIGHT, 等于把"看不到弯"当成"没有弯", 而算不出曲率的帧
     * 恰恰是最难的弯 —— 实测 base>=27 且 |d2|<=5 的 607 帧里 |dev| 均值 26.8. */
    d2 = ctrl_curv_abs_f;
    if(d2 <= (float)CTRL_SCHED_D2_LO)      { cap = (float)CTRL_SCHED_BASE_STRAIGHT; }
    else if(d2 >= (float)CTRL_SCHED_D2_HI) { cap = (float)CTRL_SCHED_BASE_MIN; }
    else
    {
        k = (d2 - (float)CTRL_SCHED_D2_LO) /
            ((float)CTRL_SCHED_D2_HI - (float)CTRL_SCHED_D2_LO);
        cap = (float)CTRL_SCHED_BASE_STRAIGHT -
              k * ((float)CTRL_SCHED_BASE_STRAIGHT - (float)CTRL_SCHED_BASE_MIN);
    }

    /* dev 兜底: 偏了这么多就别跑直道速度了, 先回来 */
    if((dev >= (int16)CTRL_SCHED_DEV_GUARD) || (dev <= -(int16)CTRL_SCHED_DEV_GUARD))
    {
        if(cap > (float)CTRL_SCHED_BASE_DEV) { cap = (float)CTRL_SCHED_BASE_DEV; }
    }
    return cap;
}""",
        "sched no-straight-fallback + dev guard")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
