# -*- coding: utf-8 -*-
"""patch_softstart.py -- 慢启动: 起步 1 s 内 base 按时间线性放开

用户: "电机最开始响应有点问题, 慢启动 1 秒就行".
现状: ctrl_base_out_f 每帧 +2(CTRL_RAMP), 0->24 只要 12 帧 = 0.24 s, 等于一步到位.

做法: 复用 ctrl_start_tick(control_start 里已经记了), 起步 CTRL_SOFT_START_MS 内
把 ramp 的目标压成 base_target * t/T, 所以 1 s 从 0 线性到目标速度, 之后照常 2/帧.
不用新增计时器, 也不影响 stall 判据(它本来就要等 CTRL_STALL_MS 才开始查).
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
t = sub(t, "#define CTRL_RAMP               (2.0f)",
        """/* 2026-12-08: 慢启动. 电机最开始那一下响应不好(一顿/一轮先动), 原来 0->24 只要 0.24 s,
 * 等于一步到位. 现在起步 CTRL_SOFT_START_MS 内把 base 按时间线性放开:
 *     base_cap = base_target * t / CTRL_SOFT_START_MS
 * 1 s 从 0 到 24 就是 0.48/帧 —— 比 CTRL_RAMP(2/帧) 慢 4 倍, 由它主导.
 * 设 0 就关掉慢启动, 回到 2/帧. */
#define CTRL_SOFT_START_MS      (1000U)
#define CTRL_RAMP               (2.0f)""",
        "SOFT_START macro")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()

t = sub(t, """    if(ctrl_base_out_f < base_target)
    {
        ctrl_base_out_f += CTRL_RAMP;
        if(ctrl_base_out_f > base_target) { ctrl_base_out_f = base_target; }
    }
    else if(ctrl_base_out_f > base_target)
    {
        ctrl_base_out_f -= CTRL_RAMP;
        if(ctrl_base_out_f < base_target) { ctrl_base_out_f = base_target; }
    }""",
        """    /* 2026-12-08: 慢启动. 起步 1 s 内把 ramp 的目标按时间线性放开.
     * 用 ctrl_start_tick(control_start 里记的), 不新增计时器. */
    ramp_target = base_target;
#if (CTRL_SOFT_START_MS > 0)
    if(CTRL_RUN == ctrl_state)
    {
        uint32 el = now - ctrl_start_tick;

        if(el < (uint32)CTRL_SOFT_START_MS)
        {
            float cap = base_target * (float)el / (float)CTRL_SOFT_START_MS;

            if(ramp_target > cap) { ramp_target = cap; }
        }
    }
#endif

    if(ctrl_base_out_f < ramp_target)
    {
        ctrl_base_out_f += CTRL_RAMP;
        if(ctrl_base_out_f > ramp_target) { ctrl_base_out_f = ramp_target; }
    }
    else if(ctrl_base_out_f > ramp_target)
    {
        ctrl_base_out_f -= CTRL_RAMP;
        if(ctrl_base_out_f < ramp_target) { ctrl_base_out_f = ramp_target; }
    }""",
        "soft start ramp")

t = sub(t, """    float base_target;
    float ratio_abs;""",
        """    float base_target;
    float ramp_target;
    float ratio_abs;""",
        "ramp_target var")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
