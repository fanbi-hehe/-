# -*- coding: utf-8 -*-
"""patch_lost_debounce.py -- 治"弯里不丝滑"的真正原因: 掉线时转向被硬清零

21:11 那轮实测 (A 段 42~187 s):
  进入 LOST/HOLD/RECOVERY/WFOL 的事件 24 次, 中位持续 12 帧(0.26 s)
  事件前后 5 帧内 |Δturn| 峰值: 中位 70, p90 140, 最大 210 milli; 平时只有 4
  典型现场 (79.37~79.48 s):
       dev -102  turn -210   pst 2(HOLD)
       dev    0  turn    0   pst 0(LOST)   <- 一帧清零
       dev  -93  turn  -70   pst 3(RECOVERY)
       dev  -94  turn -280                 <- 4 帧甩回去
  根因两条:
    track.c   LOST 时把 dev/trend 直接清零 -> 转向命令失去输入
    control.c LOST 分支 ctrl_turn_ratio = 0 是硬赋值, 绕过了 slew 限幅

三处修:
  1. track.h  TRACK_LOST_HOLD_MS = 60: LOST 头 60 ms 保持上一帧 dev/trend(真丢了才归零)
  2. control.c LOST 分支改成 ctrl_ratio_limited(0, dt) —— 走 slew, 3 帧退到 0
  3. track.h  TRACK_DEV_STEP_MAX 12 -> 6: 物理上限(ratio 0.30 时 yaw≈0.96 rad/s,
     ×L 395 mm = 380 mm/s ≈ 274 px/s ≈ 6 px/帧), 12 太松, 放过了视觉的假跳变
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


# ---------------------------------------------------------------- track.h
p = "code/track.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define TRACK_DEV_STEP_MAX             (12)      // dev 每帧最大变化(px); 实测 20 ms 车走不到 1 px",
        "#define TRACK_DEV_STEP_MAX             (6)       // dev 每帧最大变化(px).\r\n"
        "                                                  // 2026-12-08: 12 -> 6. 物理上限: ratio 到 0.30 时\r\n"
        "                                                  // yaw ≈ 0.96 rad/s, × 前瞻 395 mm = 380 mm/s ≈ 274 px/s\r\n"
        "                                                  // ≈ 6 px/帧; 12 等于放过了视觉的假跳变(实测单帧 18 px)",
        "DEV_STEP 6")
t = sub(t, "#define TRACK_WFOL_TREND_DECAY_MS      (400U)",
        "#define TRACK_LOST_HOLD_MS             (60U)     // 2026-12-08: LOST 头 60 ms 保持上一帧 dev/trend.\r\n"
        "                                                  // 实测掉线中位 12 帧(0.26 s), 一进来就清零会让转向\r\n"
        "                                                  // 一帧从 -210 掉到 0, 恢复再甩回 -280 —— 弯里不丝滑的主因\r\n"
        "#define TRACK_WFOL_TREND_DECAY_MS      (400U)",
        "LOST_HOLD_MS")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ---------------------------------------------------------------- track.c
p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "int16  track_fit_dev   = 0;",
        "static uint32 track_lost_since_ms = 0;          // 2026-12-08: LOST 起点(宽限用)\r\n"
        "int16  track_fit_dev   = 0;",
        "lost_since static")
t = sub(t, """    if(TRACK_PATH_LOST == track_path_state)
    {
        track_lost_flag = 1;
        track_path_hold_ms = 0;
        dev = 0;
        norm = 0;
        trend = 0;
    }
    else
    {
        track_lost_flag = 0;
    }""",
        """    if(TRACK_PATH_LOST == track_path_state)
    {
        track_lost_flag = 1;
        track_path_hold_ms = 0;
        /* 2026-12-08: LOST 头 TRACK_LOST_HOLD_MS 保持上一帧的 dev/trend.
         * 原先立刻清零, 而 control.c 的 LOST 分支又把 ctrl_turn_ratio 硬置 0 ——
         * 一次掉线就是"轮子瞬间打直再甩回去". 速度侧不受影响: 仍然按 LOST 处理
         * (track_lost_flag / track_path_state / base 斜坡全都不变), 只是转向输入
         * 多留 60 ms 的连续性; 真丢了 60 ms 之后照旧归零. */
        if(0 == track_lost_since_ms) { track_lost_since_ms = now; }
        if((now - track_lost_since_ms) < TRACK_LOST_HOLD_MS)
        {
            dev   = track_last_good_dev;
            norm  = track_last_good_norm;
            trend = track_last_good_trend;
        }
        else
        {
            dev = 0;
            norm = 0;
            trend = 0;
        }
    }
    else
    {
        track_lost_flag = 0;
        track_lost_since_ms = 0;
    }""",
        "lost debounce")

# 清零/复位路径也要清 lost_since
io.open(p, "w", encoding="gbk", newline="").write(t)

# ---------------------------------------------------------------- control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """            ctrl_base_f = 0.0f;
            ctrl_turn_ratio = 0.0f;
            ctrl_hold_ratio = 0.0f;
            ctrl_dev_f = 0.0f;
            ctrl_trend_f = 0.0f;
            break;""",
        """            ctrl_base_f = 0.0f;
            /* 2026-12-08: 不再硬置 0 —— 实测那一下能一帧跳 210 milli(绕过 slew),
             * 车就是"顿一下". 走 slew 限幅, 3 帧退到 0, 手感和连续性都保住;
             * 真 LOST 时 base 已经在斜坡归零, 转向慢慢居中不影响停车. */
            ctrl_ratio_limited(0.0f, dt_ms);
            ctrl_hold_ratio = 0.0f;
            ctrl_dev_f = 0.0f;
            ctrl_trend_f = 0.0f;
            break;""",
        "LOST ratio slew")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
