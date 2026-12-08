# -*- coding: utf-8 -*-
"""patch_trend_ahead.py -- trend 改成"看前方", 而不是"看近处"

用户的原则: 窄口/弯道不该单独做机制, 普通循迹就该能应付. 那就得看它为什么看不见。

用代码移植版 (tools/replay_track.py, track.c 的 Python 移植) 原样跑那两帧:
  21:53:04  dev=+4   trend=-5    la_src=BOTH both=118   <- 判成"居中、直道"
  21:52:59  dev=+8   trend=-19   la_src=BOTH both=118
而逐行量出来窄口中心在 80.8, 车中心 94, 窄口从 row 45(500 mm) 开始。

原因不是算法不聪明, 是取行位置:
  dev  = mid(59)                       395 mm
  trend= mid(59) - mid(89)             395 -> 270 mm  (看的是"后方")
  窄口的信息在 row 43~45 = 500~546 mm  -> 从来没被取过

改法(通用, 不是窄口专用): trend 取 la-30 (即 row 29 ≈ 690 mm) 与 la 的差.
  mid(29)=83, mid(59)=98 -> trend = -15  -> 提前往左
符号约定不变(都是"远的减小近的"), Kt/Kff 不用动.
la-30 采不到(单边/出画)时退回原来的 la+30, 再不行用拟合的 trend.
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


# ------------------------------------------------------------------ track.h
p = "code/track.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define TRACK_FIT_ENABLE        (1)",
        """/* ---- 2026-12-08: trend 看前方 ------------------------------------------
 * 原来的 trend = mid(la) - mid(la+30), 两个点都落在车前 270~395 mm, 也就是"后方";
 * 窄口/弯的信息在 500 mm 以外, 从来没被取过 —— 用移植版原样跑现场帧,
 * dev=+4 / trend=-5, 判成"居中直道", 而窄口中心其实偏左 13 px.
 * 改成 trend = mid(la-30) - mid(la) (690 mm 与 395 mm 的差), 符号约定不变
 * (都是"远的减近的"), Kt/Kff 不用动. 采不到时退回原定义, 再不行用拟合值. */
#define TRACK_TREND_AHEAD       (1)
#define TRACK_TREND_AHEAD_SPAN  (30)    // 往前看几行(行号减)
#define TRACK_TREND_AHEAD_MAX   (60)    // |la-30 与 la 的中线差| 超过此值不可信(单边/出画)

#define TRACK_FIT_ENABLE        (1)""",
        "TREND_AHEAD macros")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ track.c
p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()

# 局部量: ahead 行 + trend_ahead 标志
t = sub(t, """    int16 dev = track_last_good_dev;
    int16 norm = track_last_good_norm;
    int16 trend = track_last_good_trend;""",
        """    int16 dev = track_last_good_dev;
    int16 norm = track_last_good_norm;
    int16 trend = track_last_good_trend;
    uint8 trend_ahead = 0;""",
        "trend_ahead var")

t = sub(t, """    near = la + 30;                               // 28cm 机位: 25 行 * 1.223 = 30
    if(near > (TRACK_H - 1))      { near = TRACK_H - 1; }""",
        """    near = la + 30;                               // 28cm 机位: 25 行 * 1.223 = 30
    if(near > (TRACK_H - 1))      { near = TRACK_H - 1; }""",
        "noop near")

t = sub(t, """        la_ok  = track_sample_mid(la, &far_mid, &hw);
        la_src = track_sample_last_src;""",
        """        la_ok  = track_sample_mid(la, &far_mid, &hw);
        la_src = track_sample_last_src;""",
        "noop la")

t = sub(t, """        dev = far_mid - (TRACK_W / 2);
        trend = far_mid - near_mid;
        /* 2026-12-08: 拟合只接管 trend (斜率) —— 它是"整条线"的量, 用 38 行最小二乘
         * 比相隔 30 行的两点相减干净得多. dev 保持前瞻行的实测值: 48 行的二次拟合在 S 弯里
         * 会把两段弯平均掉, 车按"平均"走就不丝滑. 曲率走 track_fit_curv (不经过这里). */
        if(track_fit_scan(la))
        {
            trend = track_fit_trend;
        }""",
        """        dev = far_mid - (TRACK_W / 2);
        trend = far_mid - near_mid;
#if TRACK_TREND_AHEAD
        /* 2026-12-08: 往前看. trend = mid(la-SPAN) - mid(la), 与老定义同号(远的减近的).
         * 这样窄口/弯在 500~690 mm 处就能进 trend, 而不是等它到 395 mm. */
        {
            int16 ahead_row = (int16)(la - TRACK_TREND_AHEAD_SPAN);
            int16 ahead_mid = 0;
            int16 ahead_hw  = 0;

            if(ahead_row < TRACK_ROI_TOP) { ahead_row = TRACK_ROI_TOP; }
            if((ahead_row < la) && track_sample_mid(ahead_row, &ahead_mid, &ahead_hw))
            {
                int16 d = (int16)(ahead_mid - far_mid);

                if((d <= TRACK_TREND_AHEAD_MAX) && (d >= -TRACK_TREND_AHEAD_MAX))
                {
                    trend = d;
                    trend_ahead = 1;
                }
            }
        }
#endif
        /* 2026-12-08: 拟合只在"往前也采不到"时接管 trend —— 它的窗口 (la-16..la+22)
         * 不覆盖 la-30, 拿它去外推到 la-30 会放大误差(现场帧实测外推到 x(la+30)=182,
         * 明显荒谬). 曲率仍然每帧都算(track_fit_curv 给调度用). */
        if(track_fit_scan(la))
        {
            if(0 == trend_ahead) { trend = track_fit_trend; }
        }""",
        "trend ahead in deviation")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")
