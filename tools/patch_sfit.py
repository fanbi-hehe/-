# -*- coding: utf-8 -*-
"""patch_sfit.py -- 拟合只管'斜率和曲率', dev 回到前瞻行实测值

理由: 窗口 [la-20, la+28] = 48 行 ≈ 220 mm. 对一条圆弧, 二次拟合是精确的;
但对 S 弯(两个弯相距 150~250 mm), 一个二次多项式表达不出来, 拟合出来的 c0
(前瞻行上的值) 是这段弦的"平均", 车会按平均值走 -> 进 S 的第二个弯时提前把方向
掰平, 出来再补 —— 手感就是"不丝滑". 斜率 c1 和曲率 c2 本来就是整体的量, 用整条线
是优点; 而 dev 是要"当下准"的量, 用平均就是缺点.

所以: dev 用前瞻行的实测中线(和所有历史调参一致), trend/curv 继续用拟合.
顺带把窗口收窄到 [la-16, la+22] (38 行 ≈ 175 mm), 减少平均跨度.
"""
import io

CR = "\r\n"

p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()

old = """        /* 2026-12-08: 拟合优先. 只用本帧同一批实测行, 不合格(行数/残差)就保持上面的两点法. */
        if(track_fit_scan(la))
        {
            dev   = track_fit_dev;
            trend = track_fit_trend;
        }"""
new = """        /* 2026-12-08: 拟合只接管 trend (斜率) —— 它是"整条线"的量, 用 38 行最小二乘
         * 比相隔 30 行的两点相减干净得多. dev 保持前瞻行的实测值: 48 行的二次拟合在 S 弯里
         * 会把两段弯平均掉, 车按"平均"走就不丝滑. 曲率走 track_fit_curv (不经过这里). */
        if(track_fit_scan(la))
        {
            trend = track_fit_trend;
        }"""
old = old.replace("\r\n", "\n").replace("\n", CR)
new = new.replace("\r\n", "\n").replace("\n", CR)
assert t.count(old) == 1
t = t.replace(old, new)
io.open(p, "w", encoding="gbk", newline="").write(t)
print("[ok] dev 回到实测, trend 用拟合")

p = "code/track.h"
h = io.open(p, encoding="gbk", newline="").read()
old = "#define TRACK_FIT_UP            (20)     // 前瞻行往上(远处)取几行"
new = "#define TRACK_FIT_UP            (16)     // 前瞻行往上(远处)取几行 (2026-12-08: 20->16, 收窄平均跨度)"
old2 = "#define TRACK_FIT_DOWN          (28)     // 往下(近处)取几行"
new2 = "#define TRACK_FIT_DOWN          (22)     // 往下(近处)取几行 (2026-12-08: 28->22)"
for o, n in ((old, new), (old2, new2)):
    o = o.replace("\r\n", "\n").replace("\n", CR)
    n = n.replace("\r\n", "\n").replace("\n", CR)
    if n in h:
        continue
    assert h.count(o) == 1, o
    h = h.replace(o, n)
io.open(p, "w", encoding="gbk", newline="").write(h)
print("[ok] 窗口 48 -> 38 行")
