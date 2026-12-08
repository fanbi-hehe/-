# -*- coding: utf-8 -*-
"""ch5_fitcurv.py -- osc ch5: Kff(常量) -> track_fit_curv(拟合曲率)"""
import io

p = "code/link_wifi.c"
t = io.open(p, encoding="gbk", newline="").read()
old = "        link_osc[5]  = (float)control_get_trend_ff_x10000();    /* Kff x10000 */"
new = ("        link_osc[5]  = (float)track_fit_curv;                  /* 2026-12-08: 拟合曲率(px/行^2 x1000);\r\n"
       "                                                                 * 原来是 Kff x10000 —— 那是个常量(6), 白占一通道.\r\n"
       "                                                                 * 用它和 ch10(d2) 同帧对比, 标速度调度和曲率前馈的 kc */")
if new in t:
    print("[skip]")
else:
    assert t.count(old) == 1, t.count(old)
    io.open(p, "w", encoding="gbk", newline="").write(t.replace(old, new))
    print("[ok] ch5 -> fit_curv")
