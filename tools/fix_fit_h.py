# -*- coding: utf-8 -*-
"""fix_fit_h.py -- track.h 那一段漏了 save"""
import io

CR = "\r\n"
p = "code/track.h"
t = io.open(p, encoding="gbk", newline="").read()

block = """/* ---- 2026-12-08: 中线整体拟合 (S 弯 / 曲率) ------------------------------
 * 扫描出来的是"一条线", 不是一个点: 前瞻行附近每一行只要中线来源有效就是一个观测.
 * 对 u = y - la 做最小二乘二次拟合  x(u) = c0 + c1*u + c2*u^2, 一次给出三个量,
 * 而且三者出自同一份数据 (旧的 dev 取一点, trend 取两点, d2 取三点, 三个算法三个噪声):
 *     dev   = c0 - W/2               前瞻行的横向偏差 (与旧 dev 同量纲)
 *     trend = x(la) - x(la+SPAN)     与旧 trend 同量纲 (far - near), Kt/Kff 不用改
 *     curv  = 2*c2 * 1000            px/行^2 x1000, 正 = 行号变大中线往右 (与 d2 同号)
 * 质量: fit_rows 参与行数, fit_rms 残差(px x10). 两者都合格才采用; 否则这一帧退回
 * 原来的两点法 —— 拟合不能把"看不清"变成"看起来很顺".
 * 为什么值得: 旧 trend 是相隔 30 行的两个点相减, 单点噪声直接放大成 1/30 的斜率噪声;
 * 拟合用 40 行左右, 残差还能当场算出来, 顺便把曲率一起给出来 (曲率前馈就用它).
 * `&` 现场开关, 便于 A/B. */
#define TRACK_FIT_ENABLE        (1)
#define TRACK_FIT_UP            (20)     // 前瞻行往上(远处)取几行
#define TRACK_FIT_DOWN          (28)     // 往下(近处)取几行
#define TRACK_FIT_MIN_ROWS      (10U)    // 至少几行才采用
#define TRACK_FIT_MIN_SPAN      (16)     // 参与行必须跨多少行(防止全挤在一侧)
#define TRACK_FIT_RMS_MAX       (35)     // 残差上限, px x10 (= 3.5 px)
#define TRACK_FIT_TREND_SPAN    (30)     // trend 的跨行数, 与旧 near = la+30 对齐
#define TRACK_FIT_CURV_MAX      (400)    // |curv| 上限 (px/行^2 x1000)

extern int16  track_fit_dev;                    // 拟合给出的前瞻行偏差(px)
extern int16  track_fit_trend;                  // 拟合给出的 far-near(px), 与旧 trend 同量纲
extern int16  track_fit_curv;                   // 拟合曲率(px/行^2 x1000)
extern uint8  track_fit_rows;                   // 本帧参与拟合的行数
extern uint8  track_fit_rms;                    // 本帧拟合残差(px x10)
extern uint8  track_fit_ok;                     // 1 = 本帧拟合可用
void  track_fit_set_enable(uint8 en);           // 串口 `&`
uint8 track_fit_get_enable(void);

"""

anchor = "//====================================================3. 处理结果======================================================"
anchor = anchor.replace("\r\n", "\n").replace("\n", CR)
block = block.replace("\r\n", "\n").replace("\n", CR)

if "TRACK_FIT_ENABLE" in t:
    print("  [skip] already there")
else:
    assert t.count(anchor) == 1, "anchor x%d" % t.count(anchor)
    t = t.replace(anchor, block + anchor)
    io.open(p, "w", encoding="gbk", newline="").write(t)
    print("  [ok] track.h fit block")

# sqrtf 需要 math.h
p2 = "code/track.c"
c = io.open(p2, encoding="gbk", newline="").read()
if "sqrtf" in c and "#include <math.h>" not in c:
    old = '#include "zf_common_headfile.h"'
    old = old.replace("\r\n", "\n").replace("\n", CR)
    n = c.count(old)
    print("  include anchor x%d" % n)
    c = c.replace(old, old + CR + "#include <math.h>" + CR, 1)
    io.open(p2, "w", encoding="gbk", newline="").write(c)
    print("  [ok] math.h")
