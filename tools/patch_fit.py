# -*- coding: utf-8 -*-
"""patch_fit.py -- 中线整体拟合: 把"两点差值"换成"整条线的最小二乘二次拟合"

动 code/track.h (参数 + 变量 + 原型) 与 code/track.c (track_fit_scan + 接进 track_deviation)
以及 user/cpu0_main.c (键 `&` 开关).
"""
import io

CR = "\r\n"


def load(p):
    return io.open(p, encoding="gbk", newline="").read()


def save(p, s):
    io.open(p, "w", encoding="gbk", newline="").write(s)


def sub(t, old, new, tag):
    old = old.replace("\r\n", "\n").replace("\n", CR)
    new = new.replace("\r\n", "\n").replace("\n", CR)
    if new in t:
        print("  [skip] %s" % tag)
        return t
    if t.count(old) != 1:
        raise SystemExit("anchor x%d: %s" % (t.count(old), tag))
    print("  [ok]   %s" % tag)
    return t.replace(old, new)


# ------------------------------------------------------------------ track.h
p = "code/track.h"
t = load(p)

anchor = "#define TRACK_FIT_TREND_SPAN    (30)"
if anchor not in t:
    anchor = "//====================================================3. 处理结果======================================================"
    block = crlf_block = """/* ---- 2026-12-08: 中线整体拟合 (S 弯 / 曲率) ------------------------------
 * 扫描出来的是"一条线", 不是一个点: 前瞻行附近每一行只要中线来源有效就是一个观测.
 * 对 u = y - la 做最小二乘二次拟合  x(u) = c0 + c1*u + c2*u^2, 一次给出三个量,
 * 而且三者出自同一份数据 (旧的 dev 取一点, trend 取两点, d2 取三点, 三个算法三个噪声):
 *     dev   = c0 - W/2               前瞻行的横向偏差 (与旧 dev 同量纲)
 *     trend = c0 - x(+TREND_SPAN)    与旧 trend 同量纲 (far - near), Kt/Kff 不用改
 *     curv  = 2*c2 * 1000            px/行^2 x1000, 正 = 行号变大中线往右 (与 d2 同号)
 * 质量: fit_rows 参与行数, fit_rms 残差(px x10). 两者都合格才采用; 否则这一帧退回
 * 原来的两点法 —— 拟合不能把"看不清"变成"看起来很顺".
 * 为什么值得: 旧 trend 是相隔 30 行的两个点相减, 单点噪声直接放大成 1/30 的斜率噪声;
 * 拟合用 40+ 行, 残差还能当场算出来, 顺便把曲率一起给出来 (曲率前馈就用它).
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
    t = sub(t, anchor, block, "track.h fit params")

# ------------------------------------------------------------------ track.c
p = "code/track.c"
t = load(p)

# 1) 变量定义: 放在 track_trend 定义附近
anchor = "int16 track_trend"
i = t.find(anchor)
assert i >= 0, "track_trend decl"
line_end = t.find(CR, i)
decl = t[i:line_end]
new_decl = decl + CR + """int16  track_fit_dev   = 0;
int16  track_fit_trend = 0;
int16  track_fit_curv  = 0;
uint8  track_fit_rows  = 0;
uint8  track_fit_rms   = 0;
uint8  track_fit_ok    = 0;
#if (0 == TRACK_FIT_ENABLE)
static uint8 track_fit_en = 0;
#else
static uint8 track_fit_en = 1;
#endif"""
t = sub(t, decl, new_decl, "track.c fit vars")

# 2) 拟合函数 + 接入, 放在 track_deviation 之前
anchor = "static void track_deviation (void)"
block = """/* 2026-12-08: 中线整体拟合. 推导与用途见 track.h TRACK_FIT_* 注释.
 * 只用"这一行真有中线"的行 (边线实测/单边补线), 外推行和元素层画的线不参与. */
static uint8 track_fit_scan (int16 la)
{
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f, s4 = 0.0f;
    float t0 = 0.0f, t1 = 0.0f, t2 = 0.0f;
    float det, c0, c1, c2;
    float span_lo = 0.0f, span_hi = 0.0f;
    float rms;
    int16 y, u;
    int16 y0 = (int16)(la - TRACK_FIT_UP);
    int16 y1 = (int16)(la + TRACK_FIT_DOWN);
    uint8 n = 0;

    track_fit_ok = 0;
    if(0 == track_fit_en) { return 0; }
    if(y0 < 0)            { y0 = 0; }
    if(y1 > (TRACK_H - 1)){ y1 = TRACK_H - 1; }

    for(y = y0; y <= y1; y ++)
    {
        uint8 src = track_mid_src[y];
        float x;

        if((TRACK_MID_BOTH_MEASURED != src) && (TRACK_MID_SINGLE_ESTIMATED != src)) { continue; }
        if(0 == track_edge_valid[y]) { continue; }
        x = (float)track_mid_fixed[y];
        u = (int16)(y - la);
        {
            float uf = (float)u;
            float u2 = uf * uf;

            s0 += 1.0f; s1 += uf; s2 += u2; s3 += u2 * uf; s4 += u2 * u2;
            t0 += x;    t1 += uf * x; t2 += u2 * x;
            if(0 == n) { span_lo = uf; span_hi = uf; }
            if(uf < span_lo) { span_lo = uf; }
            if(uf > span_hi) { span_hi = uf; }
            n ++;
        }
    }

    track_fit_rows = n;
    track_fit_rms  = 0;
    if(n < TRACK_FIT_MIN_ROWS) { return 0; }
    if((span_hi - span_lo) < (float)TRACK_FIT_MIN_SPAN) { return 0; }

    /* 3x3 正规方程, Cramer 法则 */
    det = s0 * (s2 * s4 - s3 * s3)
        - s1 * (s1 * s4 - s3 * s2)
        + s2 * (s1 * s3 - s2 * s2);
    if((det > -1.0e-3f) && (det < 1.0e-3f)) { return 0; }

    c0 = (t0 * (s2 * s4 - s3 * s3)
        - s1 * (t1 * s4 - s3 * t2)
        + s2 * (t1 * s3 - s2 * t2)) / det;
    c1 = (s0 * (t1 * s4 - s3 * t2)
        - t0 * (s1 * s4 - s3 * s2)
        + s2 * (s1 * t2 - t1 * s2)) / det;
    c2 = (s0 * (s2 * t2 - t1 * s3)
        - s1 * (s1 * t2 - t1 * s2)
        + t0 * (s1 * s3 - s2 * s2)) / det;

    /* 残差: 逐行算回去, 均方根 x10 */
    {
        float acc = 0.0f;
        for(y = y0; y <= y1; y ++)
        {
            uint8 src = track_mid_src[y];
            float uf, pred, e;

            if((TRACK_MID_BOTH_MEASURED != src) && (TRACK_MID_SINGLE_ESTIMATED != src)) { continue; }
            if(0 == track_edge_valid[y]) { continue; }
            uf   = (float)(y - la);
            pred = c0 + c1 * uf + c2 * uf * uf;
            e    = (float)track_mid_fixed[y] - pred;
            acc += e * e;
        }
        rms = sqrtf(acc / (float)n) * 10.0f;
        if(rms > 255.0f) { rms = 255.0f; }
        track_fit_rms = (uint8)(rms + 0.5f);
    }

    if(track_fit_rms > TRACK_FIT_RMS_MAX) { return 0; }

    {
        float dv = c0 - (float)(TRACK_W / 2);
        float sp = (float)TRACK_FIT_TREND_SPAN;
        float tr = -(c1 * sp + c2 * sp * sp);      /* 与旧 trend 同号: x(la) - x(la+SPAN) */

        track_fit_dev   = (int16)((dv >= 0.0f) ? (dv + 0.5f) : (dv - 0.5f));
        track_fit_trend = (int16)((tr >= 0.0f) ? (tr + 0.5f) : (tr - 0.5f));
    }
    track_fit_curv  = (int16)(c2 * 2000.0f);
    if(track_fit_curv >  TRACK_FIT_CURV_MAX) { track_fit_curv =  TRACK_FIT_CURV_MAX; }
    if(track_fit_curv < -TRACK_FIT_CURV_MAX) { track_fit_curv = -TRACK_FIT_CURV_MAX; }

    track_fit_ok = 1;
    return 1;
}

void track_fit_set_enable (uint8 en) { track_fit_en = (0 == en) ? 0 : 1; track_fit_ok = 0; }
uint8 track_fit_get_enable (void)    { return track_fit_en; }

""" + anchor
t = sub(t, anchor, block, "track.c fit_scan")

# 3) 接进 track_deviation: 采样后立刻拟合并覆盖 dev/trend
anchor = """    if(la_ok &&
       track_sample_mid(near, &near_mid, &near_hw))
    {
        observation_valid = 1;
        track_debug_la_src = la_src;
        dev = far_mid - (TRACK_W / 2);
        trend = far_mid - near_mid;
        if(hw < 1) { hw = 1; }
        norm = dev * 100 / hw;
        if(norm >  100) { norm =  100; }
        if(norm < -100) { norm = -100; }
    }"""
new = """    if(la_ok &&
       track_sample_mid(near, &near_mid, &near_hw))
    {
        observation_valid = 1;
        track_debug_la_src = la_src;
        dev = far_mid - (TRACK_W / 2);
        trend = far_mid - near_mid;
        /* 2026-12-08: 拟合优先. 只用本帧同一批实测行, 不合格(行数/残差)就保持上面的两点法. */
        if(track_fit_scan(la))
        {
            dev   = track_fit_dev;
            trend = track_fit_trend;
        }
        if(hw < 1) { hw = 1; }
        norm = dev * 100 / hw;
        if(norm >  100) { norm =  100; }
        if(norm < -100) { norm = -100; }
    }"""
t = sub(t, anchor, new, "track_deviation use fit")

save(p, t)

# --------------------------------------------------------------- cpu0_main.c
p = "user/cpu0_main.c"
t = load(p)
anchor = """            else if(ch == ',')"""
block = """            else if(ch == '&')                                  // 2026-12-08: 中线拟合开关
            {
                track_fit_set_enable((uint8)(0 == track_fit_get_enable()));
                printf("fit=%u rows=%u rms=%u dev=%d trend=%d curv=%d\\r\\n",
                       (unsigned)track_fit_get_enable(), (unsigned)track_fit_rows,
                       (unsigned)track_fit_rms, (int)track_fit_dev,
                       (int)track_fit_trend, (int)track_fit_curv);
            }
""" + anchor
t = sub(t, anchor, block, "cpu0 key &")
save(p, t)
print("done")
