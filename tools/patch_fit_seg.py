# -*- coding: utf-8 -*-
"""patch_fit_seg.py -- 拟合升级: 全窗二次(dev/trend) + 近段/远段各二次(S 判定)

为什么: 二次函数的二阶导是常数, 数学上不可能有拐点, 所以单个二次拟合拿 S 弯没办法。
改成在同一帧里做三次拟合:
  全窗 [la-16, la+22]  -> c0/c1/c2 : dev, trend, 全窗曲率
  近段 [la+2,  la+22]  -> kn        : 车马上要进的弯
  远段 [la-16, la-2]   -> kf        : 再往前那个弯
kn 与 kf 同号 = 单弯; 异号(且都够大) = S 弯, 记 track_fit_s。
这样 S 弯能"提前知道要反打", 而不是等 dev 过零点才知道(那已经晚了 0.8 s)。
"""
import io

CR = "\r\n"

NEW = r'''/* 2026-12-08: 一段行的最小二乘二次拟合. u = y - la, 只用真实中线行.
 * 返回 1 = 行数/跨度/残差都合格; *rms10 是残差(px x10). */
static uint8 track_fit_range (int16 la, int16 y0, int16 y1,
                              float *c0, float *c1, float *c2,
                              uint8 *rows, uint8 *rms10,
                              uint8 min_rows, int16 min_span)
{
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f, s4 = 0.0f;
    float t0 = 0.0f, t1 = 0.0f, t2 = 0.0f;
    float det;
    float span_lo = 0.0f, span_hi = 0.0f;
    float acc = 0.0f, rms;
    int16 y;
    uint8 n = 0;

    *c0 = 0.0f; *c1 = 0.0f; *c2 = 0.0f; *rows = 0; *rms10 = 0;
    if(y0 < 0)             { y0 = 0; }
    if(y1 > (TRACK_H - 1)) { y1 = TRACK_H - 1; }
    if(y1 <= y0)           { return 0; }

    for(y = y0; y <= y1; y ++)
    {
        uint8 src = track_mid_src[y];
        float x, uf, u2;

        if((TRACK_MID_BOTH_MEASURED != src) && (TRACK_MID_SINGLE_ESTIMATED != src)) { continue; }
        if(0 == track_edge_valid[y]) { continue; }
        x  = (float)track_mid_fixed[y];
        uf = (float)(y - la);
        u2 = uf * uf;
        s0 += 1.0f; s1 += uf; s2 += u2; s3 += u2 * uf; s4 += u2 * u2;
        t0 += x;    t1 += uf * x; t2 += u2 * x;
        if(0 == n) { span_lo = uf; span_hi = uf; }
        if(uf < span_lo) { span_lo = uf; }
        if(uf > span_hi) { span_hi = uf; }
        n ++;
    }

    *rows = n;
    if(n < min_rows) { return 0; }
    if((span_hi - span_lo) < (float)min_span) { return 0; }

    /* 3x3 正规方程, Cramer 法则 */
    det = s0 * (s2 * s4 - s3 * s3)
        - s1 * (s1 * s4 - s3 * s2)
        + s2 * (s1 * s3 - s2 * s2);
    if((det > -1.0e-3f) && (det < 1.0e-3f)) { return 0; }

    *c0 = (t0 * (s2 * s4 - s3 * s3)
         - s1 * (t1 * s4 - s3 * t2)
         + s2 * (t1 * s3 - s2 * t2)) / det;
    *c1 = (s0 * (t1 * s4 - s3 * t2)
         - t0 * (s1 * s4 - s3 * s2)
         + s2 * (s1 * t2 - t1 * s2)) / det;
    *c2 = (s0 * (s2 * t2 - t1 * s3)
         - s1 * (s1 * t2 - t1 * s2)
         + t0 * (s1 * s3 - s2 * s2)) / det;

    for(y = y0; y <= y1; y ++)
    {
        uint8 src = track_mid_src[y];
        float uf, pred, e;

        if((TRACK_MID_BOTH_MEASURED != src) && (TRACK_MID_SINGLE_ESTIMATED != src)) { continue; }
        if(0 == track_edge_valid[y]) { continue; }
        uf   = (float)(y - la);
        pred = *c0 + *c1 * uf + *c2 * uf * uf;
        e    = (float)track_mid_fixed[y] - pred;
        acc += e * e;
    }
    rms = sqrtf(acc / (float)n) * 10.0f;
    if(rms > 255.0f) { rms = 255.0f; }
    *rms10 = (uint8)(rms + 0.5f);
    return 1;
}

static int16 track_fit_clamp_curv (float c2)
{
    float v = c2 * 2000.0f;

    if(v >  (float)TRACK_FIT_CURV_MAX) { v =  (float)TRACK_FIT_CURV_MAX; }
    if(v < -(float)TRACK_FIT_CURV_MAX) { v = -(float)TRACK_FIT_CURV_MAX; }
    return (int16)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static uint8 track_fit_scan (int16 la)
{
    float c0, c1, c2;
    float sn0, sn1, sn2, sf0, sf1, sf2;
    uint8 nfull, rfull, nn, rn, nf, rf;
    int16 kn, kf;
    int16 y0 = (int16)(la - TRACK_FIT_UP);
    int16 y1 = (int16)(la + TRACK_FIT_DOWN);

    track_fit_ok   = 0;
    track_fit_s    = 0;
    track_fit_rows = 0;
    track_fit_rms  = 0;
    track_fit_curv_near = 0;
    track_fit_curv_far  = 0;
    if(0 == track_fit_en) { return 0; }

    if(!track_fit_range(la, y0, y1, &c0, &c1, &c2, &nfull, &rfull,
                        TRACK_FIT_MIN_ROWS, TRACK_FIT_MIN_SPAN))
    {
        track_fit_rows = nfull;
        track_fit_rms  = rfull;
        return 0;
    }
    track_fit_rows = nfull;
    track_fit_rms  = rfull;
    if(rfull > TRACK_FIT_RMS_MAX) { return 0; }

    {
        float dv = c0 - (float)(TRACK_W / 2);
        float sp = (float)TRACK_FIT_TREND_SPAN;
        float tr = -(c1 * sp + c2 * sp * sp);      /* 与旧 trend 同号: x(la) - x(la+SPAN) */

        track_fit_dev   = (int16)((dv >= 0.0f) ? (dv + 0.5f) : (dv - 0.5f));
        track_fit_trend = (int16)((tr >= 0.0f) ? (tr + 0.5f) : (tr - 0.5f));
    }
    track_fit_curv = track_fit_clamp_curv(c2);

    /* 2026-12-08: 两段各二次 —— 近段(马上要进) 与 远段(再往前), 符号相反就是 S 弯.
     * 一个二次拟合的二阶导是常数, 永远表达不出拐点, 所以 S 只能这么看. */
    if(track_fit_range(la, (int16)(la + 2), y1, &sn0, &sn1, &sn2, &nn, &rn,
                       TRACK_FIT_SEG_MIN_ROWS, TRACK_FIT_SEG_MIN_SPAN) &&
       track_fit_range(la, y0, (int16)(la - 2), &sf0, &sf1, &sf2, &nf, &rf,
                       TRACK_FIT_SEG_MIN_ROWS, TRACK_FIT_SEG_MIN_SPAN))
    {
        kn = track_fit_clamp_curv(sn2);
        kf = track_fit_clamp_curv(sf2);
        track_fit_curv_near = kn;
        track_fit_curv_far  = kf;
        if(((kn > 0) && (kf < 0)) || ((kn < 0) && (kf > 0)))
        {
            int16 an = (int16)((kn >= 0) ? kn : -kn);
            int16 af = (int16)((kf >= 0) ? kf : -kf);

            if((an >= TRACK_FIT_S_MIN) && (af >= TRACK_FIT_S_MIN)) { track_fit_s = 1; }
        }
    }

    track_fit_ok = 1;
    return 1;
}

'''

p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
a = t.find("static uint8 track_fit_scan (int16 la)")
b = t.find("void track_fit_set_enable (uint8 en)")
assert a > 0 and b > a, (a, b)
old = t[a:b]
t = t[:a] + NEW.replace("\n", CR) + t[b:]
io.open(p, "w", encoding="gbk", newline="").write(t)
print("[ok] track_fit_scan 重构 + 两段拟合 (替换 %d 字符)" % len(old))

# ------------------------------------------------------------------ track.h
p = "code/track.h"
h = io.open(p, encoding="gbk", newline="").read()
add = """#define TRACK_FIT_SEG_MIN_ROWS  (7U)     // 近/远分段各自的最少行数
#define TRACK_FIT_SEG_MIN_SPAN  (6)      // 分段最少跨度(行)
#define TRACK_FIT_S_MIN         (25)     // S 判定: 两段曲率都 >= 这个数才算"真有拐点"(x1000)
"""
glob = """extern int16  track_fit_curv_near;               // 近段(la+2..la+22)曲率 x1000
extern int16  track_fit_curv_far;                // 远段(la-16..la-2)曲率 x1000
extern uint8  track_fit_s;                       // 1 = 两段曲率反号(S 弯/拐点)
"""
anchor = "#define TRACK_FIT_TREND_SPAN    (30)     // trend 的跨行数, 与旧 near = la+30 对齐"
assert h.count(anchor.replace("\n", CR)) == 1
h = h.replace(anchor.replace("\n", CR), anchor.replace("\n", CR) + CR + add.replace("\n", CR))
anchor2 = "extern uint8  track_fit_ok;                     // 1 = 本帧拟合可用"
assert h.count(anchor2.replace("\n", CR)) == 1
h = h.replace(anchor2.replace("\n", CR), anchor2.replace("\n", CR) + CR + glob.replace("\n", CR))
io.open(p, "w", encoding="gbk", newline="").write(h)
print("[ok] track.h 宏与变量")

# ------------------------------------------------------------------ track.c 定义
p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
anchor = "uint8  track_fit_ok    = 0;"
assert t.count(anchor.replace("\n", CR)) == 1
t = t.replace(anchor.replace("\n", CR),
              anchor.replace("\n", CR) + CR +
              "int16  track_fit_curv_near = 0;".replace("\n", CR) + CR +
              "int16  track_fit_curv_far  = 0;".replace("\n", CR) + CR +
              "uint8  track_fit_s         = 0;".replace("\n", CR))
io.open(p, "w", encoding="gbk", newline="").write(t)
print("[ok] track.c 变量定义")

# --------------------------------------------------------------- cpu0_main.c
p = "user/cpu0_main.c"
c = io.open(p, encoding="gbk", newline="").read()
old = """                printf("fit=%u rows=%u rms=%u dev=%d trend=%d curv=%d\\r\\n",
                       (unsigned)track_fit_get_enable(), (unsigned)track_fit_rows,
                       (unsigned)track_fit_rms, (int)track_fit_dev,
                       (int)track_fit_trend, (int)track_fit_curv);"""
new = """                printf("fit=%u rows=%u rms=%u dev=%d trend=%d curv=%d\\r\\n",
                       (unsigned)track_fit_get_enable(), (unsigned)track_fit_rows,
                       (unsigned)track_fit_rms, (int)track_fit_dev,
                       (int)track_fit_trend, (int)track_fit_curv);
                printf("seg near=%d far=%d S=%u (符号相反=拐点/S 弯)\\r\\n",
                       (int)track_fit_curv_near, (int)track_fit_curv_far,
                       (unsigned)track_fit_s);"""
old = old.replace("\n", CR)
new = new.replace("\n", CR)
if new in c:
    print("[skip] cpu0 print")
else:
    assert c.count(old) == 1, c.count(old)
    c = c.replace(old, new)
    io.open(p, "w", encoding="gbk", newline="").write(c)
    print("[ok] cpu0 打印 near/far/S")
print("done")
