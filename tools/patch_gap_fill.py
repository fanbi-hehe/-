# -*- coding: utf-8 -*-
"""patch_gap_fill.py -- 空档补线 (十字/黑缝) + 前瞻点滑动兜底.

改三个地方:
  1) track.h   加宏 (TRACK_FILL_GAP_EN 等, TRACK_LA_SLIDE_MAX)
  2) track.c   新增 track_fill_gap_mid(): 两端双边实测锚点 + Hermite 连接
               在 track_fill_open_mid() 之后调用
  3) track.c   track_sample_mid(): 带内找不到就往外滑, 先双边再单边
GBK + CRLF 原样保留.
"""
import io
import sys

H = r'code\track.h'
C = r'code\track.c'


def rd(p):
    with io.open(p, 'r', encoding='gbk', newline='') as f:
        return f.read()


def wr(p, s):
    with io.open(p, 'w', encoding='gbk', newline='') as f:
        f.write(s)


def crlf(s):
    return s.replace('\r\n', '\n').replace('\n', '\r\n')


# ---------------------------------------------------------------- track.h
MACROS = u"""
/* 2026-12-10: 空档补线(十字黑缝 / 断线 / 整段无实测边).
 * 与上面"开口补线"的分工:
 *   开口补线: 该行**还有边**, 只是太宽(整行白/弦长张开) -> 用近端锚点斜率一条直线外推;
 *   空档补线: 该行**根本没有可用边**(edge_valid=0), 例如十字两条白路之间的黑缝、
 *             水渍、反光断线. 这种行现在只能标成 EXTRAPOLATED, 中线不可用,
 *             前瞻点落进去就是 la_src=0 的垃圾 dev.
 * 做法: 取洞下方(近车)与上方(远车)两个**双边实测**锚点, 用 Hermite 插值
 *       (过两端点 + 两端斜率)把中间接起来 —— 就是开源里说的"两点连线补线",
 *       多了两端斜率约束, 弯里不会被抹直.
 * 2026-12-10 实测: 10:51 那 637 帧里, la=59 有 8% 的帧正落在 20 行黑缝里
 *       (y=52..72 整段无实测边, 洞里只剩 6 px 宽的残片), dev 从 -20 直接跳到 -68. */
#define TRACK_FILL_GAP_EN         (1)   /* 1 = 开空档补线, 0 = 完全回到旧行为 */
#define TRACK_FILL_GAP_MIN_ROWS   (2)   /* 洞 >= 这么多行才补(1 行的交给 la 滑动) */
#define TRACK_FILL_GAP_MAX_ROWS   (34)  /* 洞超过这么多行不补: 透视上已经不是同一条路 */
#define TRACK_FILL_GAP_SLOPE_MAX  (3)   /* 锚点斜率限幅(px/行), 与开口补线一致 */
#define TRACK_LA_SLIDE_MAX        (10)  /* 前瞻点带内(+-TRACK_CONTROL_BAND_HALF)找不到时,
                                         * 最多往外滑多少行; 0 = 关掉滑动 */
"""


def patch_h():
    s = rd(H)
    if 'TRACK_FILL_GAP_EN' in s:
        print('track.h: 已有, 跳过')
        return
    anchor = (u'#define TRACK_FILL_OPEN_MIN_ROWS (4)'
              u'            // V5.4.4 白天: 带内张开行 >= 此值才做"开口补线"')
    i = s.find(anchor)
    if i < 0:
        raise SystemExit('track.h 找不到锚点 TRACK_FILL_OPEN_MIN_ROWS')
    j = s.find('\r\n' if '\r\n' in s else '\n', i) + 1
    s = s[:j] + crlf(MACROS.lstrip('\r\n'))[0:] + s[j:]
    wr(H, s)
    print('track.h: 宏已插入')


# ---------------------------------------------------------------- track.c
FUNC = u"""
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     空档补线（两端双边锚点 + Hermite 连接）
// 返回参数     void
// 备注信息     见 track.h 里 TRACK_FILL_GAP_EN 的说明.
//              只在"整行没有任何可用边"的连续行上动手, 上下两端都必须是双边实测锚点,
//              否则不补(交给状态机的 HOLD / LOST 走, 不在观测层编数据).
//-------------------------------------------------------------------------------------------------------------------
static void track_fill_gap_mid (void)
{
#if (TRACK_FILL_GAP_EN > 0)
    int16 y;

    if(0 != track_overexposed)
    {
        return;                                     /* 过曝帧左右两边都是假的, 补出来必错 */
    }

    y = TRACK_ROI_TOP;
    while(y < TRACK_H)
    {
        int16 y_up;
        int16 y_dn;
        int16 len;
        int16 s_dn = 0;
        int16 s_up = 0;
        int16 yy;
        float L;
        float mid_dn;
        float mid_up;
        float d_dn;
        float d_up;

        if(0 != track_edge_valid[y])
        {
            y ++;
            continue;                               /* 有效行, 不是洞 */
        }

        y_up = (int16)(y - 1);                      /* 洞的上锚点(更远那一侧) */
        while((y < TRACK_H) && (0 == track_edge_valid[y]))
        {
            y ++;
        }
        y_dn = y;                                   /* 洞的下锚点(更近那一侧), 可能 == TRACK_H */

        if((y_up < TRACK_ROI_TOP) || (y_dn >= TRACK_H))
        {
            continue;                               /* 洞顶或洞底没有锚点 */
        }
        if((TRACK_MID_BOTH_MEASURED != track_mid_src[y_up]) ||
           (TRACK_MID_BOTH_MEASURED != track_mid_src[y_dn]))
        {
            continue;                               /* 锚点本身是单边/外推, 不可信, 不补 */
        }

        len = (int16)(y_dn - y_up - 1);
        if((len < (int16)TRACK_FILL_GAP_MIN_ROWS) || (len > (int16)TRACK_FILL_GAP_MAX_ROWS))
        {
            continue;
        }

        /* 斜率定义: s = mid[y-1] - mid[y], 即"y 每往远一行, 中线往哪边挪" */
        if((y_dn + 1) < TRACK_H)
        {
            s_dn = (int16)((int16)track_mid_fixed[y_dn] - (int16)track_mid_fixed[y_dn + 1]);
        }
        if((y_up - 1) >= TRACK_ROI_TOP)
        {
            s_up = (int16)((int16)track_mid_fixed[y_up - 1] - (int16)track_mid_fixed[y_up]);
        }
        if(s_dn >  (int16)TRACK_FILL_GAP_SLOPE_MAX) { s_dn =  (int16)TRACK_FILL_GAP_SLOPE_MAX; }
        if(s_dn < -(int16)TRACK_FILL_GAP_SLOPE_MAX) { s_dn = -(int16)TRACK_FILL_GAP_SLOPE_MAX; }
        if(s_up >  (int16)TRACK_FILL_GAP_SLOPE_MAX) { s_up =  (int16)TRACK_FILL_GAP_SLOPE_MAX; }
        if(s_up < -(int16)TRACK_FILL_GAP_SLOPE_MAX) { s_up = -(int16)TRACK_FILL_GAP_SLOPE_MAX; }

        /* Hermite: t 从 0(在 y_dn) 走到 1(在 y_up), 两端都过点且过斜率 */
        L       = (float)(y_dn - y_up);
        mid_dn  = (float)track_mid_fixed[y_dn];
        mid_up  = (float)track_mid_fixed[y_up];
        d_dn    = L * (float)s_dn;
        d_up    = L * (float)s_up;

        for(yy = (int16)(y_up + 1); yy < y_dn; yy ++)
        {
            float t   = ((float)(y_dn - yy)) / L;
            float t2  = t * t;
            float t3  = t2 * t;
            float h00 = 2.0f * t3 - 3.0f * t2 + 1.0f;
            float h10 = t3 - 2.0f * t2 + t;
            float h01 = -2.0f * t3 + 3.0f * t2;
            float h11 = t3 - t2;
            float m   = h00 * mid_dn + h10 * d_dn + h01 * mid_up + h11 * d_up;
            uint8 hw  = track_half_width[yy];
            int16 ml;

            if(m < 0.0f)                 { m = 0.0f; }
            if(m > (float)(TRACK_W - 1)) { m = (float)(TRACK_W - 1); }
            ml = (int16)(m + 0.5f);

            track_mid_fixed[yy] = (uint8)ml;
            track_mid_src[yy]   = TRACK_MID_SINGLE_ESTIMATED;   /* 观察层当可信中线用 */
            track_mid_filled[yy] = 1;                           /* 曲率/宽度模型不采信 */
            track_edge_valid[yy] = 1;

            /* 左右边线一并按模型半宽补上: 否则 track_fill_open_mid() 下一帧会拿
             * 洞里残留的 0 当边界, uint16 相减回绕成"超宽行", 反过来又判成开口. */
            if(ml - (int16)hw < 0)                       { track_left[yy]  = 0; }
            else                                         { track_left[yy]  = (uint8)(ml - (int16)hw); }
            if(ml + (int16)hw > (TRACK_W - 1))           { track_right[yy] = (uint8)(TRACK_W - 1); }
            else                                         { track_right[yy] = (uint8)(ml + (int16)hw); }
            track_left_src[yy]  = TRACK_EDGE_CLIPPED;
            track_right_src[yy] = TRACK_EDGE_CLIPPED;
            track_half_width[yy] = hw;

            track_debug_gap_fill = (uint8)(track_debug_gap_fill + 1U);
        }
    }
#endif
}

"""

CALL = u"""    track_fill_open_mid();                          // V5.4.4 白天: 开口内中线补线
#if (TRACK_FILL_GAP_EN > 0)
    track_debug_gap_fill = 0;
    track_fill_gap_mid();                           // 2026-12-10: 空档(黑缝/断线)补线
#endif
"""

SAMPLE_OLD = u"""    for(d = 0; d <= TRACK_CONTROL_BAND_HALF; d ++)
    {
        int16 y1 = center + d;
        int16 y2 = center - d;

        if((y1 >= TRACK_ROI_TOP) && (y1 < TRACK_H) && track_mid_observed((uint8)y1))
        {
            *mid = track_mid_fixed[y1];
            *half_width = track_half_width[y1];
            track_sample_last_src = track_mid_src[y1];      // V5.4.2 诊断
            return 1;
        }
        if((d > 0) && (y2 >= TRACK_ROI_TOP) && (y2 < TRACK_H) && track_mid_observed((uint8)y2))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];      // V5.4.2 诊断
            return 1;
        }
    }
    return 0;
"""

SAMPLE_NEW = u"""    for(d = 0; d <= TRACK_CONTROL_BAND_HALF; d ++)
    {
        int16 y1 = center + d;
        int16 y2 = center - d;

        if((y1 >= TRACK_ROI_TOP) && (y1 < TRACK_H) && track_mid_observed((uint8)y1))
        {
            *mid = track_mid_fixed[y1];
            *half_width = track_half_width[y1];
            track_sample_last_src = track_mid_src[y1];      // V5.4.2 诊断
            return 1;
        }
        if((d > 0) && (y2 >= TRACK_ROI_TOP) && (y2 < TRACK_H) && track_mid_observed((uint8)y2))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];      // V5.4.2 诊断
            return 1;
        }
    }
#if (TRACK_LA_SLIDE_MAX > 0)
    /* 2026-12-10: 带内找不到就往外滑.
     * 补线覆盖不到的帧(洞比 MAX_ROWS 还长 / 只有单侧锚点 / 洞顶洞底都不可信)靠这条兜底:
     * 宁可拿远一行真实测到的中线, 也不要 la_src=0 时那个"保持上一帧"的假 dev.
     * 两遍: 先只认双边实测, 再退一步认单边估计, 外推行永远不用. */
    for(d = TRACK_CONTROL_BAND_HALF + 1; d <= TRACK_LA_SLIDE_MAX; d ++)
    {
        int16 y1 = center + d;
        int16 y2 = center - d;

        if((y1 < TRACK_H) &&
           (TRACK_MID_BOTH_MEASURED == track_mid_src[y1]))
        {
            *mid = track_mid_fixed[y1];
            *half_width = track_half_width[y1];
            track_sample_last_src = track_mid_src[y1];
            return 1;
        }
        if((y2 >= TRACK_ROI_TOP) &&
           (TRACK_MID_BOTH_MEASURED == track_mid_src[y2]))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];
            return 1;
        }
    }
    for(d = TRACK_CONTROL_BAND_HALF + 1; d <= TRACK_LA_SLIDE_MAX; d ++)
    {
        int16 y1 = center + d;
        int16 y2 = center - d;

        if((y1 < TRACK_H) && (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[y1]))
        {
            *mid = track_mid_fixed[y1];
            *half_width = track_half_width[y1];
            track_sample_last_src = track_mid_src[y1];
            return 1;
        }
        if((y2 >= TRACK_ROI_TOP) && (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[y2]))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];
            return 1;
        }
    }
#endif
    return 0;
"""

DECL = u"""static void track_fill_gap_mid (void);"""


def patch_c():
    s = rd(C)
    if 'track_fill_gap_mid' in s:
        print('track.c: 已有 track_fill_gap_mid, 跳过函数插入')
    else:
        # 1) 函数体插到 track_fill_open_mid 结尾之后 (下一个函数注释之前)
        anchor = u'// 函数简介     单边补线（逐行宽度模型）'
        i = s.find(anchor)
        if i < 0:
            raise SystemExit('track.c 找不到 track_complete 前的注释锚点')
        s = s[:i] + crlf(FUNC.lstrip('\r\n')) + s[i:]
        print('track.c: track_fill_gap_mid 已插入')

    # 2) 调用
    old_call = u'    track_fill_open_mid();                          // V5.4.4 白天: 开口内中线补线'
    if '#if (TRACK_FILL_GAP_EN > 0)' in s:
        print('track.c: 调用已存在, 跳过')
    else:
        if old_call not in s:
            raise SystemExit('track.c 找不到 track_fill_open_mid() 调用行')
        s = s.replace(old_call + '\r\n', crlf(CALL), 1)
        print('track.c: 调用已插入')

    # 3) 滑动兜底
    if 'TRACK_LA_SLIDE_MAX' in s:
        print('track.c: 滑动已存在, 跳过')
    else:
        old = crlf(SAMPLE_OLD)
        if old not in s:
            old = SAMPLE_OLD
        if old not in s:
            raise SystemExit('track.c 找不到 track_sample_mid 原始块')
        s = s.replace(old, crlf(SAMPLE_NEW), 1)
        print('track.c: track_sample_mid 滑动已插入')

    # 4) 诊断变量定义
    if 'track_debug_gap_fill' not in s:
        a = u'uint8  track_debug_w_valid   = 0;'
        i = s.find(a)
        if i < 0:
            raise SystemExit('track.c 找不到 track_debug_w_valid 定义')
        j = s.find('\n', i) + 1
        s = s[:j] + crlf(u'uint8  track_debug_gap_fill  = 0;   /* 2026-12-10: 本帧空档补线补了几行 */\r\n') + s[j:]
        print('track.c: track_debug_gap_fill 定义已插入')
    wr(C, s)


def main():
    patch_h()
    patch_c()
    print('done')


if __name__ == '__main__':
    main()
