/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 左右边线 -> 中线 -> 偏差 / 元素标志）
* 算法说明          见 track.h 头部注释与 视觉处理与赛道识别说明.md
********************************************************************************************************************/

#include "code/track.h"
#include <string.h>

//====================================================处理结果========================================================
uint8 track_threshold          = 0;
uint8 track_bin_pct[5]         = {0, 0, 0, 0, 0};
uint8 track_thr_manual         = TRACK_THR_MANUAL;
uint8 track_left   [TRACK_H];
uint8 track_right  [TRACK_H];
uint8 track_mid    [TRACK_H];
uint8 track_mid_fixed[TRACK_H];
uint8 track_half_width[TRACK_H];
uint8 track_edge_valid[TRACK_H];
uint8 track_left_src[TRACK_H];
uint8 track_right_src[TRACK_H];
uint8 track_mid_src[TRACK_H];
uint8 track_mid_uniform[TRACK_UNIFORM_NUM];
int16 track_dev                = 0;
int16 track_dev_norm           = 0;
int16 track_trend              = 0;
uint8 track_lost_flag          = 0;
uint8 track_narrow_flag        = 0;
uint8 track_overexposed        = 0;
int8  track_obstacle_side       = 0;
uint8 track_mean               = 0;
uint8 track_dark_pct           = 0;
uint8 track_lookahead_row      = TRACK_LOOKAHEAD_ROW;
uint8 track_whiteout_rows       = 0;
uint8 track_whiteout_run_max    = 0;
uint8 track_measured_rows       = 0;
uint8 track_control_valid       = 0;
uint8 track_path_state          = TRACK_PATH_LOST;
uint8 track_path_confidence     = 0;
uint32 track_path_hold_ms       = 0;
uint32 track_frame_stamp_ms     = 0;
int8  track_whiteout_follow_side = 0;
uint8 track_whiteout_follow_rows = 0;
uint32 track_whiteout_follow_ms = 0;

extern volatile uint32 system_tick_ms;
static uint8 track_has_valid_path = 0;
static uint32 track_last_valid_ms = 0;          // last real normal observation
static uint32 track_last_evidence_ms = 0;        // real observation or fresh single-edge evidence
static uint32 track_whiteout_follow_since_ms = 0;
static uint32 track_recovery_since_ms = 0;
static int16 track_last_good_dev = 0;
static int16 track_last_good_norm = 0;
static int16 track_last_good_trend = 0;
static int16 track_last_good_half_width = TRACK_W / 2;
static uint8 track_hold_confidence = 0;
uint8 track_far_rows = 0;
uint8 track_near_rows = 0;

// V5.4.2: 帧间限幅 / WFOL 趋势衰减 / 诊断量
uint16 track_debug_w_est   = 0;                 // V5.4.4: 前瞻行期望宽度, 可超过画面宽(最大 480)
uint8 track_debug_la_src  = 0;
int16 track_dev_raw       = 0;              // V5.4.2: 限幅前的原始偏差(日志用)
static uint8 track_sample_last_src = 0;
static int16 track_dev_lim         = 0;
static uint8 track_dev_lim_valid   = 0;
static int16 track_wfol_trend_hold = 0;

// V5.4.3: 宽度模型 w(y) = a*(y - v_vp)
uint16 track_debug_w_a_milli = TRACK_W_A_DEFAULT;
uint8  track_debug_w_fit     = 0;
uint8  track_debug_w_valid   = 0;                   // V5.4.4: 本帧的 a 是否已被实帧确认(1=已确认)
static uint16 track_w_a_milli = TRACK_W_A_DEFAULT;  // a*1000, 赛道上近似常量
static uint8  track_w_a_valid = 0;                  // 1 = 已由实帧拟合确定
static uint16 track_w_a_pending = 0;                // 首次确定期间的一致值
static uint8  track_w_a_hits = 0;                   // 已累计的"互相一致的有效观测"次数(不要求相邻帧)
static uint16 track_w_ratio[TRACK_H];               // 逐行的 a 独立估计(中位数用)

// V5.4.4: 开口(几何失效)观测. 只算量, 不判决, 判决在 element.c
uint8 track_open_rows  = 0;
uint8 track_open_near  = 0;
uint8 track_open_run   = 0;
uint8 track_open_pct   = 0;
uint8 track_open_white = 0;
int8  track_open_side  = 0;

//====================================================内部缓存========================================================
static uint16 track_hist[256];
static uint8  track_run_st[TRACK_MAX_RUNS];
static uint8  track_run_en[TRACK_MAX_RUNS];

static void track_geometry_scan (uint16 a_milli);   // V5.4.4: 开口扫描(要看本帧边线, 提前声明)

static uint8 track_row_white_pct (const uint8 *row, uint8 thr)
{
    uint8 x;
    uint16 white = 0;

    for(x = 0; x < TRACK_W; x ++)
    {
        if(row[x] >= thr)
        {
            white ++;
        }
    }
    return (uint8)((white * 100U) / TRACK_W);
}

static uint8 track_mid_observed (uint8 y)
{
    return (uint8)(track_edge_valid[y] &&
                   ((TRACK_MID_BOTH_MEASURED == track_mid_src[y]) ||
                    (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[y])));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     大津法（Otsu）自动阈值
// 返回参数     void
// 备注信息     只统计 ROI 内的灰度直方图, 结果限幅在 [50, 200], 防止全白/全黑时阈值跑到极端;
//              顺带算出 ROI 平均灰度与暗像素占比, 用于过曝判断
//-------------------------------------------------------------------------------------------------------------------
static void track_otsu (void)
{
    uint16 x, y, t;
    uint32 total = 0;
    uint32 dark  = 0;
    float  sum = 0.0f, sum_b = 0.0f, w_b = 0.0f, w_f = 0.0f;
    float  m_b, m_f, between, best = -1.0f;
    uint8  best_thr = 100;
    const uint8 *img = (const uint8 *)mt9v03x_image;

    for(t = 0; t < 256; t ++)
    {
        track_hist[t] = 0;
    }
    for(y = TRACK_ROI_TOP; y < TRACK_H; y ++)
    {
        for(x = 0; x < TRACK_W; x ++)
        {
            track_hist[img[y * TRACK_W + x]] ++;
        }
    }
    for(t = 0; t < 256; t ++)
    {
        total += track_hist[t];
        sum   += (float)t * (float)track_hist[t];
        if(t < TRACK_DARK_LEVEL)
        {
            dark += track_hist[t];
        }
    }

    if(total > 0)
    {
        uint16 t2;
        uint32 b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0;

        track_mean     = (uint8)((sum / (float)total) + 0.5f);
        track_dark_pct = (uint8)((dark * 100) / total);

        for(t2 = 0; t2 < 256; t2 ++)
        {
            if(t2 < 100)       { b0 += track_hist[t2]; }
            else if(t2 < 150)  { b1 += track_hist[t2]; }
            else if(t2 < 190)  { b2 += track_hist[t2]; }
            else if(t2 < 215)  { b3 += track_hist[t2]; }
            else               { b4 += track_hist[t2]; }
        }
        track_bin_pct[0] = (uint8)((b0 * 100) / total);
        track_bin_pct[1] = (uint8)((b1 * 100) / total);
        track_bin_pct[2] = (uint8)((b2 * 100) / total);
        track_bin_pct[3] = (uint8)((b3 * 100) / total);
        track_bin_pct[4] = (uint8)((b4 * 100) / total);
    }
    else
    {
        track_mean     = 0;
        track_dark_pct = 0;
    }

    // 遍历 255 个候选分割点, 取"类间方差"最大的那个
    for(t = 0; t < 256; t ++)
    {
        w_b += (float)track_hist[t];
        if(w_b <= 0.0f)
        {
            continue;
        }
        w_f = (float)total - w_b;
        if(w_f <= 0.0f)
        {
            break;
        }
        sum_b  += (float)t * (float)track_hist[t];
        m_b     = sum_b / w_b;
        m_f     = (sum - sum_b) / w_f;
        between = w_b * w_f * (m_b - m_f) * (m_b - m_f);
        if(between > best)
        {
            best     = between;
            best_thr = (uint8)t;
        }
    }

    if(best_thr < TRACK_THR_MIN) { best_thr = TRACK_THR_MIN; }
    if(best_thr > TRACK_THR_MAX) { best_thr = TRACK_THR_MAX; }
    track_threshold = best_thr;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把一行切成若干"白段"
// 参数说明     row             行首地址
// 参数说明     thr             二值化阈值
// 返回参数     uint8           白段数量
// 备注信息     结果放在 track_run_st[] / track_run_en[], 最多 TRACK_MAX_RUNS 段
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_row_runs (const uint8 *row, uint8 thr)
{
    uint8 x = 0;
    uint8 n = 0;

    while(x < TRACK_W)
    {
        while((x < TRACK_W) && (row[x] < thr))      { x ++; }
        if(x >= TRACK_W)                            { break; }
        track_run_st[n] = x;
        while((x < TRACK_W) && (row[x] >= thr))     { x ++; }
        track_run_en[n] = x - 1;
        n ++;
        if(n >= TRACK_MAX_RUNS)                     { break; }
    }
    return n;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     由近及远逐行跟踪左右边线
// 返回参数     void
// 备注信息     底行先取"包含图像中心"的白段, 之后每行取与上一行重叠最多的白段;
//              重叠太少判为断线, 用最近一段的边线斜率外推, 并把该行标成 valid = 0。
//              远处的杂物/地板即使被误判成白色, 也会因为"和下一行不连续"被挡在跟踪链外面。
//-------------------------------------------------------------------------------------------------------------------
static void track_edges (void)
{
    int16  y;
    uint8  i;
    uint8  pick = 0;
    uint8  found = 0;
    uint8  have_prev = 0;
    uint8  prev_l = 0;
    uint8  prev_r = TRACK_W - 1;
    int16  prev_mid = TRACK_W / 2;
    int16  last_y = 0;
    int16  slope_l = 0;
    int16  slope_r = 0;
    uint8  thr = track_threshold;
    const uint8 *img = (const uint8 *)mt9v03x_image;

    for(y = 0; y < TRACK_H; y ++)
    {
        track_edge_valid[y]  = 0;
        track_left_src[y]    = TRACK_EDGE_INVALID;
        track_right_src[y]   = TRACK_EDGE_INVALID;
        track_mid_src[y]     = TRACK_MID_INVALID;
        track_left[y]        = 0;
        track_right[y]       = TRACK_W - 1;
        track_mid[y]         = TRACK_W / 2;
        track_mid_fixed[y]   = TRACK_W / 2;
        track_half_width[y]  = TRACK_W / 2;
    }

    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        const uint8 *row = img + y * TRACK_W;
        uint8 run_n = track_row_runs(row, thr);

        found = 0;
        if(run_n > 0)
        {
            if(0 == have_prev)
            {
                // 底行: 优先取包含图像中心的白段, 没有就取最宽的一段
                for(i = 0; i < run_n; i ++)
                {
                    if((track_run_st[i] <= (TRACK_W / 2)) && (track_run_en[i] >= (TRACK_W / 2)))
                    {
                        pick  = i;
                        found = 1;
                        break;
                    }
                }
                if(0 == found)
                {
                    uint8 widest = 0;
                    for(i = 0; i < run_n; i ++)
                    {
                        if((track_run_en[i] - track_run_st[i]) >= widest)
                        {
                            widest = track_run_en[i] - track_run_st[i];
                            pick   = i;
                            found  = 1;
                        }
                    }
                }
            }
            else
            {
                int16 best_ov = -1000;

                // 先看有没有白段"包含上一行的中点"。
                // 低机位时一整行全是白色, 相邻两块白区的重叠量分不出高下,
                // 这时只能靠中线的连续性来选; 否则中线会跳到旁边那块白区上,
                // 屏幕上看到的就是"规划线突然漂移"。
                for(i = 0; i < run_n; i ++)
                {
                    if(((int16)track_run_st[i] <= prev_mid) && ((int16)track_run_en[i] >= prev_mid))
                    {
                        pick  = i;
                        found = 1;
                        break;
                    }
                }

                if(0 == found)
                {
                    // 没有包含中点的白段, 再退回"重叠最多"
                    for(i = 0; i < run_n; i ++)
                    {
                        int16 a  = (int16)track_run_st[i];
                        int16 b  = (int16)track_run_en[i];
                        int16 ov = ((b < (int16)prev_r) ? b : (int16)prev_r)
                                 - ((a > (int16)prev_l) ? a : (int16)prev_l);
                        if(ov > best_ov)
                        {
                            best_ov = ov;
                            pick    = i;
                        }
                    }
                    if(best_ov >= -(int16)TRACK_BREAK_TOL)
                    {
                        found = 1;
                    }
                }
            }
        }

        if(found)
        {
            uint8 l = track_run_st[pick];
            uint8 r = track_run_en[pick];
            uint8 whiteout_row = 0;

            // Full-width coordinates are only a candidate. Verify actual row pixels too.
            if((l <= 1) && (r >= (TRACK_W - 2)) &&
               (track_row_white_pct(row, thr) >= TRACK_WHITEOUT_ROW_PCT))
            {
                found = 0;
                whiteout_row = 1;
            }

            if(found)
            {
                uint8 left_clipped = (uint8)(l <= 1);
                uint8 right_clipped = (uint8)(r >= (TRACK_W - 2));

                if((0 == have_prev) || (last_y <= y))
                {
                    slope_l = 0;
                    slope_r = 0;
                }
                else
                {
                    int16 dy = (int16)(last_y - y);
                    int16 dl = ((int16)l - (int16)prev_l) / dy;
                    int16 dr = (int16)r - (int16)prev_r;
                    dr = dr / dy;

                    if(dl >  TRACK_SLOPE_LIMIT) { dl =  TRACK_SLOPE_LIMIT; }
                    if(dl < -TRACK_SLOPE_LIMIT) { dl = -TRACK_SLOPE_LIMIT; }
                    if(dr >  TRACK_SLOPE_LIMIT) { dr =  TRACK_SLOPE_LIMIT; }
                    if(dr < -TRACK_SLOPE_LIMIT) { dr = -TRACK_SLOPE_LIMIT; }
                    slope_l = dl;
                    slope_r = dr;
                }

                prev_l    = l;
                prev_r    = r;
                prev_mid  = (int16)(((uint16)l + r) >> 1);
                last_y    = y;
                have_prev = 1;

                track_left[y]       = prev_l;
                track_right[y]      = prev_r;
                track_mid[y]        = (uint8)(((uint16)prev_l + prev_r) >> 1);
                track_left_src[y]   = left_clipped ? TRACK_EDGE_CLIPPED : TRACK_EDGE_MEASURED;
                track_right_src[y]  = right_clipped ? TRACK_EDGE_CLIPPED : TRACK_EDGE_MEASURED;
                track_mid_src[y]    = (left_clipped || right_clipped) ?
                                      TRACK_MID_SINGLE_ESTIMATED : TRACK_MID_BOTH_MEASURED;
                track_edge_valid[y] = 1;
            }
            else
            {
                // Whiteout and ordinary break share display continuation, not measurement validity.
                if(0 == have_prev)
                {
                    track_left[y]      = 0;
                    track_right[y]     = TRACK_W - 1;
                    track_mid[y]       = TRACK_W / 2;
                    track_mid_src[y]   = whiteout_row ? TRACK_MID_WHITEOUT : TRACK_MID_INVALID;
                    track_left_src[y]  = TRACK_EDGE_INVALID;
                    track_right_src[y] = TRACK_EDGE_INVALID;
                    continue;
                }

                {
                    int16 dy = (int16)(last_y - y);
                    int16 el = (int16)prev_l + slope_l * dy;
                    int16 er = (int16)prev_r + slope_r * dy;

                    if(el < 0)                { el = 0; }
                    if(el > (TRACK_W - 2))    { el = TRACK_W - 2; }
                    if(er < 1)                { er = 1; }
                    if(er > (TRACK_W - 1))    { er = TRACK_W - 1; }
                    if(el >= er)
                    {
                        el = prev_l;
                        er = prev_r;
                    }
                    track_left[y]      = (uint8)el;
                    track_right[y]     = (uint8)er;
                    track_mid[y]       = (uint8)(((uint16)el + er) >> 1);
                    track_left_src[y]  = TRACK_EDGE_EXTRAPOLATED;
                    track_right_src[y] = TRACK_EDGE_EXTRAPOLATED;
                    track_mid_src[y]   = whiteout_row ? TRACK_MID_WHITEOUT : TRACK_MID_EXTRAPOLATED;
                    track_edge_valid[y] = 0;
                    prev_mid           = track_mid[y];
                }
            }
        }
        else
        {
            if(0 == have_prev)
            {
                track_left[y]      = 0;
                track_right[y]     = TRACK_W - 1;
                track_mid[y]       = TRACK_W / 2;
                track_mid_src[y]   = TRACK_MID_INVALID;
                track_left_src[y]  = TRACK_EDGE_INVALID;
                track_right_src[y] = TRACK_EDGE_INVALID;
                continue;
            }

            {
                int16 dy = (int16)(last_y - y);
                int16 el = (int16)prev_l + slope_l * dy;
                int16 er = (int16)prev_r + slope_r * dy;

                if(el < 0)                { el = 0; }
                if(el > (TRACK_W - 2))    { el = TRACK_W - 2; }
                if(er < 1)                { er = 1; }
                if(er > (TRACK_W - 1))    { er = TRACK_W - 1; }
                if(el >= er)
                {
                    el = prev_l;
                    er = prev_r;
                }
                track_left[y]      = (uint8)el;
                track_right[y]     = (uint8)er;
                track_mid[y]       = (uint8)(((uint16)el + er) >> 1);
                track_left_src[y]  = TRACK_EDGE_EXTRAPOLATED;
                track_right_src[y] = TRACK_EDGE_EXTRAPOLATED;
                track_mid_src[y]   = TRACK_MID_EXTRAPOLATED;
                track_edge_valid[y] = 0;
                prev_mid           = track_mid[y];
            }
        }
    }
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     宽度模型 w(y)=a*(y-v_vp) 的参数 a 估计
// 返回参数     void
// 备注信息     只用"双边都实测且未贴边"的行。每行给出一个独立的 a 估计 w/(y-v_vp), 取中位数抗离群;
//              再用残差合格行占比当质量闸门: 闸门不过说明这一帧的白区不是一条定宽赛道
//              (十字开口/标定靶/局部反光), 此时不更新 a, 保持上一帧的值。
//              想改 v_vp 只需改 TRACK_W_VVP 宏; 想重标 a 只需清 track_w_a_valid。
//-------------------------------------------------------------------------------------------------------------------
static void track_width_model (void)
{
    uint8  n = 0;
    uint8  i, j, good = 0;
    uint8  w;
    uint16 a_fit;
    int16  y, span;

    // V5.4.4: 先用当前 a 把本帧的开口量算出来, 下面的"开口帧不学 a"才用得上同一帧的结果
    track_geometry_scan(track_w_a_milli);

    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        if(TRACK_MID_BOTH_MEASURED != track_mid_src[y])             { continue; }
        if((TRACK_EDGE_MEASURED != track_left_src[y]) ||
           (TRACK_EDGE_MEASURED != track_right_src[y]))             { continue; }

        w    = (uint8)(track_right[y] - track_left[y]);
        span = (int16)(y - (int16)TRACK_W_VVP);

        if((w < TRACK_W_ROW_MIN) || (w > (TRACK_W - 2)))            { continue; }
        if(span < TRACK_W_SPAN_MIN)                                 { continue; }

        track_w_ratio[n] = (uint16)(((uint32)w * 1000U) / (uint16)span);
        n ++;
        if(n >= TRACK_H) { break; }
    }

    track_debug_w_fit = 0;

    if(n < TRACK_W_FIT_MIN_ROWS)
    {
        return;                                                     // 数据不足, 保持上一帧的 a
    }

    // 中位数: 插入排序, n<=120, 每帧一次, 代价可忽略
    for(i = 1; i < n; i ++)
    {
        uint16 key = track_w_ratio[i];

        j = i;
        while((j > 0) && (track_w_ratio[j - 1] > key))
        {
            track_w_ratio[j] = track_w_ratio[j - 1];
            j --;
        }
        track_w_ratio[j] = key;
    }
    a_fit = track_w_ratio[n >> 1];

    // 质量闸门: 残差落在 ±12.5%(且不少于 ±4 px) 内的行占比
    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        uint16 w_model, tol, d;

        if(TRACK_MID_BOTH_MEASURED != track_mid_src[y])             { continue; }
        if((TRACK_EDGE_MEASURED != track_left_src[y]) ||
           (TRACK_EDGE_MEASURED != track_right_src[y]))             { continue; }

        w    = (uint8)(track_right[y] - track_left[y]);
        span = (int16)(y - (int16)TRACK_W_VVP);
        if((w < TRACK_W_ROW_MIN) || (w > (TRACK_W - 2)))            { continue; }
        if(span < TRACK_W_SPAN_MIN)                                 { continue; }

        w_model = (uint16)(((uint32)a_fit * (uint16)span) / 1000U);
        tol     = (uint16)(w >> 3);
        if(tol < 4U) { tol = 4U; }
        d = (w > w_model) ? (uint16)(w - w_model) : (uint16)(w_model - w);
        if(d <= tol) { good ++; }
    }

    if(good > 0)
    {
        track_debug_w_fit = (uint8)(((uint16)good * 100U) / (uint16)n);
    }
    if(track_debug_w_fit < TRACK_W_FIT_MIN_PCT)
    {
        return;                                                     // 几何不像定宽赛道, 不更新
    }

    // V5.4.4: 上一帧是开口(十字/环岛/白纸特写)时不学 a, 但 w_fit 照常记录。
    // 这类帧的"整帧变宽"会被中位数拟合成"a 变大了"(实测十字 6 帧给出 1729~2029), ±12.5% 的闸门拦不住;
    // 一旦学进去, 出了元素所有行的半宽都偏大, 中线整体偏。留着 w_fit 是为了日志还能看出几何已失效。
    if(track_open_rows >= TRACK_W_SKIP_OPEN_ROWS)
    {
        return;
    }

    if(track_w_a_valid)
    {
        if((a_fit < (uint16)(((uint32)track_w_a_milli * TRACK_W_A_RATCHET_LO) / 100U)) ||
           (a_fit > (uint16)(((uint32)track_w_a_milli * TRACK_W_A_RATCHET_HI) / 100U)))
        {
            return;                                                 // 相对当前值跳太多, 当离群
        }
        track_w_a_milli = (uint16)(((uint32)track_w_a_milli * (TRACK_W_A_LP_DEN - 1U) + a_fit) /
                                   TRACK_W_A_LP_DEN);
    }
    else if((a_fit >= TRACK_W_A_ABS_MIN) && (a_fit <= TRACK_W_A_ABS_MAX))
    {
        // 首次确定: 要求 TRACK_W_A_CONFIRM(3) 次互相一致(±15%)的**有效观测**, 单帧观测不当真理。
        // 注意"有效"两个字: 有效行不足/拟合不合格/开口帧/棘轮拒绝都会直接 return, 这时的命中计数
        // 不清零 —— 也就是不要求这 3 次相邻。a 是安装常量(换车/换杆高才变), 允许中间隔几帧更抗单帧噪声;
        // 若要求严格相邻, 一次坏帧就要从头数, 首次标定反而更慢。
        // 通过后直写, 不做低通; 电源重启会把 a 复位成默认值, 需要重标时就用断电。
        if((track_w_a_hits > 0) &&
           (a_fit >= (uint16)(((uint32)track_w_a_pending * 85U) / 100U)) &&
           (a_fit <= (uint16)(((uint32)track_w_a_pending * 115U) / 100U)))
        {
            track_w_a_hits ++;
            track_w_a_pending = (uint16)(((uint32)track_w_a_pending * 3U + a_fit) / 4U);
        }
        else
        {
            track_w_a_pending = a_fit;
            track_w_a_hits    = 1;
        }

        if(track_w_a_hits >= TRACK_W_A_CONFIRM)
        {
            track_w_a_milli = track_w_a_pending;
            track_w_a_valid = 1;
            track_w_a_hits  = 0;
        }
    }
    else
    {
        track_w_a_hits = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     单边补线（逐行宽度模型）
// 返回参数     void
// 备注信息     v5.4.2 用一个全局 w_est 铺满 120 行; v5.4.3 改成每行自己的期望宽度 w(y)。
//              补线公式不变(实测边 ± 该行半宽), 变的只是"该行半宽"从哪来。
//-------------------------------------------------------------------------------------------------------------------
static void track_complete (void)
{
    int16 y;
    int16 span;
    uint16 w_row;

    track_width_model();
    track_debug_w_a_milli = track_w_a_milli;
    track_debug_w_valid   = track_w_a_valid;

    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        uint8 l = track_left[y];
        uint8 r = track_right[y];

        span = (int16)(y - (int16)TRACK_W_VVP);
        if(span < TRACK_W_SPAN_MIN) { span = TRACK_W_SPAN_MIN; }

        // V5.4.4: 模型宽是"整条路面在图像平面上的投影长度", 不是"画面里能看到的像素数",
        // 所以不能用 TRACK_W-2 当上限 —— 近处行本来就该超过画面宽(y=95 时约 213 px, y=119 时约 253 px),
        // 压到 186 会让半宽少 13~33 px, 单边补线把中线往实测边拉。
        // 原先写成 uint8 还有个更硬的问题: a=1800 时 y=119 处 268 会回绕成 12, 半宽变成 6。
        // 现在用 uint16 算, 上限只作为"存进 uint8 数组"的守卫, 不是物理约束。
        w_row = (uint16)(((uint32)track_w_a_milli * (uint16)span) / 1000U);
        if(w_row < TRACK_W_MIN_PX)   { w_row = TRACK_W_MIN_PX; }
        if(w_row > TRACK_W_MODEL_MAX) { w_row = TRACK_W_MODEL_MAX; }
        track_half_width[y] = (uint8)(w_row >> 1);

        // Unknown full-white rows keep only the display continuation. They never become centered measurements.
        if((TRACK_MID_WHITEOUT == track_mid_src[y]) ||
           (TRACK_MID_EXTRAPOLATED == track_mid_src[y]))
        {
            track_mid_fixed[y] = track_mid[y];
        }
        else if((TRACK_EDGE_CLIPPED == track_left_src[y]) &&
                (TRACK_EDGE_MEASURED == track_right_src[y]))
        {
            int16 m = (int16)r - (int16)track_half_width[y];
            track_mid_fixed[y] = (uint8)((m < 0) ? 0 : m);
            track_mid_src[y] = TRACK_MID_SINGLE_ESTIMATED;
        }
        else if((TRACK_EDGE_CLIPPED == track_right_src[y]) &&
                (TRACK_EDGE_MEASURED == track_left_src[y]))
        {
            int16 m = (int16)l + (int16)track_half_width[y];
            track_mid_fixed[y] = (uint8)((m > (TRACK_W - 1)) ? (TRACK_W - 1) : m);
            track_mid_src[y] = TRACK_MID_SINGLE_ESTIMATED;
        }
        else
        {
            track_mid_fixed[y] = track_mid[y];
        }
    }

    // 日志兼容: w_est 列改为"前瞻行的期望宽度"
    {
        int16 la = (int16)track_lookahead_row;

        if(la < TRACK_ROI_TOP) { la = TRACK_ROI_TOP; }
        if(la > (TRACK_H - 1)) { la = TRACK_H - 1; }
        track_debug_w_est = (uint16)((uint16)track_half_width[la] * 2U);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     开口(几何失效)扫描
// 返回参数     void
// 参数说明     a_milli         本次计算用的 a*1000
// 备注信息     逐行只问一个问题: 实测宽度是不是明显超过模型宽度, 或者整行已经全白?
//              超过就是"这一行张开". 贴边行的跨度只是真实宽度的下界(另一边被画面切掉),
//              所以贴边行一样按张开算 —— 下界都已经超了, 真实只会更宽。
//              逐行的结果汇总成六个帧级量, 供 element.c 做时间维判决。
//              这里刻意不做任何"是不是十字/环岛"的判断: 单帧几何分不出两者,
//              能分的是"开了多久、朝哪边开", 那是 element.c 的事。
//
//              a 由参数传入而不是读 track_half_width[], 是为了能在 track_width_model()
//              更新 a 之前就先把本帧的开口量算出来 —— 否则"用开口量闸住 a"就变成用
//              上一帧的开口量闸这一帧(差一帧)。
//-------------------------------------------------------------------------------------------------------------------
static void track_geometry_scan (uint16 a_milli)
{
    int16 y;
    uint8 rows = 0;
    uint8 near = 0;
    uint8 run = 0;
    uint8 run_max = 0;
    uint8 white = 0;
    uint8 pct_max = 0;
    int16 side = 0;

    for(y = TRACK_OPEN_ROW_HI; y >= TRACK_OPEN_ROW_LO; y --)
    {
        int16  span_a = (int16)(y - (int16)TRACK_W_VVP);
        uint16 w_model;
        uint8 is_open = 0;
        uint8 pct = 0;
        uint8 l_clip;
        uint8 r_clip;

        if(span_a < TRACK_W_SPAN_MIN) { span_a = TRACK_W_SPAN_MIN; }
        w_model = (uint16)(((uint32)a_milli * (uint16)span_a) / 1000U);

        if(TRACK_MID_WHITEOUT == track_mid_src[y])
        {
            // 整行全白: 这个距离上路面比画面还宽, 一定是开口
            is_open = 1;
            pct     = 250;
            white ++;
            l_clip  = 1;
            r_clip  = 1;
        }
        else
        {
            l_clip = (uint8)(track_left[y] <= 1);
            r_clip = (uint8)(track_right[y] >= (TRACK_W - 2));

            if(track_edge_valid[y] && (w_model > 0))
            {
                uint16 span = (uint16)(track_right[y] - track_left[y]);
                uint16 p    = (uint16)((span * 100U) / w_model);

                if(p > 250U) { p = 250U; }
                pct = (uint8)p;
                if(pct >= TRACK_OPEN_WIDE_PCT) { is_open = 1; }
            }
        }

        if(0 == is_open)
        {
            run = 0;
            continue;
        }

        rows ++;
        if(y >= TRACK_OPEN_NEAR_ROW) { near ++; }
        if(pct > pct_max)            { pct_max = pct; }
        run ++;
        if(run > run_max)            { run_max = run; }

        // 张开偏向: 只有单边贴边时才投票(两边都贴边说明是整行全白, 不含方向信息)
        if(l_clip && (0 == r_clip))       { side --; }
        else if(r_clip && (0 == l_clip))  { side ++; }
    }

    track_open_rows  = rows;
    track_open_near  = near;
    track_open_run   = run_max;
    track_open_pct   = pct_max;
    track_open_white = white;
    track_open_side  = (int8)((side > 0) ? 1 : ((side < 0) ? (-1) : 0));
}

static uint8 track_med3 (uint8 a, uint8 b, uint8 c)
{
    if(((a <= b) && (b <= c)) || ((c <= b) && (b <= a))) { return b; }
    if(((b <= a) && (a <= c)) || ((c <= a) && (a <= b))) { return a; }
    return c;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     中线 3 行中值滤波
// 备注信息     单个"多峰行"会让中线突然跳几个像素（低机位整行全白时尤其明显）。
//              中值滤波能去掉孤立跳变，又不会像均值那样把弯道抹平。

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     中线变化率限制（防台阶）
// 备注信息     相邻两行的中线如果突然跳很多像素, 说明这一行换了算法(比如上一行是"双边正常"、
//              这一行变成"单边补线")或者跟踪到了另一块白区。限制每行最多变化 TRACK_MID_STEP 像素,
//              屏幕上就不会出现"横着跳一段"的台阶, 转向也不会跟着抽。
//-------------------------------------------------------------------------------------------------------------------
static void track_limit_slew (void)
{
    int16 y;

    for(y = TRACK_H - 2; y >= TRACK_ROI_TOP; y --)
    {
        int16 cur  = (int16)track_mid_fixed[y];
        int16 below = (int16)track_mid_fixed[y + 1];
        int16 delta = (int16)(cur - below);

        if(delta > TRACK_MID_STEP)
        {
            cur = (int16)(below + TRACK_MID_STEP);
        }
        else if(delta < -TRACK_MID_STEP)
        {
            cur = (int16)(below - TRACK_MID_STEP);
        }

        if(cur < 0)               { cur = 0; }
        if(cur > (TRACK_W - 1))   { cur = TRACK_W - 1; }

        track_mid_fixed[y] = (uint8)cur;
    }
}

//-------------------------------------------------------------------------------------------------------------------
static void track_smooth_mid (void)
{
    static uint8 mid_buf[TRACK_H];
    int16 y;

    for(y = 0; y < TRACK_H; y ++)
    {
        mid_buf[y] = track_mid_fixed[y];
    }
    for(y = TRACK_ROI_TOP + 1; y < (TRACK_H - 1); y ++)
    {
        track_mid_fixed[y] = track_med3(mid_buf[y - 1], mid_buf[y], mid_buf[y + 1]);
    }
}

static void track_resample (void)
{
    uint8 i;

    for(i = 0; i < TRACK_UNIFORM_NUM; i ++)
    {
        int16 y = (TRACK_H - 1)
                - (int16)((int32)i * (TRACK_H - 1 - TRACK_ROI_TOP) / (TRACK_UNIFORM_NUM - 1));

        if(y < TRACK_ROI_TOP) { y = TRACK_ROI_TOP; }
        if(y > TRACK_H - 1)   { y = TRACK_H - 1; }

        track_mid_uniform[i] = track_mid_fixed[y];
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     丢线判断
// 返回参数     void
// 备注信息     前瞻行附近有效行太少就认为丢了赛道, 控制层应该减速/停车
//-------------------------------------------------------------------------------------------------------------------
static void track_count_lost (void)
{
    int16 y;
    uint8 valid_rows = 0;
    uint8 white_rows = 0;
    uint8 white_run = 0;
    uint8 white_max = 0;
    uint8 far_rows = 0;
    uint8 near_rows = 0;
    int16 la = (int16)track_lookahead_row;
    int16 near = la + 25;

    if(near > (TRACK_H - 1))
    {
        near = TRACK_H - 1;
    }

    for(y = TRACK_LOOKAHEAD_MIN; y < TRACK_H; y ++)
    {
        if(track_mid_observed((uint8)y))
        {
            valid_rows ++;
        }

        if(TRACK_MID_WHITEOUT == track_mid_src[y])
        {
            white_rows ++;
            white_run ++;
            if(white_run > white_max)
            {
                white_max = white_run;
            }
        }
        else
        {
            white_run = 0;
        }
    }

    for(y = la - TRACK_CONTROL_BAND_HALF; y <= (la + TRACK_CONTROL_BAND_HALF); y ++)
    {
        if((y >= TRACK_ROI_TOP) && (y < TRACK_H) && track_mid_observed((uint8)y))
        {
            far_rows ++;
        }
    }
    for(y = near - TRACK_CONTROL_BAND_HALF; y <= (near + TRACK_CONTROL_BAND_HALF); y ++)
    {
        if((y >= TRACK_ROI_TOP) && (y < TRACK_H) && track_mid_observed((uint8)y))
        {
            near_rows ++;
        }
    }

    track_measured_rows = valid_rows;
    track_whiteout_rows = white_rows;
    track_whiteout_run_max = white_max;
    track_far_rows = far_rows;
    track_near_rows = near_rows;
    track_control_valid = (uint8)((valid_rows >= TRACK_LOST_ROWS) &&
                                  (far_rows >= TRACK_CONTROL_MIN_ROWS) &&
                                  (near_rows >= TRACK_CONTROL_MIN_ROWS) &&
                                  (0 == track_overexposed));
}

static void track_detect_narrow (void)
{
    int16 y;
    uint8 narrow_rows = 0;
    uint8 left_rows   = 0;                      // 行宽变窄且是左边往右压
    uint8 right_rows  = 0;                      // 行宽变窄且是右边往左压

    track_narrow_flag   = 0;
    track_obstacle_side = 0;

    for(y = 60; y < (TRACK_H - 15); y ++)
    {
        if(track_edge_valid[y] && track_edge_valid[y + 15])
        {
            int16 w0 = (int16)track_right[y]      - (int16)track_left[y];
            int16 w1 = (int16)track_right[y + 15] - (int16)track_left[y + 15];

            if((w1 > 20) && ((w0 * 100) < (w1 * TRACK_OBSTACLE_PCT)))
            {
                int16 dl = (int16)track_left[y]  - (int16)track_left[y + 15];
                int16 dr = (int16)track_right[y] - (int16)track_right[y + 15];

                narrow_rows ++;
                if(dl >  TRACK_OBSTACLE_EDGE)       // 左边线往右缩 -> 障碍在左
                {
                    left_rows ++;
                }
                else if(dr < -TRACK_OBSTACLE_EDGE)  // 右边线往左缩 -> 障碍在右
                {
                    right_rows ++;
                }
            }
        }
    }

    if(narrow_rows >= TRACK_OBSTACLE_ROWS)
    {
        track_narrow_flag = 1;
        if(left_rows > right_rows)
        {
            track_obstacle_side = -1;           // 障碍在左侧
        }
        else if(right_rows > left_rows)
        {
            track_obstacle_side = 1;            // 障碍在右侧
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算前瞻行偏差、归一化偏差、弯道趋势
// 返回参数     void
// 备注信息     控制只用远端（前瞻行）偏差。近端（车底下）永远接近居中, 一旦拿来做加权,
//              弯道信息会被抹掉, 车会直冲不转弯（这一点用仿真验证过）。
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_sample_mid (int16 center, int16 *mid, int16 *half_width)
{
    int16 d;

    for(d = 0; d <= TRACK_CONTROL_BAND_HALF; d ++)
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
}

//-------------------------------------------------------------------------------------------------------------------
// 函数名称     全白区域的另一侧可信单边采样
// 备注信息     先找离近端最近的单边簇，再平均簇中心前后各5行；左右来源不可混用。
//              只使用当前帧真实单边，不读取纯外推或WHITEOUT中线。
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_single_edge_row (uint8 y, int8 *side)
{
    uint8 left_measured;
    uint8 right_measured;

    if((0 == track_edge_valid[y]) || (TRACK_MID_SINGLE_ESTIMATED != track_mid_src[y]))
    {
        return 0;
    }

    left_measured = (TRACK_EDGE_MEASURED == track_left_src[y]);
    right_measured = (TRACK_EDGE_MEASURED == track_right_src[y]);
    if(left_measured == right_measured)
    {
        return 0;
    }

    *side = left_measured ? -1 : 1;
    return 1;
}

static uint8 track_sample_whiteout_edge (int16 near, int16 *mid, int16 *mean_y,
                                         int8 *side, uint8 *row_count)
{
    int16 y;
    int16 anchor = -1;
    int16 anchor_distance = TRACK_H;
    int8 anchor_side = 0;
    int32 mid_sum = 0;
    int32 y_sum = 0;
    uint8 rows = 0;

    for(y = 60; y < TRACK_H; y ++)
    {
        int8 row_side = 0;
        if(track_single_edge_row((uint8)y, &row_side))
        {
            int16 distance = y - near;
            if(distance < 0) { distance = -distance; }
            if(distance < anchor_distance)
            {
                anchor = y;
                anchor_distance = distance;
                anchor_side = row_side;
            }
        }
    }

    if(anchor < 0)
    {
        return 0;
    }

    for(y = anchor - TRACK_WHITEOUT_FOLLOW_SPAN;
        y <= (anchor + TRACK_WHITEOUT_FOLLOW_SPAN); y ++)
    {
        int8 row_side = 0;
        if((y >= 60) && (y < TRACK_H) &&
           track_single_edge_row((uint8)y, &row_side) && (row_side == anchor_side))
        {
            mid_sum += track_mid_fixed[y];
            y_sum += y;
            rows ++;
        }
    }

    if(rows < TRACK_WHITEOUT_FOLLOW_MIN_ROWS)
    {
        return 0;
    }

    *mid = (int16)((mid_sum + (int32)(rows / 2U)) / rows);
    *mean_y = (int16)((y_sum + (int32)(rows / 2U)) / rows);
    *side = anchor_side;
    *row_count = rows;
    return 1;
}

static void track_deviation (void)
{
    int16 la = (int16)track_lookahead_row;
    int16 near;
    int16 far_mid = TRACK_W / 2;
    int16 near_mid = TRACK_W / 2;
    int16 hw = TRACK_W / 2;
    int16 near_hw = TRACK_W / 2;
    int16 dev = track_last_good_dev;
    int16 norm = track_last_good_norm;
    int16 trend = track_last_good_trend;
    uint8 observation_valid = 0;
    uint8 edge_follow_valid = 0;
    int8 edge_follow_side = 0;
    uint8 edge_follow_rows = 0;
    uint32 now = system_tick_ms;
    uint8  la_ok  = 0;
    uint8  la_src = 0;

    (void)near_hw;
    track_debug_la_src = TRACK_MID_INVALID;     // V5.4.2: 每帧先清, 避免无效帧显示上一帧的旧来源
    track_frame_stamp_ms = now;

    if(la < TRACK_ROI_TOP)        { la = TRACK_ROI_TOP; }
    if(la > (TRACK_H - 1))        { la = TRACK_H - 1; }
    near = la + 25;
    if(near > (TRACK_H - 1))      { near = TRACK_H - 1; }

    if(track_control_valid)
    {
        la_ok  = track_sample_mid(la, &far_mid, &hw);
        la_src = track_sample_last_src;
    }

    if(la_ok &&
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
    }

    // V5.3: if the ordinary center is unavailable, require fresh evidence from the other side.
    if((0 == observation_valid) && track_has_valid_path &&
       (TRACK_PATH_LOST != track_path_state) &&
       (track_whiteout_rows > 0) && (0 == track_overexposed))
    {
        int16 edge_mid = 0;
        int16 edge_y = 0;
        int8 edge_side = 0;
        uint8 edge_rows = 0;

        if(track_sample_whiteout_edge(near, &edge_mid, &edge_y, &edge_side, &edge_rows))
        {
            int32 offset;
            int16 jump;
            trend = track_last_good_trend;
            if(trend > TRACK_WHITEOUT_TREND_LIMIT) { trend = TRACK_WHITEOUT_TREND_LIMIT; }
            if(trend < -TRACK_WHITEOUT_TREND_LIMIT) { trend = -TRACK_WHITEOUT_TREND_LIMIT; }

            // V5.4.2: WFOL 里的 trend 是冻结值(按设计不更新 last_good).
            // 长时间停在 WFOL 说明近处已经彻底看不见, 再按旧弯度外推等于闭眼硬拐.
            // 超时后每帧衰减到 97%, 让车逐渐回直而不是继续按老方向冲出去.
            if((TRACK_PATH_WHITEOUT_FOLLOW == track_path_state) &&
               (0 != track_whiteout_follow_since_ms) &&
               ((now - track_whiteout_follow_since_ms) > TRACK_WFOL_TREND_DECAY_MS))
            {
                track_wfol_trend_hold =
                    (int16)(((int32)track_wfol_trend_hold * TRACK_WFOL_TREND_DECAY_NUM) /
                            TRACK_WFOL_TREND_DECAY_DEN);
                trend = track_wfol_trend_hold;
            }
            else
            {
                track_wfol_trend_hold = trend;
            }

            // trend = far_mid - near_mid. Scale it by the actual row distance of the edge cluster.
            offset = (int32)trend * (la - edge_y) / (la - near);
            far_mid = (int16)(edge_mid + offset);
            if(far_mid < 0) { far_mid = 0; }
            if(far_mid > (TRACK_W - 1)) { far_mid = TRACK_W - 1; }

            dev = far_mid - (TRACK_W / 2);
            jump = dev - track_last_good_dev;
            if((jump <= TRACK_WHITEOUT_DEV_JUMP_MAX) &&
               (jump >= -TRACK_WHITEOUT_DEV_JUMP_MAX))
            {
                hw = track_last_good_half_width;
                if(hw < 1) { hw = 1; }
                norm = dev * 100 / hw;
                if(norm >  100) { norm =  100; }
                if(norm < -100) { norm = -100; }
                edge_follow_valid = 1;
                edge_follow_side = edge_side;
                edge_follow_rows = edge_rows;
            }
        }
    }

    if(observation_valid)
    {
        track_has_valid_path = 1;
        track_last_valid_ms = now;
        track_last_evidence_ms = now;
        track_last_good_dev = dev;
        track_last_good_norm = norm;
        track_last_good_trend = trend;
        track_last_good_half_width = hw;
        track_whiteout_follow_side = 0;
        track_whiteout_follow_rows = 0;
        track_whiteout_follow_ms = 0;

        if(TRACK_PATH_NORMAL == track_path_state)
        {
            uint8 conf = (uint8)(50U + (track_measured_rows * 2U));
            track_path_confidence = (conf > 100U) ? 100U : conf;
            track_path_hold_ms = 0;
            track_recovery_since_ms = 0;
        }
        else
        {
            uint32 recovery_elapsed;
            if(0 == track_recovery_since_ms)
            {
                track_recovery_since_ms = now;
            }
            recovery_elapsed = now - track_recovery_since_ms;
            if(recovery_elapsed >= TRACK_PATH_RECOVERY_MS)
            {
                track_path_state = TRACK_PATH_NORMAL;
                track_path_confidence = 70;
                track_path_hold_ms = 0;
                track_recovery_since_ms = 0;
            }
            else
            {
                track_path_state = TRACK_PATH_RECOVERY;
                track_path_confidence = (uint8)(60U + (40U * recovery_elapsed / TRACK_PATH_RECOVERY_MS));
                track_path_hold_ms = 0;
            }
        }
    }
    else if(edge_follow_valid)
    {
        uint8 conf = (uint8)(40U + edge_follow_rows * 5U);
        if(TRACK_PATH_WHITEOUT_FOLLOW != track_path_state)
        {
            track_whiteout_follow_since_ms = now;
        }
        track_path_state = TRACK_PATH_WHITEOUT_FOLLOW;
        track_path_confidence = (conf > 60U) ? 60U : conf;
        track_path_hold_ms = now - track_last_valid_ms;
        track_recovery_since_ms = 0;
        track_last_evidence_ms = now;
        track_whiteout_follow_side = edge_follow_side;
        track_whiteout_follow_rows = edge_follow_rows;
        track_whiteout_follow_ms = now - track_whiteout_follow_since_ms;
        // Do not update last_good_* or last_valid_ms: fallback output is not a new real measurement.
    }
    else
    {
        track_recovery_since_ms = 0;
        track_whiteout_follow_side = 0;
        track_whiteout_follow_rows = 0;
        track_whiteout_follow_ms = 0;

        if(0 == track_has_valid_path)
        {
            track_path_state = TRACK_PATH_LOST;
            track_path_confidence = 0;
        }
        else
        {
            uint32 lost_elapsed = now - track_last_evidence_ms;
            if(lost_elapsed > TRACK_PATH_HOLD_MAX_MS)
            {
                track_path_state = TRACK_PATH_LOST;
                track_path_confidence = 0;
            }
            else
            {
                if(TRACK_PATH_HOLD != track_path_state)
                {
                    track_hold_confidence = track_path_confidence;
                }
                track_path_state = TRACK_PATH_HOLD;
                track_path_hold_ms = lost_elapsed;
                track_path_confidence = (uint8)((uint32)track_hold_confidence *
                                                (TRACK_PATH_HOLD_MAX_MS - lost_elapsed) /
                                                TRACK_PATH_HOLD_MAX_MS);
                dev = track_last_good_dev;
                norm = track_last_good_norm;
                trend = track_last_good_trend;
            }
        }
    }

    if(TRACK_PATH_LOST == track_path_state)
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
    }

    // V5.4.2: dev 帧间限幅. 只在真实测量类状态下生效;
    // HOLD/LOST 本来就用冻结值或归零, 不参与限幅, 并清掉限幅状态以便重新对齐.
    track_dev_raw = dev;                        // V5.4.2: 限幅前快照

    if((TRACK_PATH_NORMAL == track_path_state) ||
       (TRACK_PATH_RECOVERY == track_path_state) ||
       (TRACK_PATH_WHITEOUT_FOLLOW == track_path_state))
    {
        if(track_dev_lim_valid)
        {
            int16 d = (int16)(dev - track_dev_lim);

            if(d > TRACK_DEV_STEP_MAX)  { dev = (int16)(track_dev_lim + TRACK_DEV_STEP_MAX); }
            if(d < -TRACK_DEV_STEP_MAX) { dev = (int16)(track_dev_lim - TRACK_DEV_STEP_MAX); }
        }
        track_dev_lim       = dev;
        track_dev_lim_valid = 1;
        if(hw >= 1)
        {
            norm = (int16)((int32)dev * 100 / hw);
            if(norm >  100) { norm =  100; }
            if(norm < -100) { norm = -100; }
        }
    }
    else
    {
        track_dev_lim_valid = 0;
    }

    track_dev = dev;
    track_dev_norm = norm;
    track_trend = trend;
}

void track_set_lookahead (uint8 row)
{
    if(row < TRACK_LOOKAHEAD_MIN) { row = TRACK_LOOKAHEAD_MIN; }
    if(row > TRACK_LOOKAHEAD_MAX) { row = TRACK_LOOKAHEAD_MAX; }
    track_lookahead_row = row;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清空结果
// 备注信息     摄像头重新初始化或者切模式时清一次, 避免上一帧的残留数据被当成有效值
//-------------------------------------------------------------------------------------------------------------------
void track_clear (void)
{
    uint8 i;

    for(i = 0; i < TRACK_H; i ++)
    {
        track_left[i]       = 0;
        track_right[i]      = TRACK_W - 1;
        track_mid[i]        = TRACK_W / 2;
        track_mid_fixed[i]  = TRACK_W / 2;
        track_half_width[i] = TRACK_W / 2;
        track_edge_valid[i] = 0;
        track_left_src[i]   = TRACK_EDGE_INVALID;
        track_right_src[i]  = TRACK_EDGE_INVALID;
        track_mid_src[i]    = TRACK_MID_INVALID;
        if(i < TRACK_UNIFORM_NUM)
        {
            track_mid_uniform[i] = TRACK_W / 2;
        }
    }
    track_dev          = 0;
    track_dev_norm     = 0;
    track_trend        = 0;
    track_lost_flag    = 1;
    track_narrow_flag  = 0;
    track_overexposed  = 0;
    track_obstacle_side = 0;
    track_whiteout_rows = 0;
    track_whiteout_run_max = 0;
    track_measured_rows = 0;
    track_control_valid = 0;
    track_path_state = TRACK_PATH_LOST;
    track_path_confidence = 0;
    track_path_hold_ms = 0;
    track_frame_stamp_ms = 0;
    track_whiteout_follow_side = 0;
    track_whiteout_follow_rows = 0;
    track_whiteout_follow_ms = 0;
    track_has_valid_path = 0;
    track_last_valid_ms = 0;
    track_last_evidence_ms = 0;
    track_whiteout_follow_since_ms = 0;
    track_recovery_since_ms = 0;
    track_last_good_dev = 0;
    track_last_good_norm = 0;
    track_last_good_trend = 0;
    track_last_good_half_width = TRACK_W / 2;
    track_hold_confidence = 0;
    track_far_rows = 0;
    track_near_rows = 0;
    track_dev_lim = 0;
    track_dev_lim_valid = 0;
    track_wfol_trend_hold = 0;
    track_debug_w_est = 0;
    track_debug_la_src = 0;
    track_debug_w_a_milli = track_w_a_milli;    // V5.4.3: a 是安装常量, 这里只同步诊断量, 不清标定
    track_debug_w_fit = 0;
    track_open_rows    = 0;
    track_open_near    = 0;
    track_open_run     = 0;
    track_open_pct     = 0;
    track_open_white   = 0;
    track_open_side    = 0;
}

void track_process (void)
{
    track_otsu();

    // 手动阈值优先(串口 k/l 调), 0 表示用大津法
    if(0 != track_thr_manual)
    {
        track_threshold = track_thr_manual;
    }

    // 过曝: 画面整体很亮 + 阈值顶到上限 + 白区外面已经没有暗像素
    // 宽直道也会占满画面大部分, 但它保留着边界, 不会同时满足这三条
    track_overexposed = (uint8)((track_mean >= TRACK_OVER_MEAN) &&
                                (track_threshold >= TRACK_OVER_THR) &&
                                (track_dark_pct < TRACK_OVER_DARK_PCT));

    track_edges();
    track_complete();
    track_geometry_scan(track_w_a_milli);       // V5.4.4: 用本帧最终 a 再算一次, 发布给 element.c 与日志
    track_limit_slew();
    track_smooth_mid();
    track_resample();
    track_count_lost();
    track_detect_narrow();
    track_deviation();
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置手动阈值（0 = 回到自动大津法）
// 备注信息     蓝底和白色太接近、大津法阈值落在两者之间时，用手动阈值最稳
//-------------------------------------------------------------------------------------------------------------------
void track_set_manual_threshold (uint8 thr)
{
    track_thr_manual = thr;
}