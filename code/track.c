/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 左右边线 -> 中线 -> 偏差 / 元素标志）
* 算法说明          见 track.h 头部注释与 视觉处理与赛道识别说明.md
********************************************************************************************************************/

#include "code/track.h"
#include "code/element_ref.h"                 // V5.15: 参考实现环岛移植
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
// K8(2026-12-02): 1 = 本行中线由"开口补线/环岛拉线"写出，不是由实测边推出来的。
//   与 SINGLE_ESTIMATED 的区别：单边估计仍有至少一条实测边，half(y) 对 y 是仿射的 -> 二阶差分为 0，
//   曲率可信；而补线/拉线是"从锚点行直线外推"，二阶差分恒 0 但与真实曲率无关，
//   一旦混进曲率三点，会把 d2 往 0 拉，甚至给错符号（实测出现过 -89 ~ +108 这种物理不可能的值）。
uint8 track_mid_filled[TRACK_H];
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
int16  track_debug_curv_d2   = 0;                   // V5.4.6: 三点二阶差分(px)
uint8  track_debug_curv_ok   = 0;
uint8  track_debug_curv_n    = 0;
static uint16 track_w_a_milli = TRACK_W_A_DEFAULT;  // a*1000, 赛道上近似常量
static uint8  track_w_a_valid = TRACK_W_A_FREEZE;   // 1 = a 已确定(冻结时上电即 1); 0 = 待实帧确认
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

// V5.12: 原始白段几何特征（只观察）
uint8 track_geom_lane_rows   = 0;
uint8 track_geom_full_rows   = 0;
uint8 track_geom_clip_l_run  = 0;
uint8 track_geom_clip_r_run  = 0;
uint8 track_geom_lost_l_run  = 0;
uint8 track_geom_lost_r_run  = 0;
uint8 track_geom_break_l     = 0;
uint8 track_geom_break_r     = 0;
uint8 track_geom_corner_l_row = 0;
uint8 track_geom_corner_l_col = 0;
uint8 track_geom_corner_r_row = 0;
uint8 track_geom_corner_r_col = 0;
uint8 track_geom_valley_row  = 0;
uint8 track_geom_valley_w    = 0;
int8  track_geom_open_side   = 0;
uint8 track_geom_run_max     = 0;

// V5.7: 十字（主动重建）. 设计说明见 track.h 2e 段, 实现说明见下面 track_cross_* 函数组.
uint8 track_cross_phase     = TRACK_CROSS_NONE;
uint8 track_cross_type      = TRACK_CROSS_TYPE_NONE;
uint8 track_cross_gap_lo    = 255U;
uint8 track_cross_gap_len   = 0;
uint8 track_cross_exit_row  = 255U;
int16 track_cross_slope     = 0;
uint8 track_cross_path_rows = 0;
uint8 track_debug_w_resid   = 0;                    // 实测宽相对"冻结 a"的合格行占比(%)

static uint8  track_cross_cls[TRACK_H];             // 逐行分类(TRACK_CROSS_CLS_xxx)
static uint8  track_cross_gap_hi      = 255U;       // 口部上沿(远角)
static uint8  track_cross_ok_below    = 0;          // 口部下方连续 OK 行数
static uint8  track_cross_entry_ok    = 0;          // 本帧入口锚点是否成立
static int16  track_cross_y_entry     = 0;
static int16  track_cross_x_entry     = TRACK_W / 2;
static int16  track_cross_y_exit      = 0;
static int16  track_cross_x_exit      = TRACK_W / 2;
static int16  track_cross_slope_entry = 0;
static int16  track_cross_slope_exit  = 0;
static uint8  track_cross_exit_found  = 0;
static int16  track_cross_last_path[TRACK_H];       // 上一帧元素路径(退出融合用)
static uint8  track_cross_last_lo     = 255U;
static uint8  track_cross_last_hi     = 255U;
static uint8  track_cross_last_valid  = 0;
static uint32 track_cross_state_ms    = 0;
static uint8  track_cross_confirm     = 0;
static uint8  track_cross_clear       = 0;
static uint8  track_cross_exit_cnt    = 0;

void track_cross_reset (void);                      // 定义在后面, track_clear() 要先用到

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
    // V5.7: 元素层规划的穿越路径也算"可信中线" —— 它没有实测边界, 但有入口/出口几何约束,
    //   所以控制层按它转向不会触发 HOLD/LOST, 而宽度模型/曲率/单边跟随都不采信它(见各自判据).
    if(TRACK_MID_ELEMENT == track_mid_src[y])
    {
        return 1;
    }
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
    uint8 i;
    uint8 m = 0;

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

    // V5.7.2: 把"被很窄的暗缝切开"的白段并回一段.
    //   见 track.h 里 TRACK_RUN_MERGE_GAP 的说明: 不合并的话, 一块路面会被接缝切成两段,
    //   中线锁在小段上, 再经单边补线放大成半个路宽的偏置.
    for(i = 1; i < n; i ++)
    {
        if((uint8)((uint8)(track_run_st[i] - track_run_en[m]) <= (uint8)(TRACK_RUN_MERGE_GAP + 1)))
        {
            track_run_en[m] = track_run_en[i];
        }
        else
        {
            m ++;
            track_run_st[m] = track_run_st[i];
            track_run_en[m] = track_run_en[i];
        }
    }

    return (uint8)((0U == n) ? 0U : (uint8)(m + 1U));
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
        track_mid_filled[y] = 0;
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
    uint8  i, j, good = 0, good_ref = 0;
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
    track_debug_w_resid = 0;                                        // V5.7: 每帧先清, 数据不足就保持 0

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
    // V5.7: 同时算一遍"对冻结 a"的合格率(w_resid) ——
    //   w_fit 比的是本帧中位数 a_fit, 只说明"这帧等宽", 不说明 a 等于 1390;
    //   而 28 cm 机位下所有半宽补线/环内恢复都用 a=1390, 这个数以前没有任何字段能验。
    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        uint16 w_model, tol, d;
        uint16 w_ref, d_ref;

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

        w_ref = (uint16)(((uint32)track_w_a_milli * (uint16)span) / 1000U);
        d_ref = (w > w_ref) ? (uint16)(w - w_ref) : (uint16)(w_ref - w);
        if(d_ref <= tol) { good_ref ++; }
    }

    if(good > 0)
    {
        track_debug_w_fit = (uint8)(((uint16)good * 100U) / (uint16)n);
    }
    track_debug_w_resid = (uint8)(((uint16)good_ref * 100U) / (uint16)n);
    if(track_debug_w_fit < TRACK_W_FIT_MIN_PCT)
    {
        return;                                                     // 几何不像定宽赛道, 不更新
    }
    if(TRACK_W_A_FREEZE)
    {
        return;                                                     // V5.4.4 夜: a 冻结, 不再学习(w_fit 仍记录)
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
// 函数简介     开口补线: 开口带内"没有可信中线"的行, 用开口下方可信行外推补成连续线
// 返回参数     void
// 备注信息     V5.4.4 白天按"补线"思路替代"锁转向":
//              十字/开口里实测宽度撑不住模型, 贴边+模型半宽补出来的中线会横跳(实测 dev 从 +7 冲到 +67);
//              这里改用"开口下方最后一个可信 BOTH 行 + 每行斜率"线性外推, 把开口带内的中线接上,
//              控制律看到的始终是一条连续线, 不需要冻结转向.
//              只补"这一帧确实张开"的行(宽度 >= 模型 125% 或整行全白); 弯道里零星张开行也会被补,
//              但外推斜率取自下方可信行, 相当于把短缺口连直, 不会再往贴边那一侧横跳.
//-------------------------------------------------------------------------------------------------------------------
static void track_fill_open_mid (void)
{
    int16 y;
    int16 y_low = -1;
    int16 y_anchor = -1;
    int16 slope = 0;
    uint8 open_rows = 0;

    // V5.4.4 白天: 只在"真的把整行铺满"的开口帧里补线(十字/开口).
    // 曲线里也会有张开行(弦长), 但那些行中线是真实的, 用外推覆盖反而会把弯抹直.
    if((0 == track_open_white) && (track_open_pct < 240U))
    {
        return;
    }

    for(y = TRACK_OPEN_ROW_LO; y <= TRACK_OPEN_ROW_HI; y ++)
    {
        uint8 is_open = 0;

        if(TRACK_MID_WHITEOUT == track_mid_src[y])
        {
            is_open = 1;
        }
        else if(track_edge_valid[y])
        {
            uint16 span = (uint16)(track_right[y] - track_left[y]);
            uint16 wm   = (uint16)track_half_width[y] * 2U;
            if((wm > 0U) && ((uint32)span * 100U >= (uint32)wm * TRACK_OPEN_WIDE_PCT))
            {
                is_open = 1;
            }
        }
        if(is_open)
        {
            open_rows ++;
            if(y > y_low) { y_low = y; }
        }
    }

    if(open_rows < TRACK_FILL_OPEN_MIN_ROWS)
    {
        return;
    }

    for(y = y_low + 1; y < TRACK_H; y ++)
    {
        if((TRACK_MID_BOTH_MEASURED == track_mid_src[y]) && track_edge_valid[y])
        {
            y_anchor = y;
            break;
        }
    }
    if(y_anchor < 0)
    {
        return;
    }
    if(((y_anchor + 1) < TRACK_H) &&
       (TRACK_MID_BOTH_MEASURED == track_mid_src[y_anchor + 1]) && track_edge_valid[y_anchor + 1])
    {
        slope = (int16)((int16)track_mid_fixed[y_anchor] - (int16)track_mid_fixed[y_anchor + 1]);
        if(slope >  3) { slope =  3; }
        if(slope < -3) { slope = -3; }
    }

    for(y = y_low; y >= TRACK_OPEN_ROW_LO; y --)
    {
        uint8 is_open = 0;
        int16 m;
        if(TRACK_MID_WHITEOUT == track_mid_src[y])
        {
            is_open = 1;
        }
        else if(track_edge_valid[y])
        {
            uint16 span = (uint16)(track_right[y] - track_left[y]);
            uint16 wm   = (uint16)track_half_width[y] * 2U;
            if((wm > 0U) && ((uint32)span * 100U >= (uint32)wm * TRACK_OPEN_WIDE_PCT))
            {
                is_open = 1;
            }
        }
        if(0 == is_open)
        {
            continue;                                   // 只补"这一帧确实张开"的行, 单边/双边可信行不动
        }
        m = (int16)track_mid_fixed[y_anchor] + (int16)((y_anchor - y) * slope);
        if(m < 0)              { m = 0; }
        if(m > (TRACK_W - 1))  { m = TRACK_W - 1; }
        track_mid_fixed[y] = (uint8)m;
        track_mid_src[y]   = TRACK_MID_SINGLE_ESTIMATED;    // 记成"单边估计", 让控制层当可信中线用
        track_edge_valid[y] = 1;
        track_mid_filled[y] = 1;                            // K8: 标记为补线, 曲率不采信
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

    track_fill_open_mid();                          // V5.4.4 白天: 开口内中线补线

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
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     原始白段几何特征（V5.12，只观察）
// 返回参数     void
// 备注信息     记录拐点/断点/贴边段/丢线段/最宽行，供元素层使用；
//              不修改 track_left/right、中线、dev，不影响基础循迹。
//-------------------------------------------------------------------------------------------------------------------
static void track_geom_scan (void)
{
    int16 y;
    uint8 have_prev  = 0;
    uint8 prev_l     = 0;
    uint8 prev_r     = TRACK_W - 1;
    uint8 prev_mid   = TRACK_W / 2;
    uint8 lost_l = 0,       lost_r = 0;
    uint8 lost_l_max = 0,   lost_r_max = 0;
    uint8 clip_l = 0,       clip_r = 0;
    uint8 clip_l_max = 0,   clip_r_max = 0;
    uint8 lane_rows  = 0;
    uint8 full_rows  = 0;
    uint8 run_max    = 0;
    uint8 break_l    = 0;
    uint8 break_r    = 0;
    uint8 cor_l_row  = 0, cor_l_col = 0;
    uint8 cor_r_row  = 0, cor_r_col = 0;
    uint8 valley_row = 0;
    uint8 valley_w   = 0;
    int16 side       = 0;

    for(y = TRACK_GEOM_SCAN_HI; y >= TRACK_GEOM_SCAN_LO; y --)
    {
        const uint8 *row = mt9v03x_image[y];
        uint8  run_n = track_row_runs(row, track_threshold);
        uint8  pick  = 0;
        uint8  l = 0, r = TRACK_W - 1, w = 0;
        uint8  clipped = 0, full = 0;
        int16  span_a = (int16)(y - (int16)TRACK_W_VVP);
        uint16 w_model;
        uint8  i;
        uint8  left_src  = track_left_src[y];
        uint8  right_src = track_right_src[y];

        if(span_a < TRACK_W_SPAN_MIN) { span_a = (int16)TRACK_W_SPAN_MIN; }
        w_model = (uint16)(((uint32)track_w_a_milli * (uint16)span_a) / 1000U);

        // 每侧贴边段 / 丢线段：直接用本帧 track_edges 已算好的 src，不额外扫图
        if((uint8)TRACK_EDGE_CLIPPED == left_src)  { clip_l ++; } else { clip_l = 0; }
        if((uint8)TRACK_EDGE_CLIPPED == right_src) { clip_r ++; } else { clip_r = 0; }
        if(clip_l > clip_l_max) { clip_l_max = clip_l; }
        if(clip_r > clip_r_max) { clip_r_max = clip_r; }

        if((uint8)TRACK_EDGE_MEASURED != left_src)  { lost_l ++; } else { lost_l = 0; }
        if((uint8)TRACK_EDGE_MEASURED != right_src) { lost_r ++; } else { lost_r = 0; }
        if(lost_l > lost_l_max) { lost_l_max = lost_l; }
        if(lost_r > lost_r_max) { lost_r_max = lost_r; }

        if(run_n > run_max) { run_max = run_n; }

        if(0 == run_n)
        {
            have_prev = 0;
            continue;
        }

        // 选主段：含上一行中点 > 重叠最大 > 最宽
        if(have_prev)
        {
            uint8 found = 0;
            uint8 best  = 0;
            for(i = 0; i < run_n; i ++)
            {
                if((track_run_st[i] <= prev_mid) && (prev_mid <= track_run_en[i]))
                {
                    best  = i;
                    found = 1;
                    break;
                }
            }
            if(0 == found)
            {
                int16 best_ov = -1000;
                for(i = 0; i < run_n; i ++)
                {
                    int16 a = (int16)track_run_st[i];
                    int16 b = (int16)track_run_en[i];
                    int16 lo = (a > (int16)prev_l) ? a : (int16)prev_l;
                    int16 hi = (b < (int16)prev_r) ? b : (int16)prev_r;
                    int16 ov = (int16)(hi - lo);
                    if(ov > best_ov) { best_ov = ov; best = i; }
                }
                if(best_ov < -(int16)TRACK_BREAK_TOL) { found = 0; }
                else                                  { found = 1; }
            }
            if(0 == found)
            {
                have_prev = 0;
                continue;
            }
            pick = best;
        }
        else
        {
            uint8 widest = 0;
            for(i = 0; i < run_n; i ++)
            {
                uint8 ww = (uint8)(track_run_en[i] - track_run_st[i]);
                if(ww > widest) { widest = ww; pick = i; }
            }
        }

        l = track_run_st[pick];
        r = track_run_en[pick];
        w = (uint8)(r - l);
        clipped = (uint8)((l <= TRACK_GEOM_CLIP_EDGE) || (r >= (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)));
        full = (uint8)((l <= 1) && (r >= (TRACK_W - 2)) &&
                       (track_row_white_pct(row, track_threshold) >= TRACK_WHITEOUT_ROW_PCT));

        if(full) { full_rows ++; }
        if(w > valley_w) { valley_w = w; valley_row = (uint8)y; }

        if((0 == clipped) && (w_model > 0))
        {
            uint16 p = (uint16)(((uint32)w * 100U) / w_model);
            if((p >= TRACK_GEOM_LANE_PCT_LO) && (p <= TRACK_GEOM_LANE_PCT_HI))
            {
                lane_rows ++;
            }
        }

        if(have_prev)
        {
            int16 dl = (int16)l - (int16)prev_l;
            int16 dr = (int16)r - (int16)prev_r;

            if(dl >= (int16)TRACK_GEOM_JUMP_PX)
            {
                break_l ++;
                if(0 == cor_l_row) { cor_l_row = (uint8)y; cor_l_col = l; }
            }
            else if(dl <= -(int16)TRACK_GEOM_JUMP_PX)
            {
                break_l ++;
            }

            if(dr <= -(int16)TRACK_GEOM_JUMP_PX)
            {
                break_r ++;
                if(0 == cor_r_row) { cor_r_row = (uint8)y; cor_r_col = r; }
            }
            else if(dr >= (int16)TRACK_GEOM_JUMP_PX)
            {
                break_r ++;
            }
        }

        if(clipped)
        {
            if((l <= TRACK_GEOM_CLIP_EDGE) && (r < (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)))
            {
                side --;
            }
            else if((r >= (TRACK_W - 1 - TRACK_GEOM_CLIP_EDGE)) && (l > TRACK_GEOM_CLIP_EDGE))
            {
                side ++;
            }
        }

        prev_l    = l;
        prev_r    = r;
        prev_mid  = (uint8)((l + r) / 2);
        have_prev = 1;
    }

    track_geom_lane_rows    = lane_rows;
    track_geom_full_rows    = full_rows;
    track_geom_clip_l_run   = clip_l_max;
    track_geom_clip_r_run   = clip_r_max;
    track_geom_lost_l_run   = lost_l_max;
    track_geom_lost_r_run   = lost_r_max;
    track_geom_break_l      = break_l;
    track_geom_break_r      = break_r;
    track_geom_corner_l_row = cor_l_row;
    track_geom_corner_l_col = cor_l_col;
    track_geom_corner_r_row = cor_r_row;
    track_geom_corner_r_col = cor_r_col;
    track_geom_valley_row   = valley_row;
    track_geom_valley_w     = valley_w;
    track_geom_run_max      = run_max;
    track_geom_open_side    = (int8)((side > 0) ? 1 : ((side < 0) ? (-1) : 0));
}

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

// 均匀化采样点 i -> 图像行号(底->顶). track_resample() 与曲率扫描必须用同一个映射.
static int16 track_uniform_row (uint8 i)
{
    int16 y = (int16)(TRACK_H - 1)
            - (int16)((int32)i * (TRACK_H - 1 - TRACK_ROI_TOP) / (TRACK_UNIFORM_NUM - 1));

    if(y < (int16)TRACK_ROI_TOP) { y = (int16)TRACK_ROI_TOP; }
    if(y > (int16)(TRACK_H - 1)) { y = (int16)(TRACK_H - 1); }
    return y;
}

static void track_resample (void)
{
    uint8 i;

    for(i = 0; i < TRACK_UNIFORM_NUM; i ++)
    {
        track_mid_uniform[i] = track_mid_fixed[track_uniform_row(i)];
    }
}

//-------------------------------------------------------------------------------------------------------------------
// V5.4.6: 曲率扫描(给前瞻调度用)
//   20 点中线是等行距抽样(步长 6.263 行), 所以 x[i-1]-2x[i]+x[i+1] 正比于 d2x/dy2.
//   取 3 组、每组跨 3 个采样点(18.8 行), 组内二阶差分再取中位数: 单点抖动压掉, 又不用做拟合.
//   为什么能信: 单边补线 mid = edge -/+ half(y), 而 half(y) 对 y 是仿射的 -> 二阶差分为 0,
//     所以单边帧(实测占 41%)错的是偏置而不是曲率; 但"补线/白化"行必须剔除(它们是直线外推, 曲率恒 0).
//   量纲: d2 ~= 9500 / R(mm)  (在 25~75 行窗口、28 cm 机位下粗算), 即 R=1m -> 9.5, R=0.5m -> 19.
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_curv_point (uint8 i, int16 *x_out)
{
    int16 y = track_uniform_row(i);
    uint8 src = track_mid_src[y];

    if((TRACK_MID_BOTH_MEASURED != src) && (TRACK_MID_SINGLE_ESTIMATED != src)) { return 0; }
    if(0 != track_mid_filled[y]) { return 0; }        // K8(2026-12-02): 补线/拉线行不参与曲率三点
    // K8(2026-12-02): 还要求至少一条边是实测 —— 两边都被画面切掉的行，中线只是"画面中心"，没有几何信息。
    if((TRACK_EDGE_MEASURED != track_left_src[y]) && (TRACK_EDGE_MEASURED != track_right_src[y])) { return 0; }
    if((track_mid_uniform[i] <= 6U) || (track_mid_uniform[i] >= (uint8)(TRACK_W - 6))) { return 0; }

    *x_out = (int16)track_mid_uniform[i];
    return 1;
}

static void track_curvature_scan (void)
{
    static const uint8 tri[3][3] = {{7U, 10U, 13U}, {8U, 11U, 14U}, {9U, 12U, 15U}};
    int16 d2[3];
    uint8 n = 0;
    uint8 t;

    for(t = 0; t < 3U; t ++)
    {
        int16 x0, x1, x2;

        if(0 == track_curv_point(tri[t][0], &x0)) { continue; }
        if(0 == track_curv_point(tri[t][1], &x1)) { continue; }
        if(0 == track_curv_point(tri[t][2], &x2)) { continue; }
        d2[n] = (int16)(x0 - 2 * x1 + x2);
        n ++;
    }

    track_debug_curv_n  = n;
    track_debug_curv_ok = (n > 0U) ? 1U : 0U;

    if(0U == n) { return; }
    if(1U == n) { track_debug_curv_d2 = d2[0]; return; }
    if(2U == n) { track_debug_curv_d2 = (int16)((d2[0] + d2[1]) / 2); return; }

    if(d2[0] > d2[1]) { int16 s = d2[0]; d2[0] = d2[1]; d2[1] = s; }
    if(d2[1] > d2[2]) { int16 s = d2[1]; d2[1] = d2[2]; d2[2] = s; }
    if(d2[0] > d2[1]) { int16 s = d2[0]; d2[0] = d2[1]; d2[1] = s; }
    track_debug_curv_d2 = d2[1];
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
    int16 near = la + 30;                               // 28cm 机位: 25 行 * 1.223 = 30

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
    near = la + 30;                               // 28cm 机位: 25 行 * 1.223 = 30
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
        track_mid_filled[i] = 0;
        if(i < TRACK_UNIFORM_NUM)
        {
            track_mid_uniform[i] = TRACK_W / 2;
        }
    }
    track_debug_curv_d2 = 0;
    track_debug_curv_ok = 0;
    track_debug_curv_n  = 0;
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
    track_ring_reset();                         // V5.4.5
    track_cross_reset();                        // V5.7
    element_ref_init();                         // V5.15: 环岛参考实现状态清零
}


//====================================================V5.4.5 环岛状态机(单侧开口+拉线)=====================================
// 判据: 对左/右边线各扫一遍, 找"连续丢边线/贴边(非实测)"的行段 = 开口.
//   gap_len   开口长度(行数)
//   gap_open  1 = 开口一直连到搜索区间近端(没有下沿) => 车已到环岛口
//   up/low    开口上沿(远角)/下沿(近角) 两个拐点
// 状态: SEE(远处) -> STRAIGHT -> ENTER(拉线入环) -> INNER(环内不补线) -> EXIT(拉线出环) -> ALIGN -> GO
// 右环岛: 入口开口在右(岛侧), 出口开口在左(外沿); 左环岛镜像.
uint8  track_ring_phase = TRACK_RING_NONE;
int8   track_ring_dir   = TRACK_RING_DIR_DEFAULT;
track_corner_struct track_corner_low_l, track_corner_low_r;
track_corner_struct track_corner_mid_l, track_corner_mid_r;
track_corner_struct track_corner_up_l,  track_corner_up_r;
uint8  track_ring_gap_len_l  = 0;
uint8  track_ring_gap_len_r  = 0;
uint8  track_ring_gap_open_l = 0;
uint8  track_ring_gap_open_r = 0;

static int16  track_ring_row_shift = 0;         // 串口 ',' '.' 调: 开口/状态行号整体提前/推迟(px)
static uint32 track_ring_phase_ms  = 0;         // 进入当前状态的时刻
static uint32 track_ring_see_ms    = 0;         // 进入 SEE 的时刻(总超时用)
static uint8  track_ring_confirm   = 0;         // 连续确认帧数
static uint8  track_running        = 0;         // 只在 RUN 时推进状态机(停车不误判)
static uint8  track_ring_gap_gone  = 0;         // 入环开口消失的连续帧数

void track_set_running (uint8 running)
{
    if((0U != running) && (0U == track_running))
    {
        /* V5.16: 每次发车都从干净的元素状态开始. 否则上次停在环内时 s_rings/相位会留着,
           新一次发车会带着 INSIDE 的转向偏置跑, 还会用旧相位去判 EXIT1.
           (2026-12-04 实车: 13:04:26 重启后 3 帧就假进 EXIT1/EXIT2) */
        track_ring_reset();
        track_cross_reset();
        element_ref_init();
    }
    track_running = running;
}

void track_ring_reset (void)
{
    track_ring_phase     = TRACK_RING_NONE;
    track_ring_phase_ms  = 0;
    track_ring_see_ms    = 0;
    track_ring_confirm   = 0;
    track_ring_gap_gone  = 0;
    track_corner_low_l.found = 0; track_corner_low_r.found = 0;
    track_corner_mid_l.found = 0; track_corner_mid_r.found = 0;
    track_corner_up_l.found  = 0; track_corner_up_r.found  = 0;
    track_ring_gap_len_l  = 0;
    track_ring_gap_len_r  = 0;
    track_ring_gap_open_l = 0;
    track_ring_gap_open_r = 0;
}

void track_ring_set_dir (int8 dir)   { track_ring_dir = (dir >= 0) ? 1 : -1; }
int8 track_ring_get_dir (void)       { return track_ring_dir; }
void track_ring_adjust_row_shift (int16 dir)
{
    track_ring_row_shift = (int16)(track_ring_row_shift + dir * 2);
    if(track_ring_row_shift >  8) { track_ring_row_shift =  8; }
    if(track_ring_row_shift < -8) { track_ring_row_shift = -8; }
}
int16 track_ring_get_row_shift (void) { return track_ring_row_shift; }

static int16 track_ring_row (int16 base_row)
{
    return (int16)(base_row + track_ring_row_shift);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     单侧边线"开口"扫描 + 中拐点(鼓包, 诊断用)
// 参数说明     e       边线数组(track_left 或 track_right)
//              src     该侧边线来源(1=实测, 0=无效, 2=贴边, 3=外推)
//              low     开口下沿(近角), 开口连到底部时无
//              mid     中拐点(边线极值鼓包)
//              up      开口上沿(远角)
//              gap_len 开口行数(0=没有开口)
//              gap_open 1 = 开口连到搜索区间近端(没有下沿) => 车已到环岛口
//-------------------------------------------------------------------------------------------------------------------
static void track_ring_corner_side (const uint8 *e, const uint8 *src,
                                    track_corner_struct *low,
                                    track_corner_struct *mid,
                                    track_corner_struct *up,
                                    uint8 *gap_len,
                                    uint8 *gap_open)
{
    int16 y;
    int16 s = -1;
    int16 best_len = 0, best_up_row = -1, best_low_row = -1;
    int16 vmin = 255, vmax = 0;
    int16 ymin = -1, ymax = -1;
    int16 first_v = -1, last_v = -1;

    low->found = 0; low->row = 0; low->x = 0;
    mid->found = 0; mid->row = 0; mid->x = 0;
    up->found  = 0; up->row  = 0; up->x  = 0;
    *gap_len  = 0;
    *gap_open = 0;

    // ---- 开口扫描: [ROW_MIN, ROW_MAX] 内最长的连续非实测行段 ----
    for(y = TRACK_CORNER_ROW_MIN; y <= TRACK_CORNER_ROW_MAX; y ++)
    {
        if(TRACK_EDGE_MEASURED != src[y])
        {
            if(s < 0) { s = y; }
            if(y == TRACK_CORNER_ROW_MAX)
            {
                // 开口一直连到近端: 没有下沿 => 车已到环岛口
                int16 ln = (int16)(y - s + 1);
                if((ln >= TRACK_CORNER_GAP_MIN) && (ln <= TRACK_CORNER_GAP_OPEN_MAX) &&
                   (ln > best_len) && (s > TRACK_CORNER_ROW_MIN) &&
                   ((s - 1) <= TRACK_CORNER_GAP_OPEN_TOP))
                {
                    best_len     = ln;
                    best_up_row  = (int16)(s - 1);
                    best_low_row = -1;
                }
                s = -1;
            }
        }
        else
        {
            if(s >= 0)
            {
                int16 ln = (int16)(y - s);
                if((ln >= TRACK_CORNER_GAP_MIN) && (ln <= TRACK_CORNER_GAP_MAX) &&
                   (ln > best_len) && (s > TRACK_CORNER_ROW_MIN))
                {
                    best_len     = ln;
                    best_up_row  = (int16)(s - 1);
                    best_low_row = y;
                }
                s = -1;
            }
        }
    }
    if(best_len > 0)
    {
        up->found = 1;
        up->row   = (uint8)best_up_row;
        up->x     = e[best_up_row];
        *gap_len  = (uint8)best_len;
        if(best_low_row >= 0)
        {
            low->found = 1;
            low->row   = (uint8)best_low_row;
            low->x     = e[best_low_row];
        }
        else
        {
            *gap_open = 1;
        }
    }

    // ---- 中拐点(鼓包) 只做诊断/备用 ----
    for(y = TRACK_CORNER_ROW_MIN; y <= TRACK_CORNER_ROW_MAX; y ++)
    {
        int16 v;
        if(TRACK_EDGE_MEASURED != src[y]) { continue; }
        v = (int16)e[y];
        if(first_v < 0) { first_v = v; }
        last_v = v;
        if(v < vmin) { vmin = v; ymin = y; }
        if(v > vmax) { vmax = v; ymax = y; }
    }
    if((ymin >= 0) && (first_v >= 0))
    {
        int16 ref_lo = (first_v < last_v) ? first_v : last_v;
        int16 ref_hi = (first_v > last_v) ? first_v : last_v;
        int16 prom_valley = (int16)(ref_lo - vmin);
        int16 prom_peak   = (int16)(vmax - ref_hi);
        if((prom_peak >= prom_valley) && (prom_peak >= TRACK_CORNER_MID_PROM))
        {
            mid->found = 1; mid->row = (uint8)ymax; mid->x = (uint8)vmax;
        }
        else if(prom_valley >= TRACK_CORNER_MID_PROM)
        {
            mid->found = 1; mid->row = (uint8)ymin; mid->x = (uint8)vmin;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     拉线: 从 (row_a, x_a) 到 (row_b, x_b) 画直线写进 track_mid_fixed[]
// 备注信息     覆盖区间 = [row_a-UP_ROWS, row_b]; 端点已按 PULL_*_BIAS 内缩(往开口侧偏).
//-------------------------------------------------------------------------------------------------------------------
static void track_ring_pull_line (int16 row_a, int16 x_a, int16 row_b, int16 x_b)
{
    int16 y, r0, r1, den;

    if(row_a == row_b) { return; }
    den = (int16)(row_b - row_a);
    if(row_a < row_b) { r0 = row_a; r1 = row_b; }
    else              { r0 = row_b; r1 = row_a; }
    r0 = (int16)(r0 - TRACK_RING_PULL_UP_ROWS);
    if(r0 < TRACK_ROI_TOP) { r0 = TRACK_ROI_TOP; }
    if(r1 > (TRACK_H - 1)) { r1 = TRACK_H - 1; }
    if(r1 <= r0) { return; }
    for(y = r0; y <= r1; y ++)
    {
        int16 v = (int16)(x_a + (int16)(((int32)(x_b - x_a) * (int32)(y - row_a)) / den));
        if(v < 0) { v = 0; }
        if(v > (TRACK_W - 1)) { v = TRACK_W - 1; }
        track_mid_fixed[y]  = (uint8)v;
        track_mid_src[y]    = TRACK_MID_SINGLE_ESTIMATED;
        track_edge_valid[y] = 1;
        track_mid_filled[y] = 1;                      // K8: 环岛拉线 -> 标记为补线, 曲率不采信
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     找拉线的下方锚点(就近一个"双边实测"的可信中线上)
//-------------------------------------------------------------------------------------------------------------------
static int16 track_ring_anchor_row (int16 from_row, int16 *x_out)
{
    int16 y;
    for(y = (int16)(from_row + 2); y < (TRACK_H - 1); y ++)
    {
        if((TRACK_MID_BOTH_MEASURED == track_mid_src[y]) && track_edge_valid[y])
        {
            *x_out = (int16)track_mid_fixed[y];
            return y;
        }
    }
    *x_out = (int16)(TRACK_W / 2);
    return (int16)(TRACK_H - 8);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     环岛状态机
// 备注信息     右环岛: 岛侧=右边线(入环开口), 出口侧=左边线(出环开口); 左环岛镜像.
//-------------------------------------------------------------------------------------------------------------------
static void track_ring_state_machine (void)
{
    uint32 now = system_tick_ms;
    track_corner_struct *island_up, *outer_up;
    uint8 island_gap, island_open, outer_gap, outer_open, outer_len;
    int16 y_anchor, x_anchor, x_corner;

    if(track_ring_dir >= 0)      // 右环岛: 岛在右侧, 出口开口在左边线
    {
        island_up   = &track_corner_up_r;
        island_gap  = track_ring_gap_len_r;
        island_open = track_ring_gap_open_r;
        outer_up    = &track_corner_up_l;
        outer_gap   = track_ring_gap_len_l;
        outer_open  = track_ring_gap_open_l;
        outer_len   = track_ring_gap_len_l;
    }
    else                          // 左环岛镜像
    {
        island_up   = &track_corner_up_l;
        island_gap  = track_ring_gap_len_l;
        island_open = track_ring_gap_open_l;
        outer_up    = &track_corner_up_r;
        outer_gap   = track_ring_gap_len_r;
        outer_open  = track_ring_gap_open_r;
        outer_len   = track_ring_gap_len_r;
    }

    switch(track_ring_phase)
    {
        case TRACK_RING_NONE:
        default:
            if(0 != island_gap) { track_ring_confirm ++; }
            else                { track_ring_confirm = 0; }
            if(track_ring_confirm >= TRACK_RING_CONFIRM_FRAMES)
            {
                track_ring_phase    = TRACK_RING_SEE;
                track_ring_see_ms   = now;
                track_ring_phase_ms = now;
                track_ring_confirm  = 0;
            }
            break;

        case TRACK_RING_SEE:
            // 看见环岛入口: 先直行, 等开口上沿靠近再拉线
            track_ring_phase    = TRACK_RING_STRAIGHT;
            track_ring_phase_ms = now;
            break;

        case TRACK_RING_STRAIGHT:
            if((0 != island_gap) &&
               ((island_up->row >= (uint8)track_ring_row(TRACK_RING_ENTER_ROW)) || (0 != island_open)))
            {
                track_ring_phase    = TRACK_RING_ENTER;
                track_ring_phase_ms = now;
            }
            else if((now - track_ring_phase_ms) > TRACK_RING_ENTER_TIMEOUT_MS)
            {
                track_ring_phase    = TRACK_RING_ENTER;
                track_ring_phase_ms = now;
            }
            break;

        case TRACK_RING_ENTER:
        {
            // 拉线入环: 从开口上沿往岛侧内缩 PULL_ENTER_BIAS, 拉到下方可信中线
            if(0 != island_gap)
            {
                x_corner = (track_ring_dir >= 0) ?
                           (int16)((int16)island_up->x - (int16)TRACK_RING_PULL_ENTER_BIAS) :
                           (int16)((int16)island_up->x + (int16)TRACK_RING_PULL_ENTER_BIAS);
                y_anchor = track_ring_anchor_row((int16)island_up->row, &x_anchor);
                track_ring_pull_line((int16)island_up->row, x_corner, y_anchor, x_anchor);
                track_ring_gap_gone = 0;
            }
            else
            {
                track_ring_gap_gone ++;
            }
            if((track_ring_gap_gone >= TRACK_RING_CONFIRM_FRAMES) ||
               ((0 != island_gap) && (island_up->row >= (uint8)track_ring_row(TRACK_RING_INNER_ROW))) ||
               ((now - track_ring_phase_ms) > TRACK_RING_ENTER_TIMEOUT_MS))
            {
                track_ring_phase    = TRACK_RING_INNER;
                track_ring_phase_ms = now;
                track_ring_confirm  = 0;        /* 环内确认计数从 0 开始, 防提前判出环 */
            }
            break;
        }

        case TRACK_RING_INNER:
            // 环内不补线: 交给现有单边补线; 等外沿(出口侧)出现开口
            if((0 != outer_gap) && (0 == outer_open) && (outer_len >= TRACK_RING_EXIT_GAP_MIN))
            {
                track_ring_confirm ++;
            }
            else
            {
                track_ring_confirm = 0;
            }
            if((track_ring_confirm >= TRACK_RING_CONFIRM_FRAMES) &&
               ((now - track_ring_phase_ms) >= TRACK_RING_INNER_MIN_MS) &&
               (outer_up->row >= (uint8)track_ring_row(TRACK_RING_EXIT_ROW)))
            {
                track_ring_phase    = TRACK_RING_EXIT;
                track_ring_phase_ms = now;
            }
            else if((now - track_ring_see_ms) > TRACK_RING_TIMEOUT_MS)
            {
                track_ring_phase    = TRACK_RING_ALIGN;
                track_ring_phase_ms = now;
            }
            break;

        case TRACK_RING_EXIT:
            // 拉线出环: 从出口开口上沿往出口侧内缩 PULL_EXIT_BIAS, 往出口方向拉
            if(0 != outer_gap)
            {
                x_corner = (track_ring_dir >= 0) ?
                           (int16)((int16)outer_up->x + (int16)TRACK_RING_PULL_EXIT_BIAS) :
                           (int16)((int16)outer_up->x - (int16)TRACK_RING_PULL_EXIT_BIAS);
                y_anchor = track_ring_anchor_row((int16)outer_up->row, &x_anchor);
                track_ring_pull_line((int16)outer_up->row, x_corner, y_anchor, x_anchor);
                if(outer_up->row < (uint8)track_ring_row(TRACK_RING_ALIGN_ROW))
                {
                    track_ring_phase    = TRACK_RING_ALIGN;
                    track_ring_phase_ms = now;
                }
            }
            else
            {
                track_ring_phase    = TRACK_RING_ALIGN;
                track_ring_phase_ms = now;
            }
            break;

        case TRACK_RING_ALIGN:
            // 出环后摆正: 开口还在就继续拉过渡线, 400 ms 或中线恢复双边后交回循迹
            if(0 != outer_gap)
            {
                x_corner = (track_ring_dir >= 0) ?
                           (int16)((int16)outer_up->x + (int16)TRACK_RING_PULL_EXIT_BIAS) :
                           (int16)((int16)outer_up->x - (int16)TRACK_RING_PULL_EXIT_BIAS);
                y_anchor = track_ring_anchor_row((int16)outer_up->row, &x_anchor);
                track_ring_pull_line((int16)outer_up->row, x_corner, y_anchor, x_anchor);
            }
            if(((now - track_ring_phase_ms) > 400U) ||
               ((0 == outer_gap) &&
                (TRACK_MID_BOTH_MEASURED == track_mid_src[track_lookahead_row])))
            {
                track_ring_phase    = TRACK_RING_GO;
                track_ring_phase_ms = now;
            }
            break;

        case TRACK_RING_GO:
            if(TRACK_MID_BOTH_MEASURED == track_mid_src[track_lookahead_row])
            {
                track_ring_phase = TRACK_RING_NONE;
            }
            else if((now - track_ring_phase_ms) > 700U)
            {
                track_ring_phase = TRACK_RING_NONE;
            }
            break;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     环岛处理入口(每帧, 在 track_complete 之后调用)
// 备注信息     IDLE/停车时只更新诊断量, 不推进状态机、不拉线, 防止停车时误判.
//-------------------------------------------------------------------------------------------------------------------
static void track_ring_process (void)
{
    track_ring_corner_side(track_left, track_left_src,
                           &track_corner_low_l, &track_corner_mid_l, &track_corner_up_l,
                           &track_ring_gap_len_l, &track_ring_gap_open_l);
    track_ring_corner_side(track_right, track_right_src,
                           &track_corner_low_r, &track_corner_mid_r, &track_corner_up_r,
                           &track_ring_gap_len_r, &track_ring_gap_open_r);

    if(0 == track_running)
    {
        track_ring_reset();
        return;
    }
#if TRACK_RING_ENABLE
    track_ring_state_machine();
#else
    // V5.4.6: 状态机隔离. 拐点/开口诊断量照常算(日志 ring_up/ring_gap 仍然有效).
    //   仍然调用一次状态机, 只是每帧把相位打回 NONE: 这样拉线/摆正/入环永远进不去,
    //   而 track_ring_pull_line / anchor_row 等静态函数保持被引用, 不产生 unreferenced 警告.
    track_ring_state_machine();
    track_ring_phase    = TRACK_RING_NONE;
    track_ring_phase_ms = system_tick_ms;
    track_ring_confirm  = 0;
    track_ring_gap_gone = 0;
#endif
}

//====================================================V5.7 十字（主动重建）==============================================
// 三个函数:
//   track_cross_scan()    逐行分类 + 找口部 + 拟合入口/出口. 必须在 track_complete() 之前跑 ——
//                         那时边线还是"实测/贴边/断线"三态, 补线合成的 EXTRAPOLATED 还没出现.
//   track_cross_build()   用存下来的入口/出口参数算三次 Hermite, 写进 track_mid_fixed[].
//   track_cross_process() 状态机 NONE -> RUN -> EXIT -> NONE.
// 行号方向: y 越大越近(车头方向), 所以"从近往远扫"是 y 从大到小.
#define TRACK_CROSS_CLS_OK      (0U)
#define TRACK_CROSS_CLS_OPEN    (1U)
#define TRACK_CROSS_CLS_OTHER   (2U)

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字复位
//-------------------------------------------------------------------------------------------------------------------
void track_cross_reset (void)
{
    track_cross_phase      = TRACK_CROSS_NONE;
    track_cross_type       = TRACK_CROSS_TYPE_NONE;
    track_cross_gap_lo     = 255U;
    track_cross_gap_len    = 0;
    track_cross_gap_hi     = 255U;
    track_cross_exit_row   = 255U;
    track_cross_slope      = 0;
    track_cross_path_rows  = 0;
    track_cross_ok_below   = 0;
    track_cross_entry_ok   = 0;
    track_cross_exit_found = 0;
    track_cross_confirm    = 0;
    track_cross_clear      = 0;
    track_cross_exit_cnt   = 0;
    track_cross_last_valid = 0;
    track_cross_state_ms   = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     该行能不能当"可信入口/出口"
// 备注信息     四个条件: 实测存在 / 两边都不贴边 / 宽度没超过模型 125% / 在 ROI 内.
//              和 track_cross_cls[] 的 OK 是同一套判据(只是这里可以查 band 外的行).
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_row_class (int16 y)
{
    int16  span;
    uint16 w_model;
    uint16 w;
    uint8  l_clip;
    uint8  r_clip;

    if((y < (int16)TRACK_ROI_TOP) || (y >= (int16)TRACK_H))       { return (uint8)TRACK_CROSS_CLS_OTHER; }
    if(TRACK_MID_WHITEOUT == track_mid_src[y])                   { return (uint8)TRACK_CROSS_CLS_OPEN; }
    if(0 == track_edge_valid[y])                                 { return (uint8)TRACK_CROSS_CLS_OTHER; }

    l_clip = (uint8)(track_left[y] <= 1);
    r_clip = (uint8)(track_right[y] >= (TRACK_W - 2));
    w      = (uint16)(track_right[y] - track_left[y]);

    span = (int16)(y - (int16)TRACK_W_VVP);
    if(span < TRACK_W_SPAN_MIN) { span = (int16)TRACK_W_SPAN_MIN; }
    w_model = (uint16)(((uint32)track_w_a_milli * (uint16)span) / 1000U);
    if(0 == w_model) { w_model = 1U; }

    if((0 == l_clip) && (0 == r_clip))
    {
        return (uint8)(((uint32)w * 100U >= (uint32)w_model * (uint16)TRACK_OPEN_WIDE_PCT)
                       ? TRACK_CROSS_CLS_OPEN : TRACK_CROSS_CLS_OK);
    }
    if((0 != l_clip) && (0 != r_clip))
    {
        return (uint8)TRACK_CROSS_CLS_OPEN;                     // 两边都贴边: 对称张开
    }

    // 单边贴边: 只有"宽到 150% 以上"才算张开(丁字路口/横向支路), 否则按弯道处理.
    return (uint8)(((uint32)w * 100U >= (uint32)w_model * (uint16)TRACK_CROSS_SINGLE_OPEN_PCT)
                   ? TRACK_CROSS_CLS_OPEN : TRACK_CROSS_CLS_OTHER);
}

static uint8 track_cross_row_ok (int16 y)
{
    return (uint8)((uint8)TRACK_CROSS_CLS_OK == track_cross_row_class(y));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     沿某个方向取 max_n 行里所有"可信行"的中心
// 参数说明     step             +1 = 往近端(行号变大), -1 = 往远端(行号变小)
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_mean_ok (int16 y0, int16 step, uint8 max_n,
                                  int16 *x_mean, int16 *y_mean, uint8 *n_out)
{
    int16 y;
    int16 i;
    int32 sx = 0;
    int32 sy = 0;
    uint8 n = 0;

    for(i = 1; i <= (int16)max_n; i ++)
    {
        y = (int16)(y0 + (i * step));
        if((y < (int16)TRACK_ROI_TOP) || (y >= (int16)TRACK_H)) { break; }
        if(0 == track_cross_row_ok(y)) { continue; }
        sx += (int32)track_mid_fixed[y];
        sy += (int32)y;
        n ++;
    }
    if(0 == n) { return 0; }

    *x_mean = (int16)((sx + (int32)(n >> 1)) / (int32)n);
    *y_mean = (int16)((sy + (int32)(n >> 1)) / (int32)n);
    *n_out  = n;
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在 y0 处的斜率(dx/dy, px/行), 正 = x 随 y 变大而变大
// 备注信息     用"两端均值差 / 行距"而不是最小二乘: 6 行以内两者等价, 但整数运算不会溢出.
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_slope_at (int16 y0, int16 step, uint8 max_n, int16 *s_out)
{
    int16 x_mean = 0;
    int16 y_mean = 0;
    int16 dy;
    int32 num;
    int32 s;
    uint8 n = 0;

    if(0 == track_cross_mean_ok(y0, step, max_n, &x_mean, &y_mean, &n)) { return 0; }
    if(n < 2U) { return 0; }

    dy = (int16)(y0 - y_mean);
    if(0 == dy) { return 0; }
    num = (int32)track_mid_fixed[y0] - (int32)x_mean;
    s   = (num * 1000) / (int32)dy;                         // 0.001 px/行

    if(s >  (int32)TRACK_CROSS_SLOPE_LIMIT) { s =  (int32)TRACK_CROSS_SLOPE_LIMIT; }
    if(s < -(int32)TRACK_CROSS_SLOPE_LIMIT) { s = -(int32)TRACK_CROSS_SLOPE_LIMIT; }

    *s_out = (int16)s;
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字几何扫描(每帧一次, 在 track_complete() 之前)
// 备注信息     输出: 口部下沿/上沿/长度, 入口锚点(y/x/斜率), 出口锚点(y/x/斜率), 正入/斜入.
//              单边贴边不算开口 —— 这是十字和"急弯/180"的唯一分界: 弯道只有一边出画面,
//              十字是两边对称张开(两边都贴边 / 两边都没贴边但超宽 / 整行全白).
//-------------------------------------------------------------------------------------------------------------------
static void track_cross_scan (void)
{
    int16 y;
    uint8 run_lo;
    uint8 run_hi;
    uint8 run_len;
    uint8 found_lo  = 255U;
    uint8 found_hi  = 255U;
    uint8 found_len = 0;
    uint8 ok_below  = 0;
    int16 y_entry   = -1;
    int16 y_exit    = -1;
    int16 x_entry   = TRACK_W / 2;
    int16 x_exit    = TRACK_W / 2;
    int16 s_entry   = 0;
    int16 s_exit    = 0;
    uint8 exit_found = 0;

    track_cross_gap_lo     = 255U;
    track_cross_gap_len    = 0;
    track_cross_gap_hi     = 255U;
    track_cross_exit_row   = 255U;
    track_cross_ok_below   = 0;
    track_cross_entry_ok   = 0;
    track_cross_exit_found = 0;
    track_cross_path_rows  = 0;
    track_cross_type       = TRACK_CROSS_TYPE_NONE;

    // V5.13: 关掉接管时扫描照常跑, 只写诊断量; 接管闸门在 track_cross_process().
    //   这样主动重建关掉时, CSV 里仍能看到检测器对直道/弯道的原始判决.

    for(y = 0; y < (int16)TRACK_H; y ++)
    {
        track_cross_cls[y] = (uint8)TRACK_CROSS_CLS_OTHER;
    }

    for(y = (int16)TRACK_CROSS_ROW_LO; y <= (int16)TRACK_CROSS_ROW_HI; y ++)
    {
        track_cross_cls[y] = track_cross_row_class(y);
    }

    // 从近端往远端找第一段够长的连续 OPEN
    y = (int16)TRACK_CROSS_ROW_HI;
    while(y >= (int16)TRACK_CROSS_ROW_LO)
    {
        if((uint8)TRACK_CROSS_CLS_OPEN != track_cross_cls[y])
        {
            y --;
            continue;
        }
        run_lo = (uint8)y;
        run_hi = (uint8)y;
        while((run_hi > (uint8)TRACK_CROSS_ROW_LO) &&
              ((uint8)TRACK_CROSS_CLS_OPEN == track_cross_cls[(int16)run_hi - 1]))
        {
            run_hi --;
        }
        run_len = (uint8)((int16)run_lo - (int16)run_hi + 1);
        if(run_len >= (uint8)TRACK_CROSS_GAP_MIN)
        {
            found_lo  = run_lo;
            found_hi  = run_hi;
            found_len = run_len;
            break;
        }
        y = (int16)run_hi - 1;
    }

    if(0 == found_len)
    {
        return;
    }

    track_cross_gap_lo  = found_lo;
    track_cross_gap_hi  = found_hi;
    track_cross_gap_len = found_len;

    // 口部下方 OK 行数: 判断"车还在外面", 不是已经压到口上了.
    // V5.7.1: 改成"窗口内计数"而不是"要求连续" —— 路口里偶尔插一行反光/贴边就把连续段清零,
    //   实测 data/1130,v57 里 ok_below 因此长期为 0, 状态机起不来.
    for(y = (int16)found_lo + 1;
        (y <= (int16)found_lo + (int16)TRACK_CROSS_OK_BELOW_SPAN) &&
        (y <= (int16)TRACK_CROSS_TRUST_ROW_HI); y ++)
    {
        if(track_cross_row_ok(y)) { ok_below ++; }
    }
    track_cross_ok_below = ok_below;

    // 入口锚点: 口部下沿往下最近的一行 OK
    for(y = (int16)found_lo + 1; y <= (int16)TRACK_CROSS_TRUST_ROW_HI; y ++)
    {
        if(track_cross_row_ok(y))
        {
            y_entry = y;
            break;
        }
    }
    if(y_entry < 0)
    {
        return;                                             // 没有可信入口, 不接管
    }
    x_entry = (int16)track_mid_fixed[y_entry];
    if(0 == track_cross_slope_at(y_entry, (int16)1, (uint8)TRACK_CROSS_FIT_ROWS, &s_entry))
    {
        s_entry = 0;                                        // 斜率拿不到就当直行
    }

    // 出口锚点: 口部上沿往上最近的一行 OK
    for(y = (int16)found_hi - 1; y >= (int16)TRACK_CROSS_ROW_LO; y --)
    {
        if(track_cross_row_ok(y))
        {
            y_exit = y;
            break;
        }
    }
    if((y_exit >= 0) && (0 != track_cross_slope_at(y_exit, (int16)-1,
                                                  (uint8)TRACK_CROSS_EXIT_FIT_ROWS, &s_exit)))
    {
        x_exit     = (int16)track_mid_fixed[y_exit];
        exit_found = 1;
    }
    else
    {
        y_exit = (int16)TRACK_CROSS_ROW_LO;                 // 虚拟出口: 落在 band 下界
        s_exit = s_entry;
    }

    track_cross_entry_ok    = 1;
    track_cross_y_entry     = y_entry;
    track_cross_x_entry     = x_entry;
    track_cross_slope_entry = s_entry;
    track_cross_exit_found  = exit_found;
    track_cross_y_exit      = y_exit;
    track_cross_x_exit      = x_exit;
    track_cross_slope_exit  = s_exit;
    track_cross_slope       = s_entry;

    // 斜入判定: 入口有斜率, 或者出口中心明显偏离入口延长线
    track_cross_type = TRACK_CROSS_TYPE_STRAIGHT;
    if((s_entry >= TRACK_CROSS_OBLIQUE_SLOPE) || (s_entry <= -TRACK_CROSS_OBLIQUE_SLOPE))
    {
        track_cross_type = TRACK_CROSS_TYPE_OBLIQUE;
    }
    else if(0 != exit_found)
    {
        int16 span0 = (int16)(y_entry - y_exit);
        int16 pred  = (int16)(x_entry - (int16)(((int32)s_entry * (int32)span0) / 1000));
        int16 diff  = (int16)(x_exit - pred);

        if((diff >= TRACK_CROSS_OBLIQUE_OFFSET) || (diff <= -TRACK_CROSS_OBLIQUE_OFFSET))
        {
            track_cross_type = TRACK_CROSS_TYPE_OBLIQUE;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     生成穿越路径并写进 track_mid_fixed[]
// 备注信息     三次 Hermite: 入口 (x_e, 切线) -> 出口 (x_x, 切线), 位置与切线都连续.
//              出口不可见时退化成"按入口斜率直行", 并把横向偏移限幅在 TRACK_CROSS_MAX_DRIFT.
//              路径行标 TRACK_MID_ELEMENT: 控制层当可信中线, 宽度模型/曲率/单边跟随都不采信.
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_build (void)
{
    int16 y;
    int16 span;
    int32 m0;
    int32 m1;
    int16 x_exit;
    int16 t;
    int16 t2;
    int16 t3;
    int16 h00;
    int16 h10;
    int16 h01;
    int16 h11;
    int32 acc;
    int16 x;
    int16 prev;
    uint8 rows = 0;
    uint8 exit_found;

    track_cross_path_rows = 0;
    track_cross_exit_row  = 255U;

    if(0 == track_cross_entry_ok) { return 0; }

    span = (int16)(track_cross_y_entry - track_cross_y_exit);
    if(span < 2) { return 0; }

    m0 = -(((int32)track_cross_slope_entry * (int32)span) / 1000);   // d(tau=0) 处的切线量(px)
    exit_found = track_cross_exit_found;
    x_exit     = track_cross_x_exit;

    if(0 != exit_found)
    {
        int16 dx = (int16)(x_exit - track_cross_x_entry);

        if((dx > 100) || (dx < -100))
        {
            exit_found = 0;                                 // 抓到别的白块了, 退回直行
        }
    }

    if(0 != exit_found)
    {
        m1 = -(((int32)track_cross_slope_exit * (int32)span) / 1000);
        track_cross_exit_row = (uint8)track_cross_y_exit;
    }
    else
    {
        int32 xv  = (int32)track_cross_x_entry + m0;
        int32 lim = (int32)TRACK_CROSS_MAX_DRIFT;

        if((xv - (int32)track_cross_x_entry) >  lim) { xv = (int32)track_cross_x_entry + lim; }
        if((xv - (int32)track_cross_x_entry) < -lim) { xv = (int32)track_cross_x_entry - lim; }
        x_exit = (int16)xv;
        m1     = (int32)x_exit - (int32)track_cross_x_entry; // 直线: 切线量 = 总位移
    }

    prev = track_cross_x_entry;

    for(y = track_cross_y_entry; y >= track_cross_y_exit; y --)
    {
        t  = (int16)(((int32)(track_cross_y_entry - y) * 1000) / (int32)span);
        t2 = (int16)(((int32)t * (int32)t) / 1000);
        t3 = (int16)(((int32)t2 * (int32)t) / 1000);

        h00 = (int16)(1000 - (3 * t2) + (2 * t3));
        h10 = (int16)(t - (2 * t2) + t3);
        h01 = (int16)((3 * t2) - (2 * t3));
        h11 = (int16)(t3 - t2);

        acc = ((int32)h00 * (int32)track_cross_x_entry)
            + ((int32)h10 * m0)
            + ((int32)h01 * (int32)x_exit)
            + ((int32)h11 * m1);
        if(acc >= 0) { acc = (acc + 500) / 1000; }
        else         { acc = (acc - 500) / 1000; }
        x = (int16)acc;

        if(x < 1)             { x = 1; }
        if(x > (TRACK_W - 2)) { x = TRACK_W - 2; }

        // 行间限幅(保险): 三次曲线本身连续, 这里只挡入口锚点噪声带出来的台阶
        if((x - prev) >  TRACK_MID_STEP) { x = (int16)(prev + TRACK_MID_STEP); }
        if((x - prev) < -TRACK_MID_STEP) { x = (int16)(prev - TRACK_MID_STEP); }
        prev = x;

        track_mid_fixed[y]       = (uint8)x;
        track_mid_src[y]         = TRACK_MID_ELEMENT;
        track_cross_last_path[y] = x;
        rows ++;
    }

    // V5.7.4: 从入口锚点继续往近端(画面下沿)延伸同一条直线.
    //   控制器只读一行(默认第 59 行), 而开口常常整个落在它上方; 白区盖住哪一行,
    //   哪一行就必须有"画的路", 否则那一行还是 WHITEOUT, dev 只能走"丢了就归零"的兜底.
    //   延伸用入口斜率(单位 0.001 px/行), 累计器里保留小数, 不会因为取整变成死直线.
    {
        int32 acc = 0;

        prev = (int16)track_mid_fixed[track_cross_y_entry];
        for(y = (int16)(track_cross_y_entry + 1); y < (int16)TRACK_H; y ++)
        {
            acc += (int32)track_cross_slope_entry;
            x = (int16)((int32)track_cross_x_entry +
                        ((acc >= 0) ? ((acc + 500) / 1000) : ((acc - 500) / 1000)));
            if(x < 1)                        { x = 1; }
            if(x > (int16)(TRACK_W - 2))     { x = (int16)(TRACK_W - 2); }
            if((x - prev) >  TRACK_MID_STEP) { x = (int16)(prev + TRACK_MID_STEP); }
            if((x - prev) < -TRACK_MID_STEP) { x = (int16)(prev - TRACK_MID_STEP); }
            prev = x;

            track_mid_fixed[y]       = (uint8)x;
            track_mid_src[y]         = TRACK_MID_ELEMENT;
            track_cross_last_path[y] = x;
            rows ++;
        }
    }

    track_cross_last_lo    = (uint8)track_cross_y_exit;
    track_cross_last_hi    = (uint8)(TRACK_H - 1);
    track_cross_last_valid = (uint8)((rows > 0U) ? 1U : 0U);
    track_cross_path_rows  = rows;
    return (uint8)((rows > 0U) ? 1U : 0U);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字状态机 + 退出融合(每帧一次, 在 track_smooth_mid() 之后)
// 备注信息     放在平滑之后: 元素路径是"算出来的"不是"测出来的", 不需要再被 3 行中值滤波改形,
//              但要保证后面的 resample / 曲率 / 偏差 都用这条最终路径.
//-------------------------------------------------------------------------------------------------------------------
static void track_cross_process (void)
{
    uint32 now = system_tick_ms;
    uint8  seen;

    if(0 == TRACK_CROSS_ENABLE)
    {
        // V5.13: 与环岛状态机同一套做法 —— 观测量照留, 相位每帧打回 NONE,
        //   永不调用 track_cross_build(), 也就永不会覆盖 track_mid_fixed[].
        track_cross_phase      = TRACK_CROSS_NONE;
        track_cross_path_rows  = 0;
        track_cross_last_valid = 0;
        return;
    }
    if(0 == track_running)
    {
        track_cross_reset();                                // 停车不接管, 也不误判
        return;
    }
    if(TRACK_RING_NONE != track_ring_phase)
    {
        track_cross_reset();                                // 环岛优先, 两者不能同时接管
        return;
    }

    // V5.7.4: 进 RUN 的条件 = "脚下的路是好的, 前面的路张开了":
    //   开口够长 + 入口锚点成立 + 近端这一帧还没有张开(open_near == 0, 说明车还在口外)
    //   + 宽度模型这帧有支撑(w_fit). 11-30/12-01 两份日志里, 这个组合只在十字接近段出现
    //   (896 帧里只有 2 段: 35 帧和 55 帧), 弯道不会满足.
    seen = (uint8)((track_cross_gap_len   >= (uint8)TRACK_CROSS_GAP_MIN) &&
                   (0 != track_cross_entry_ok) &&
                   (0 == track_open_near) &&
                   (track_debug_w_fit >= (uint8)TRACK_CROSS_FIT_MIN));

    switch(track_cross_phase)
    {
    case TRACK_CROSS_NONE:
        if((0 != seen) &&
           (track_cross_ok_below >= (uint8)TRACK_CROSS_OK_BELOW_MIN) &&
           (0 == track_overexposed))
        {
            track_cross_confirm ++;
            if(track_cross_confirm >= (uint8)TRACK_CROSS_CONFIRM_FRAMES)
            {
                track_cross_phase      = TRACK_CROSS_RUN;
                track_cross_state_ms   = now;
                track_cross_confirm    = 0;
                track_cross_clear      = 0;
                track_cross_exit_cnt   = 0;
                track_cross_last_valid = 0;
            }
        }
        else
        {
            track_cross_confirm = 0;
        }
        break;

    case TRACK_CROSS_RUN:
    {
        uint8 built = track_cross_build();

        if(0 != built)
        {
            track_cross_clear = 0;
        }
        else
        {
            uint8 y;

            // 本帧没有可信几何(白区已经把入口锚点吃掉): 把上一帧画的路原样铺回去.
            // 只要"路口还开着"就继续铺 —— 白区盖住哪一行, 哪一行就得有路, 不能一帧没锚点就交回基础中线.
            if(0 != track_cross_last_valid)
            {
                for(y = track_cross_last_lo; y <= track_cross_last_hi; y ++)
                {
                    track_mid_fixed[y] = (uint8)track_cross_last_path[y];
                    track_mid_src[y]   = TRACK_MID_ELEMENT;
                }
                track_cross_path_rows =
                    (uint8)((int16)track_cross_last_hi - (int16)track_cross_last_lo + 1);
            }
        }

        // 退出条件改成看"路口还开不开", 不再看"这一帧有没有锚点"
        if(track_open_rows >= (uint8)TRACK_CROSS_KEEP_ROWS)
        {
            track_cross_clear = 0;
        }
        else if(track_cross_clear < 255U)
        {
            track_cross_clear ++;
        }

        if((track_cross_clear >= (uint8)TRACK_CROSS_CLEAR_FRAMES) ||
           ((now - track_cross_state_ms) >= (uint32)TRACK_CROSS_MAX_MS))
        {
            track_cross_phase    = TRACK_CROSS_EXIT;
            track_cross_state_ms = now;
            track_cross_exit_cnt = (uint8)TRACK_CROSS_BLEND_FRAMES;
        }
        break;
    }

    case TRACK_CROSS_EXIT:
    default:
    {
        uint8 y;

        if(0 != track_cross_last_valid)
        {
            uint8 k = (uint8)((uint8)TRACK_CROSS_BLEND_FRAMES - track_cross_exit_cnt + 1U);

            if(k > (uint8)TRACK_CROSS_BLEND_FRAMES) { k = (uint8)TRACK_CROSS_BLEND_FRAMES; }

            for(y = track_cross_last_lo; y <= track_cross_last_hi; y ++)
            {
                int16 base = (int16)track_mid_fixed[y];
                int16 elem = track_cross_last_path[y];
                int32 out  = ((int32)elem * (int32)((uint8)TRACK_CROSS_BLEND_FRAMES - k))
                           + ((int32)base * (int32)k);
                int16 v    = (int16)(out / (int32)TRACK_CROSS_BLEND_FRAMES);

                if(v < 0)             { v = 0; }
                if(v > (TRACK_W - 1)) { v = TRACK_W - 1; }
                track_mid_fixed[y] = (uint8)v;
                track_mid_src[y]   = TRACK_MID_ELEMENT;
            }
        }

        if(track_cross_exit_cnt > 0U)
        {
            track_cross_exit_cnt --;
        }
        else
        {
            track_cross_phase = TRACK_CROSS_NONE;
        }
        break;
    }
    }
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
    track_cross_scan();                         // V5.7: 十字几何扫描. 必须在 track_complete() 之前 ——
                                                //   补线会把"断线"改写成 EXTRAPOLATED, 那之后就没法区分
                                                //   "道路张开"和"算法自己补出来的边线"了.
    track_complete();
    track_geometry_scan(track_w_a_milli);       // V5.4.4: 用本帧最终 a 再算一次, 发布给 element.c 与日志
#if TRACK_GEOM_ENABLE
    track_geom_scan();                          // V5.12: 原始白段几何特征(只观察, 不改中线/控制)
#endif
    // V5.15: 参考实现环岛（LiuSoso2007 Camera.c 移植）——必须在 track_deviation() 之前
    //   改 mid_fixed，否则补出来的中线不影响转向（旧版环岛“判对了也不拐”的根因）
    if(0 != track_running)
    {
        element_ref_process();
    }
    track_ring_process();                       // V5.4.5: 环岛拐点+状态机+拉线(只改 mid_fixed)
    track_limit_slew();
    track_smooth_mid();
    track_cross_process();                      // V5.7: 十字状态机 + 三次 Hermite 穿越路径.
                                                //   放在平滑之后: 元素路径是算出来的, 不再让中值滤波改形,
                                                //   但后面的 resample/曲率/偏差 必须都看到这条最终路径.
    track_resample();
    track_curvature_scan();                     // V5.4.6: 20 点中线 -> 曲率(给 ! 前瞻调度用)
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