/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 左右边线 -> 中线 -> 偏差 / 元素标志）
* 算法说明          见 track.h 头部注释与 视觉处理与赛道识别说明.md
********************************************************************************************************************/

#include "code/track.h"
#include "code/element_ref.h"                 // V5.15: 参考实现环岛移植
#include "code/element.h"                      /* 2026-12-08: 为了让 ELEMENT_ENABLE 在 track.c 里可见.
                                              * 不加这句 #if ELEMENT_ENABLE 会被当成 0, 环岛层被永久关掉. */
#include <string.h>
#include <math.h>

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
int16 track_trend_lag          = 0;             // [V5.33] 老定义 trend(后方两点差), 环岛窗口专用
static uint32 track_lost_since_ms = 0;          // 2026-12-08: LOST 起点(宽限用)
int16  track_fit_dev   = 0;
int16  track_fit_trend = 0;
int16  track_fit_curv  = 0;
uint8  track_fit_rows  = 0;
uint8  track_fit_rms   = 0;
uint8  track_fit_ok    = 0;
uint8  track_white_straight = 0;
uint8  track_blind          = 0;             // 2026-12-10: 前瞻行两侧都没有实测
uint8  track_far_pair       = 0;             // 2026-12-10: 对面拐点可见
static uint32 track_white_since_ms = 0;
int16  track_fit_curv_near = 0;
int16  track_fit_curv_far  = 0;
uint8  track_fit_s         = 0;
#if (0 == TRACK_FIT_ENABLE)
static uint8 track_fit_en = 0;
#else
static uint8 track_fit_en = 1;
#endif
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
uint8  track_debug_gap_fill  = 0;                   /* 2026-12-10: 本帧空档补线补了几行 */
uint8  track_debug_la_slide = 0;                  /* 2026-12-10: 本帧前瞻点往外滑了几行 */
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

// V5.19: 十字直线锁线（V5.7 的 Hermite 方案已废弃，见 docs/规划/20261204_十字_数据与修复方案.md）
static uint8  track_cross_gap_hi      = 255U;       // 白带远沿(行号小的一侧)
static uint8  track_cross_lane_below  = 0;          // 白带下方(近端)车道行数
static uint8  track_cross_lane_above  = 0;          // 白带上方(远端)车道行数
static uint32 track_cross_state_ms    = 0;          // 本次接管起点
static uint32 track_cross_cool_ms     = 0;          // 上次退出时刻(冷却)
static uint8  track_cross_confirm     = 0;          // 触发确认帧
static uint8  track_cross_clear       = 0;          // 出口确认帧
static uint8  track_cross_exit_cnt    = 0;          // 融合计数
static uint8  track_cross_covered     = 0;          // 1 = 白带已经压过前瞻行
static uint8  track_cross_enable      = TRACK_CROSS_ENABLE;   // 运行期开关(串口 '3')
static int16  track_cross_lock_x0     = 0;          // 锁线: y0 处的 x
static int16  track_cross_lock_s      = 0;          // 锁线斜率, 0.001 px/行
static uint8  track_cross_lock_y0     = 0;          // 锁线参考行(最近的车道行)
static uint8  track_cross_lock_rows   = 0;          // 参与拟合的行数
static uint8  track_cross_lock_lo     = 255U;       // 锁线覆盖到哪一行(带近沿)
static uint8  track_cross_abort       = 0;          // 退出原因: 0=正常 1=超时 2=没压到前瞻行 3=环岛接管
static uint8  track_cross_gone        = 0;          // 白带连续消失帧数
uint8 track_cross_fill_rows           = 0;          // 2026-12-10: 本帧拉满的行数
static uint8 track_cross_fill_l_ref    = 0;          // 滞回: 参照行左边界
static uint8 track_cross_fill_r_ref    = 0;          // 滞回: 参照行右边界
static uint8 track_cross_fill_y_ref    = 0;          // 滞回: 从哪一行开始填
static uint32 track_cross_ring_ms     = 0;          // 最近一次环岛激活的时刻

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

    /* 环岛窗口内不补: 环岛有 element_ref 的 Ring_Rebuild_Fill 在管中线,
     * 两条补线同时写 mid_fixed 会打架 (2026-12-10 环岛线口述的'识别了但不拐'就吃过这个亏).
     * 隔离后环岛测试条件与 V5.40 完全一致. */
    if((0 != element_ref_ring_active()) || (0U != element_ref_ring_candidate()))
    {
        return;
    }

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
        uint16 w_up;
        uint16 w_dn;
        uint16 wm_up;
        uint16 wm_dn;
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

        w_up  = (uint16)(track_right[y_up] - track_left[y_up]);
        w_dn  = (uint16)(track_right[y_dn] - track_left[y_dn]);
        wm_up = (uint16)track_half_width[y_up] * 2U;
        wm_dn = (uint16)track_half_width[y_dn] * 2U;
        if((wm_up > 0U) && (wm_dn > 0U) &&
           (((uint32)w_up * 100U < (uint32)wm_up * (uint32)TRACK_FILL_GAP_ANCHOR_PCT) ||
            ((uint32)w_dn * 100U < (uint32)wm_dn * (uint32)TRACK_FILL_GAP_ANCHOR_PCT)))
        {
            continue;                               /* 锚点只是残片, 不是正常赛道, 不补 */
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
#if (TRACK_FILL_GAP_EN > 0)
    track_debug_gap_fill = 0;
    track_fill_gap_mid();                           // 2026-12-10: 空档(黑缝/断线)补线
#endif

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
            track_debug_la_slide = 0;
            return 1;
        }
        if((d > 0) && (y2 >= TRACK_ROI_TOP) && (y2 < TRACK_H) && track_mid_observed((uint8)y2))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];      // V5.4.2 诊断
            track_debug_la_slide = 0;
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
            track_debug_la_slide = (uint8)d;
            return 1;
        }
        if((y2 >= TRACK_ROI_TOP) &&
           (TRACK_MID_BOTH_MEASURED == track_mid_src[y2]))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];
            track_debug_la_slide = (uint8)d;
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
            track_debug_la_slide = (uint8)d;
            return 1;
        }
        if((y2 >= TRACK_ROI_TOP) && (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[y2]))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];
            track_debug_la_slide = (uint8)d;
            return 1;
        }
    }
#endif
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

/* 2026-12-08: 中线整体拟合. 推导与用途见 track.h TRACK_FIT_* 注释.
 * 只用"这一行真有中线"的行 (边线实测/单边补线), 外推行和元素层画的线不参与. */
/* 2026-12-08: 一段行的最小二乘二次拟合. u = y - la, 只用真实中线行.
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

void track_fit_set_enable (uint8 en) { track_fit_en = (0 == en) ? 0 : 1; track_fit_ok = 0; }
uint8 track_fit_get_enable (void)    { return track_fit_en; }

static void track_deviation (void)
{
    /* 2026-12-10: 盲区标志: 前瞻行左、右两侧都没有实测边线(十字白区压到控制行) */
    {
        int16 la_b = (int16)track_lookahead_row;
        uint8 ok_l;
        uint8 ok_r;

        if(la_b < (int16)TRACK_LOOKAHEAD_MIN) { la_b = (int16)TRACK_LOOKAHEAD_MIN; }
        if(la_b > (int16)TRACK_LOOKAHEAD_MAX) { la_b = (int16)TRACK_LOOKAHEAD_MAX; }
        ok_l = (uint8)((0 != track_edge_valid[(uint8)la_b]) &&
                       (TRACK_EDGE_MEASURED == track_left_src[(uint8)la_b]) &&
                       (track_left[(uint8)la_b] > 2U));
        ok_r = (uint8)((0 != track_edge_valid[(uint8)la_b]) &&
                       (TRACK_EDGE_MEASURED == track_right_src[(uint8)la_b]) &&
                       (track_right[(uint8)la_b] < (TRACK_W - 3)));
        /* 2026-12-10: 判据换成"这条边像不像车道" —— 十字里前瞻行一直有实测边线,
         * 但那是白带边界, 宽度会是模型宽的 130%~160%, 所以按宽度判才抓得住. */
        {
            uint16 w_meas  = 0U;
            uint16 w_model = (uint16)((uint16)track_half_width[(uint8)la_b] * 2U);
            uint8  bad     = 0U;

            if((0 != track_edge_valid[(uint8)la_b]) &&
               (track_right[(uint8)la_b] > track_left[(uint8)la_b]))
            {
                w_meas = (uint16)(track_right[(uint8)la_b] - track_left[(uint8)la_b]);
            }
            if((0 == ok_l) && (0 == ok_r)) { bad = 1U; }
            else if((w_model > 0U) &&
                    ((uint32)w_meas * 100U > (uint32)w_model * (uint32)TRACK_BLIND_W_PCT))
            {
                bad = 1U;
            }
            /* 2026-12-10: 环岛(激活或候选)期间一律不判盲区 —— 环岛有自己的元素层,
             * 在这里再锁一层转向只会互相打架(实测环里 dev -90、turn 饱和 -252 时还在锁). */
            if((0 != element_ref_ring_active()) || (0U != element_ref_ring_candidate()))
            {
                bad = 0U;
            }
            track_blind = bad;
        }

        /* 2026-12-10: 对面拐点 = **白带上沿上方那一小段**能双侧实测.
         * 不能拿固定行窗口(20~52)判 —— 那样正常开车也有 60% 的帧成立, 没有区分度. */
        {
            int16 yf;
            uint8 n_far = 0U;

            track_far_pair = 0U;
            if((0 != track_cross_gap_len) && (track_cross_gap_hi > 18U))
            {
                for(yf = (int16)((int16)track_cross_gap_hi - 10); yf <= (int16)((int16)track_cross_gap_hi - 1); yf ++)
                {
                    if(yf < 0) { continue; }
                    if((0 != track_edge_valid[(uint8)yf]) &&
                       (TRACK_EDGE_MEASURED == track_left_src[(uint8)yf]) &&
                       (TRACK_EDGE_MEASURED == track_right_src[(uint8)yf]))
                    {
                        n_far ++;
                    }
                }
                track_far_pair = (uint8)((n_far >= 3U) ? 1U : 0U);
            }
        }
    }
    int16 la = (int16)track_lookahead_row;
    int16 near;
    int16 far_mid = TRACK_W / 2;
    int16 near_mid = TRACK_W / 2;
    int16 hw = TRACK_W / 2;
    int16 near_hw = TRACK_W / 2;
    int16 dev = track_last_good_dev;
    int16 norm = track_last_good_norm;
    int16 trend = track_last_good_trend;
    int16 trend_lag = track_last_good_trend;    // [V5.33] 老定义 trend, 不受"看前方"改写
    uint8 trend_ahead = 0;
    uint8 observation_valid = 0;
    uint8 edge_follow_valid = 0;
    int8 edge_follow_side = 0;
    uint8 edge_follow_rows = 0;
    uint32 now = system_tick_ms;
    uint8  la_ok  = 0;
    uint8  la_src = 0;

    (void)near_hw;
    track_debug_la_src = TRACK_MID_INVALID;     // V5.4.2: 每帧先清, 避免无效帧显示上一帧的旧来源
    track_fit_ok = 0;                          // 2026-12-08: 同上, 本帧没跑拟合就别留上一帧的状态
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
        trend_lag = trend;                          // [V5.33] 老定义: 后面那个点减前面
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
        }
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

            trend_lag = trend;                          // [V5.33]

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
                trend_lag = trend;                      // [V5.33]
            }
        }
    }

    /* 2026-12-08: 全白直行. 放在状态机之后做最后覆盖: 白区里 dev/trend 归零,
     * 状态保持 NORMAL(速度照走), 一旦有实测行回来立刻退出. 超过 MAX_MS 放弃. */
#if (TRACK_WHITE_STRAIGHT_EN > 0)
    {
        uint8 ws = 0;

        /* 判据要按十字的真实样子: 近处那几行还是正常赛道, 真正全白的是**前瞻带**.
         *   control_valid == 0  前瞻带里没有实测中线
         *   whiteout_rows  >= 8 整片白(把"跑飞了/全黑"排除: 那时白行是 0, 该走 LOST)
         * 再加 40 ms 连续确认, 单帧反光不生效. */
        /* [V5.40] 环岛里不许"全白直行"：环岛口就是 control_valid==0 + 一大片白,
         * 这条会把环岛里的 dev/trend 强行归零、状态钉成 NORMAL(2026-12-10 11:02 osc:
         * dev=0 / la_src=0 / path=1 / open_rows=61), 车于是直着冲出环岛口。
         * 十字仍然照旧(十字不在环岛窗口里)。 */
        if(((0 == track_control_valid) ||
            (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS)) &&
           (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 == track_overexposed) &&
           (0 != track_has_valid_path) &&
           (0 == element_ref_ring_active()) &&
           (0U == element_ref_ring_candidate()) &&
           (TRACK_CROSS_RUN != track_cross_phase) &&            /* 十字锁线优先 */
           (0U == track_cross_path_rows))
        {
            uint32 held;

            if(0 == track_white_since_ms) { track_white_since_ms = now; }
            held = now - track_white_since_ms;
            if((held >= (uint32)TRACK_WHITE_STRAIGHT_CONFIRM_MS) &&
               (held <  (uint32)TRACK_WHITE_STRAIGHT_MAX_MS)) { ws = 1; }
        }
        else
        {
            track_white_since_ms = 0;
        }

        if(0 != ws)
        {
            dev = 0;
            norm = 0;
            trend = 0;
            track_white_straight = 1;
            track_path_state = TRACK_PATH_NORMAL;
            track_path_confidence = 70;
            track_lost_flag = 0;
            track_last_evidence_ms = now;
        }
        else
        {
            track_white_straight = 0;
        }
    }
#endif

    if(TRACK_PATH_LOST == track_path_state)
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
            trend_lag = trend;                          // [V5.33]
        }
        else
        {
            dev = 0;
            norm = 0;
            trend = 0;
            trend_lag = 0;                              // [V5.33]
        }
    }
    else
    {
        track_lost_flag = 0;
        track_lost_since_ms = 0;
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
            /* [V5.33] 环岛窗口(候选/active)回到 13:07 那版的 12 px/帧:
               入环时中线一步跳 40~60 px, 6 会把基础环拖后 7 帧, 而环岛的偏置与出环帧数按 12 标定. */
            int16 step_max = TRACK_DEV_STEP_MAX;

            if((0 != element_ref_ring_active()) || (0U != element_ref_ring_candidate()))
            {
                step_max = TRACK_DEV_STEP_MAX_RING;
            }
            if(d > step_max)  { dev = (int16)(track_dev_lim + step_max); }
            if(d < -step_max) { dev = (int16)(track_dev_lim - step_max); }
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
    track_trend_lag = trend_lag;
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
//====================================================2e. V5.19 十字：直线锁线=========================================
// 需求（2026-12-04 确认）：一圈过四次十字（同一物理十字横竖各过一次），要求"始终直线穿过"。
// 设计说明见 docs/规划/20261204_十字_数据与修复方案.md §4；数据判读见 tools/cross_report.py。
//
// 为什么不再用 V5.7 的 Hermite：它要"入口锚点 + 出口锚点 + 两次斜率拟合"，出口看不见时退化成
// 虚拟出口，路径跟着开口形状走；而且旧代码在 track_complete() 之前读 track_mid_fixed[]（此刻恒 94），
// 锚点/斜率根本是死的。直线穿过的需求只需要一条直线：入口车道的最小二乘延长线。
//
// 两级：
//   track_cross_scan()    在 track_complete() 之前跑 —— 那时边线还是"实测/贴边/断线"三态，
//                         补线合成的行还没出现。只做逐行分类 + 找白带 + 数上下方车道行。
//   track_cross_process() 在 track_smooth_mid() 之后跑 —— 这时 track_mid_fixed[] 是补完的，
//                         用它做最小二乘、铺线、状态机。
// 锁线只写 track_mid_fixed[] + track_mid_src[]=TRACK_MID_ELEMENT，不动 left/right，
// 所以宽度模型 / 曲率 / 单边跟随都不采信它（见 track.h 里 TRACK_MID_ELEMENT 的注释）。
#define TRACK_CROSS_CLS_OK      (0U)
#define TRACK_CROSS_CLS_OPEN    (1U)
#define TRACK_CROSS_CLS_OTHER   (2U)

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     该行是不是"白带行"（整行白 / 两边都贴边 / 宽 > BAND_PCT% 模型）
// 备注信息     判据与 2026-12-04 手推视频的离线复算完全一致（tools/track_port.py 同口径）。
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_row_open (int16 y)
{
    int16  span;
    uint16 w_model;
    uint16 w;
    uint8  l;
    uint8  r;

    if((y < 0) || (y >= (int16)TRACK_H))        { return 0; }
    if(TRACK_MID_WHITEOUT == track_mid_src[y])  { return 1; }
    if(0 == track_edge_valid[y])                { return 0; }
    l = track_left[y];
    r = track_right[y];
    if((l <= 1) && (r >= (TRACK_W - 2)))        { return 1; }
    w    = (uint16)(r - l);
    span = (int16)(y - (int16)TRACK_W_VVP);
    if(span < TRACK_W_SPAN_MIN) { span = (int16)TRACK_W_SPAN_MIN; }
    w_model = (uint16)(((uint32)track_w_a_milli * (uint16)span) / 1000U);
    if(0 == w_model) { w_model = 1U; }
    if(((uint32)w * 100U) > ((uint32)w_model * (uint16)TRACK_CROSS_BAND_PCT)) { return 1; }
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     该行是不是"车道行"（有实测边、不是整行白、宽落在模型 60%~160%）
// 备注信息     **单边贴边也算** —— 这是和旧版最大的区别。旧版要求"两边都不贴边"，
//              而十字口附近大量行是单边贴边，于是 ok_below 恒 0、3/4 的十字根本不触发。
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_row_lane (int16 y)
{
    int16  span;
    uint16 w_model;
    uint16 w;
    uint8  l;
    uint8  r;

    if((y < 0) || (y >= (int16)TRACK_H))        { return 0; }
    if(TRACK_MID_WHITEOUT == track_mid_src[y])  { return 0; }
    if(0 == track_edge_valid[y])                { return 0; }
    l = track_left[y];
    r = track_right[y];
    if((l <= 1) && (r >= (TRACK_W - 2)))        { return 0; }
    w    = (uint16)(r - l);
    span = (int16)(y - (int16)TRACK_W_VVP);
    if(span < TRACK_W_SPAN_MIN) { span = (int16)TRACK_W_SPAN_MIN; }
    w_model = (uint16)(((uint32)track_w_a_milli * (uint16)span) / 1000U);
    if(0 == w_model) { w_model = 1U; }
    if(((uint32)w * 100U) <  ((uint32)w_model * (uint16)TRACK_CROSS_LANE_PCT_LO)) { return 0; }
    if(((uint32)w * 100U) >  ((uint32)w_model * (uint16)TRACK_CROSS_LANE_PCT_HI)) { return 0; }
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字复位
// 备注信息     只清状态，不动 track_cross_enable（那是运行期开关）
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
    track_cross_lane_below = 0;
    track_cross_lane_above = 0;
    track_cross_state_ms   = 0;
    track_cross_confirm    = 0;
    track_cross_clear      = 0;
    track_cross_exit_cnt   = 0;
    track_cross_covered    = 0;
    track_cross_lock_x0    = 0;
    track_cross_lock_s     = 0;
    track_cross_lock_y0    = 0;
    track_cross_lock_rows  = 0;
    track_cross_lock_lo    = 255U;
    track_cross_abort      = 0;
    track_cross_gone       = 0;
}

void track_cross_set_enable (uint8 en)
{
#if ELEMENT_REF_FUSE
    /* [V5.33] 定版"开环岛、不开十字": FUSE=1 时 V5.14 会把十字/整片白判成 RING 并点火
     * 环岛八态, 环岛补线在十字里是错的(2026-12-03 cross4 f108/f773 实测), 所以十字在
     * 这一版里运行期也不许打开 —— 串口 `:` 按下去只会打印 cross=0. */
    (void)en;
    track_cross_enable = 0;
    track_cross_reset();
#else
    track_cross_enable = (uint8)((0 != en) ? 1U : 0U);
    if(0 == track_cross_enable) { track_cross_reset(); }
#endif
}

uint8 track_cross_get_enable (void)
{
    return track_cross_enable;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     找拐点 + 补边线(拉满)  —— 必须在 track_complete() 之前跑
// 返回参数     uint8   本帧拉满的行数(0 = 没动)
// 备注信息     每帧独立, 无状态. 判据只有两条: 左右两侧都出现 >= JUMP_PX 的行跳变,
//              参照行上方是双边实测. 填法: 把参照行的左右边线竖直复制下去, 标 EXTRAPOLATED.
//              2026-12-10 实测(16:22 真十字): maxdL 11~28, maxdR 27~39; 68% 像素 >=250(过曝,
//              但台阶还在, 只是 15 px 的门槛才抓得住).
//-------------------------------------------------------------------------------------------------------------------
#if (TRACK_CROSS_FILL_EN > 0)
uint8 track_cross_fill_mode = 0;
static uint8 track_cross_fill_hold = 0;         // 触发后继续补的帧数
static int16 track_cross_fill_lo   = 0;         // 保持的行区间
static int16 track_cross_fill_hi   = 0;
static int16 track_cross_fill_k[2];             // 保持: 两侧斜率
static int16 track_cross_fill_x[2];             // 保持: 两侧基点 x
static int16 track_cross_fill_y[2];             // 保持: 两侧基点 y
static uint8 track_cross_fill_has[2];           // 保持: 该侧是否有效
static int16 track_cross_fill_k_last[2];        // 上一帧用过的斜率(帧间限幅用)

static uint8 track_cross_row_ok (int16 y, uint8 side)
{
    if((y < 0) || (y >= (int16)TRACK_H)) { return 0; }
    if(0 == track_edge_valid[(uint8)y])  { return 0; }
    if(0U == side)
    {
        return (uint8)((TRACK_EDGE_MEASURED == track_left_src[(uint8)y]) ? 1U : 0U);
    }
    return (uint8)((TRACK_EDGE_MEASURED == track_right_src[(uint8)y]) ? 1U : 0U);
}

static int16 track_cross_edge_x (int16 y, uint8 side)
{
    return (int16)((0U == side) ? track_left[(uint8)y] : track_right[(uint8)y]);
}

/* 脚下窗口里该侧的最小二乘: 斜率(px/行 x1000) + 基点(y_ref, x_ref) */
static uint8 track_cross_foot_line (uint8 side, int16 *k_out, int16 *y_ref, int16 *x_ref)
{
    int16 y;
    int16 n = 0;
    int16 y_last = -1;
    int32 sy = 0;
    int32 sx = 0;
    int32 syy = 0;
    int32 sxy = 0;

    for(y = (int16)TRACK_CROSS_FILL_FOOT_LO; y <= (int16)TRACK_CROSS_FILL_FOOT_HI; y ++)
    {
        int32 x;

        if(0 == track_cross_row_ok(y, side)) { continue; }
        x = (int32)track_cross_edge_x(y, side);
        sy  += (int32)y;
        sx  += x;
        syy += (int32)y * (int32)y;
        sxy += (int32)y * x;
        n ++;
        y_last = y;
    }
    if(n < (int16)TRACK_CROSS_FILL_FOOT_MIN) { return 0; }

    {
        int32 den = (int32)n * syy - sy * sy;
        int16 k0;

        if(0 == den) { return 0; }
        k0 = (int16)(((int32)n * sxy - sy * sx) * 1000 / den);

        /* 2026-12-10: 剔野点再拟合一次 —— 脚下边线偶尔会抖成锯齿(实测残差 7 px),
         * 那一次拟合出来的斜率能差 0.3 px/行, 补出来就是歪的. */
        {
            int16 y2;
            int16 n2 = 0;
            int32 sy2 = 0;
            int32 sx2 = 0;
            int32 syy2 = 0;
            int32 sxy2 = 0;

            for(y2 = (int16)TRACK_CROSS_FILL_FOOT_LO; y2 <= (int16)TRACK_CROSS_FILL_FOOT_HI; y2 ++)
            {
                int32 x2;
                float pred;
                float res;

                if(0 == track_cross_row_ok(y2, side)) { continue; }
                x2   = (int32)track_cross_edge_x(y2, side);
                pred = (float)x2;      /* 占位, 下面用线性预测算残差 */
                pred = (float)((float)k0 / 1000.0f * (float)y2) + (float)sx / (float)n
                     - (float)k0 / 1000.0f * (float)sy / (float)n;
                res  = (float)x2 - pred;
                if(res < 0.0f) { res = -res; }
                if(res > (float)TRACK_CROSS_FILL_RESID_MAX) { continue; }

                sy2  += (int32)y2;
                sx2  += x2;
                syy2 += (int32)y2 * (int32)y2;
                sxy2 += (int32)y2 * x2;
                n2   ++;
            }
            if(n2 >= (int16)TRACK_CROSS_FILL_FOOT_MIN)
            {
                int32 den2 = (int32)n2 * syy2 - sy2 * sy2;

                if(0 != den2)
                {
                    k0 = (int16)(((int32)n2 * sxy2 - sy2 * sx2) * 1000 / den2);
                }
            }
        }
        *k_out = k0;
    }
    if(*k_out >  (int16)TRACK_CROSS_FILL_SLOPE_MAX) { *k_out =  (int16)TRACK_CROSS_FILL_SLOPE_MAX; }
    if(*k_out < -(int16)TRACK_CROSS_FILL_SLOPE_MAX) { *k_out = -(int16)TRACK_CROSS_FILL_SLOPE_MAX; }

    /* 2026-12-10: 斜率不会一帧跳 0.3 px/行. 与上次用过的值比对, 每帧最多走 KSTEP_MAX. */
    {
        int16 dk = (int16)(*k_out - track_cross_fill_k_last[side]);

        if(dk >  (int16)TRACK_CROSS_FILL_KSTEP_MAX) { *k_out = (int16)(track_cross_fill_k_last[side] + (int16)TRACK_CROSS_FILL_KSTEP_MAX); }
        if(dk < -(int16)TRACK_CROSS_FILL_KSTEP_MAX) { *k_out = (int16)(track_cross_fill_k_last[side] - (int16)TRACK_CROSS_FILL_KSTEP_MAX); }
    }

    *y_ref = y_last;
    *x_ref = (int16)track_cross_edge_x(y_last, side);
    (void)sx;
    return 1;
}

static uint8 track_cross_fill_edges (void)
{
    int16 y;
    int16 run_lo;
    int16 run_hi;
    int16 k_foot[2];
    int16 y_foot[2];
    int16 x_foot[2];
    uint8 has_foot[2];
    uint8 side;
    uint8 rows = 0;

    track_cross_fill_rows = 0;
    track_cross_fill_mode = 0;

    /* 环岛里一律不补 */
    if(0 != element_ref_ring_active()) { track_cross_fill_hold = 0; return 0; }
    /* 2026-12-10: 没看到对面拐点就不补 —— 之前乱补的根就在这里 */
    if(0U == track_far_pair) { track_cross_fill_hold = 0; return 0; }
    if((track_dev > (int16)TRACK_CROSS_FILL_DEV_MAX) ||
       (track_dev < -(int16)TRACK_CROSS_FILL_DEV_MAX)) { track_cross_fill_hold = 0; return 0; }

    /* 保持: 触发后 8 帧内按同一组直线继续补同一段 */
    if(0U != track_cross_fill_hold)
    {
        for(side = 0U; side < 2U; side ++)
        {
            int16 yy;

            if(0 == track_cross_fill_has[side]) { continue; }
            for(yy = track_cross_fill_lo; yy <= track_cross_fill_hi; yy ++)
            {
                int32 x = (int32)track_cross_fill_x[side]
                        + ((int32)track_cross_fill_k[side] * ((int32)yy - (int32)track_cross_fill_y[side])) / 1000;

                if(x < 0)             { x = 0; }
                if(x > (TRACK_W - 1)) { x = (TRACK_W - 1); }
                if(0U == side)
                {
                    track_left[(uint8)yy]      = (uint8)x;
                    track_left_src[(uint8)yy]  = TRACK_EDGE_EXTRAPOLATED;
                }
                else
                {
                    track_right[(uint8)yy]     = (uint8)x;
                    track_right_src[(uint8)yy] = TRACK_EDGE_EXTRAPOLATED;
                }
                track_edge_valid[(uint8)yy] = 1;
                rows ++;
            }
        }
        track_cross_fill_hold --;
        if(rows >= (uint8)TRACK_CROSS_FILL_GAP_MIN)
        {
            track_cross_fill_mode = 1U;
            track_cross_fill_rows = rows;
            return rows;
        }
        track_cross_fill_hold = 0;
    }

    /* 1) 两侧各自的脚下斜率(方向) */
    for(side = 0U; side < 2U; side ++)
    {
        has_foot[side] = track_cross_foot_line(side, &k_foot[side], &y_foot[side], &x_foot[side]);
    }
    if((0 == has_foot[0]) && (0 == has_foot[1])) { return 0; }

    /* 2026-12-10: 只在**控制行两侧都没有实测**时补 —— 单侧丢线在弯道里是常态,
     * 循迹能用"单边实测 + 半宽"糊过去, 补了反而把它搅乱. */
    {
        int16 la = (int16)track_lookahead_row;

        if(la < (int16)TRACK_LOOKAHEAD_MIN) { la = (int16)TRACK_LOOKAHEAD_MIN; }
        if(la > (int16)TRACK_LOOKAHEAD_MAX) { la = (int16)TRACK_LOOKAHEAD_MAX; }
        if((0 != track_cross_row_ok(la, 0U)) || (0 != track_cross_row_ok(la, 1U))) { return 0; }
    }

    /* 2) 逐侧找连续丢线段, 用脚下斜率延长补上 */
    for(side = 0U; side < 2U; side ++)
    {
        if(0 == has_foot[side]) { continue; }

        y = (int16)TRACK_CROSS_FILL_ROW_HI;
        while(y >= (int16)TRACK_CROSS_FILL_ROW_LO)
        {
            if(0 != track_cross_row_ok(y, side)) { y --; continue; }

            run_hi = y;
            run_lo = y;
            while((run_lo > (int16)TRACK_CROSS_FILL_ROW_LO) &&
                  (0 == track_cross_row_ok((int16)(run_lo - 1), side)))
            {
                run_lo --;
            }
            y = (int16)run_lo - 1;

            if((run_hi - run_lo + 1) < (int16)TRACK_CROSS_FILL_GAP_MIN) { continue; }
            {
                int16 la2 = (int16)track_lookahead_row;
                if(la2 < (int16)TRACK_LOOKAHEAD_MIN) { la2 = (int16)TRACK_LOOKAHEAD_MIN; }
                if(la2 > (int16)TRACK_LOOKAHEAD_MAX) { la2 = (int16)TRACK_LOOKAHEAD_MAX; }
                if((run_lo > la2) || (run_hi < la2)) { continue; }   /* 不盖控制行的段不补 */
            }

            /* 起点: 段下方(靠车)那一行的实测; 没有就用段上方那一行 */
            {
                int16 y_base = -1;
                int16 x_base = 0;

                if((run_hi + 1) <= (int16)TRACK_CROSS_FILL_FOOT_HI)
                {
                    if(0 != track_cross_row_ok((int16)(run_hi + 1), side))
                    {
                        y_base = (int16)(run_hi + 1);
                        x_base = track_cross_edge_x(y_base, side);
                    }
                }
                if((y_base < 0) && ((run_lo - 1) >= (int16)TRACK_CROSS_FILL_ROW_LO))
                {
                    if(0 != track_cross_row_ok((int16)(run_lo - 1), side))
                    {
                        y_base = (int16)(run_lo - 1);
                        x_base = track_cross_edge_x(y_base, side);
                    }
                }
                if(y_base < 0) { continue; }

                {
                    int16 yy;
                    int16 lo_fill = run_lo;

                    /* 2026-12-10: 只补锚点上方 EXTEND_MAX 行 —— 再远就是拿 0.6 px/行 的斜率
                     * 外推几十行, 横向误差直接几十像素, 补出来必然是歪的. */
                    if(lo_fill < (int16)(y_base - (int16)TRACK_CROSS_FILL_EXTEND_MAX))
                    {
                        lo_fill = (int16)(y_base - (int16)TRACK_CROSS_FILL_EXTEND_MAX);
                    }

                    for(yy = lo_fill; yy <= run_hi; yy ++)
                    {
                        int32 x = (int32)x_base
                                + ((int32)k_foot[side] * ((int32)yy - (int32)y_base)) / 1000;

                        if(x < 0)             { x = 0; }
                        if(x > (TRACK_W - 1)) { x = (TRACK_W - 1); }

                        if(0U == side)
                        {
                            track_left[(uint8)yy]      = (uint8)x;
                            track_left_src[(uint8)yy]  = TRACK_EDGE_EXTRAPOLATED;
                        }
                        else
                        {
                            track_right[(uint8)yy]     = (uint8)x;
                            track_right_src[(uint8)yy] = TRACK_EDGE_EXTRAPOLATED;
                        }
                        track_edge_valid[(uint8)yy] = 1;
                        rows ++;
                    }
                    track_cross_fill_mode = 1U;
                }
            }
        }
    }

    if(rows < (uint8)TRACK_CROSS_FILL_GAP_MIN) { return 0; }

    /* 记下来, 之后 8 帧照着补(治触发碎成 2~4 帧) */
    track_cross_fill_lo = (int16)TRACK_CROSS_FILL_ROW_LO;
    track_cross_fill_hi = (int16)TRACK_CROSS_FILL_ROW_HI;
    for(side = 0U; side < 2U; side ++)
    {
        track_cross_fill_has[side] = has_foot[side];
        track_cross_fill_k[side]   = k_foot[side];
        track_cross_fill_y[side]   = y_foot[side];
        track_cross_fill_x[side]   = x_foot[side];
    }
    track_cross_fill_hold = 8U;
    track_cross_fill_k_last[0] = k_foot[0];
    track_cross_fill_k_last[1] = k_foot[1];

    track_cross_fill_rows = rows;
    return rows;
}
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     逐行分类 + 找白带 + 数上下方车道行（必须在 track_complete() 之前跑）
// 备注信息     白带 = [20,104] 内连续的白带行；从近端往远端找第一段够长的。
//              两个车道行计数决定"车还在外面"（下方）和"对面那条路看得见"（上方）——
//              后者是十字和环岛/弯道最重要的分界：环岛口只有一侧张开、对面不是车道。
//-------------------------------------------------------------------------------------------------------------------
static void track_cross_scan (void)
{
    int16 y;
    int16 yy;
    uint8 i;
    uint8 run_lo;
    uint8 run_hi;
    uint8 run_len;
    uint8 found_lo  = 255U;
    uint8 found_hi  = 255U;
    uint8 found_len = 0;
    uint8 lane_below = 0;
    uint8 lane_above = 0;

    track_cross_gap_lo     = 255U;
    track_cross_gap_hi     = 255U;
    track_cross_gap_len    = 0;
    track_cross_lane_below = 0;
    track_cross_lane_above = 0;
    track_cross_type       = TRACK_CROSS_TYPE_NONE;

    y = (int16)TRACK_CROSS_BAND_ROW_HI;
    while(y >= (int16)TRACK_CROSS_BAND_ROW_LO)
    {
        if(0 == track_cross_row_open(y))
        {
            y --;
            continue;
        }
        run_lo = (uint8)y;
        run_hi = (uint8)y;
        while((run_hi > (uint8)TRACK_CROSS_BAND_ROW_LO) &&
              (0 != track_cross_row_open((int16)run_hi - 1)))
        {
            run_hi --;
        }
        run_len = (uint8)((int16)run_lo - (int16)run_hi + 1);
        if(run_len >= (uint8)TRACK_CROSS_BAND_MIN_ROWS)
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

    for(i = 1U; i <= (uint8)TRACK_CROSS_LANE_SPAN; i ++)
    {
        yy = (int16)found_lo + (int16)i;
        if(yy > (int16)TRACK_CROSS_LANE_ROW_HI) { break; }
        if(0 != track_cross_row_lane(yy)) { lane_below ++; }
    }
    for(i = 1U; i <= (uint8)TRACK_CROSS_LANE_SPAN; i ++)
    {
        yy = (int16)found_hi - (int16)i;
        if(yy < 0) { break; }
        if(0 != track_cross_row_lane(yy)) { lane_above ++; }
    }
    track_cross_lane_below = lane_below;
    track_cross_lane_above = lane_above;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     用白带下方的车道行拟合入口直线 x(y) = a + b*y
// 返回参数     uint8   1 = 拟合成功（写进 lock_x0 / lock_s / lock_y0）
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_lock_line (void)
{
    int16 la;
    int16 i;
    int16 y;
    int16 x_la = -1;
    int32 num;

    la = (int16)track_lookahead_row;
    if(la < (int16)TRACK_LOOKAHEAD_MIN) { la = (int16)TRACK_LOOKAHEAD_MIN; }
    if(la > (int16)TRACK_LOOKAHEAD_MAX) { la = (int16)TRACK_LOOKAHEAD_MAX; }

    /* 锚点 = 前瞻行（开口还没压到它）的实测中线。找不到就往前后各 10 行找一个车道行；
       单边贴边的行在 track_mid_fixed[] 里已经按半宽修正过，可以直接用。 */
    for(i = 0; i <= 10; i ++)
    {
        y = la + i;
        if((y <= (int16)(TRACK_H - 1)) && (0 != track_cross_row_lane(y)) &&
           (0 == track_mid_filled[(uint8)y]))
        {
            x_la = (int16)track_mid_fixed[(uint8)y];
            la   = y;
            break;
        }
        y = la - i;
        if((i > 0) && (y >= 0) && (0 != track_cross_row_lane(y)) &&
           (0 == track_mid_filled[(uint8)y]))
        {
            x_la = (int16)track_mid_fixed[(uint8)y];
            la   = y;
            break;
        }
    }
    /* 2026-12-10: 车已经骑在带上时, 前瞻行本身就在白带里, 附近找不到车道行.
     * 这时候**不要**去带子远沿上方找锚点 —— 那边 y0 只有 20 出头, 分母 (y0+27) 太小,
     * x0 离中线 16 px 就能把斜率放大到 340, 推回前瞻行 mid 变成 30~40, dev -60, 车就歪.
     * 沿用当前 dev: x(la) = 94 + dev, s = dev*1000/(la+27). 这就是"保持当前偏移直着走",
     * dev 已被 TRACK_CROSS_DEV_MAX 限在 ±25, 斜率天然 <= 0.3 px/行. */
    if(x_la < 0)
    {
        int16 d;

        d = track_dev;
        if(d >  (int16)TRACK_CROSS_DEV_MAX) { d =  (int16)TRACK_CROSS_DEV_MAX; }
        if(d < -(int16)TRACK_CROSS_DEV_MAX) { d = -(int16)TRACK_CROSS_DEV_MAX; }
        x_la = (int16)((TRACK_W / 2) + d);
        la   = (int16)track_lookahead_row;
        if(la < (int16)TRACK_LOOKAHEAD_MIN) { la = (int16)TRACK_LOOKAHEAD_MIN; }
        if(la > (int16)TRACK_LOOKAHEAD_MAX) { la = (int16)TRACK_LOOKAHEAD_MAX; }
    }

    /* 直线车道在图像里必须过消失点，斜率由锚点唯一决定：
       s = (x_la - 图像中心) / (la - v_vp)。相机与车道平行时这是精确的。
       2026-12-07 教训：别拿"开口下方几行"做最小二乘 —— 那几行已经在路口张角里，
       拟合斜率能到 4 px/行，外推到前瞻行偏 60~80 px，车直接被甩出去。 */
    num = ((int32)(x_la - (int32)(TRACK_W / 2)) * 1000)
        / ((int32)la - (int32)TRACK_W_VVP);
    if(num >  (int32)TRACK_CROSS_LOCK_SLOPE_MAX) { num =  (int32)TRACK_CROSS_LOCK_SLOPE_MAX; }
    if(num < -(int32)TRACK_CROSS_LOCK_SLOPE_MAX) { num = -(int32)TRACK_CROSS_LOCK_SLOPE_MAX; }

    track_cross_lock_y0   = (uint8)la;
    track_cross_lock_x0   = x_la;
    track_cross_lock_s    = (int16)num;
    track_cross_lock_rows = 1;                                  /* 1 = 锚点式(不是最小二乘) */
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     锁线在某一行的 x
//-------------------------------------------------------------------------------------------------------------------
static int16 track_cross_line_x (int16 y)
{
    int32 x;

    x = ((int32)track_cross_lock_x0 * 1000)
      + ((int32)track_cross_lock_s * ((int32)y - (int32)track_cross_lock_y0));
    x = x / 1000;
    if(x < 0)             { x = 0; }
    if(x > (TRACK_W - 1)) { x = (TRACK_W - 1); }
    return (int16)x;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     把 0..y_hi 铺成锁线（来源 TRACK_MID_ELEMENT）
//-------------------------------------------------------------------------------------------------------------------
static uint8 track_cross_write_line (uint8 y_hi)
{
    int16 y;
    uint8 rows = 0;

    for(y = (int16)y_hi; y >= 0; y --)
    {
        track_mid_fixed[y]  = (uint8)track_cross_line_x(y);
        track_mid_src[y]    = TRACK_MID_ELEMENT;
        track_mid_filled[y] = 0;
        rows ++;
    }
    return rows;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字状态机（必须在 track_smooth_mid() 之后跑）
// 状态迁移     NONE --(白带+上下车道+近沿>=36, 连续2帧, 拟合成功)--> RUN
//              RUN  --(白带压过前瞻行后又离开, 且前瞻行出现实测中线且与锁线一致, 连续4帧)--> EXIT
//              RUN  --(2.5 s 超时 / 800 ms 没压到前瞻行)--> EXIT
//              EXIT --(3 帧融合)--> NONE（800 ms 冷却）
//-------------------------------------------------------------------------------------------------------------------
static void track_cross_process (void)
{
    uint32 now = system_tick_ms;
    int16  la;
    uint8  covers_la = 0;

    if(0 == track_cross_enable)
    {
        if(TRACK_CROSS_NONE != track_cross_phase) { track_cross_reset(); }
        return;
    }
    if(0 == track_running)
    {
        if(TRACK_CROSS_NONE != track_cross_phase) { track_cross_reset(); }
        track_cross_cool_ms = now;
        return;
    }

    if(0 != element_ref_ring_active())
    {
        track_cross_ring_ms = now;                              /* 环岛在跑: 记时刻, 十字让位 */
    }

    la = (int16)track_lookahead_row;
    if(la < (int16)TRACK_LOOKAHEAD_MIN) { la = (int16)TRACK_LOOKAHEAD_MIN; }
    if(la > (int16)TRACK_LOOKAHEAD_MAX) { la = (int16)TRACK_LOOKAHEAD_MAX; }

    /* 2026-12-10 (base 24 适配): "压到车跟前" = 带子近沿(gap_lo)到前瞻行或更低.
     * V5.19 要求带子正好盖住前瞻行(gap_hi <= la <= gap_lo); 40 ms 一帧、0.48 m/s,
     * 带子扫过前瞻行只有两三帧, 那条经常不成立 -> covered 恒 0 -> 800 ms abort,
     * 锁线收在十字正中间, 后半段没线, 车直冲出去. */
    if((0 != track_cross_gap_len) && ((int16)track_cross_gap_lo >= la))
    {
        covers_la = 1;
    }
    switch(track_cross_phase)
    {
        case TRACK_CROSS_NONE:
        {
            track_cross_path_rows = 0;
            track_cross_exit_row  = 255U;

            if(0 != element_ref_ring_active())                       /* 环岛优先 */
            {
                track_cross_confirm = 0;
                break;
            }
            if((0U != track_cross_ring_ms) &&
               ((now - track_cross_ring_ms) < (uint32)TRACK_CROSS_RING_GUARD_MS))
            {
                track_cross_confirm = 0;                             /* 环岛刚结束: 那一片白不是十字 */
                break;
            }
            if((now - track_cross_cool_ms) < (uint32)TRACK_CROSS_COOLDOWN_MS)
            {
                track_cross_confirm = 0;
                break;
            }
            /* 2026-12-10 回退: 远端豁免"带上车道行"这条被现场数据否掉了 ——
             * 16:22 那一圈 12 个 XC 里 9 个是 lane_above=0 的远端误触(gap_lo 37~47,
             * gap_hi 20, 锁线斜率 +197/+232/+465/-581), 它们把 dev 钉在原地,
             * 车在弯道上不转 -> 就是"直行过了但很丑". 带回 V5.19 的带上车道行要求. */
            /* 形状一(V5.19): 薄白带, 上下都有车道行.
             * 形状二(2026-12-10 按实测加): 车已经骑在带上 —— gap_lo 顶到窗口下沿,
             *   带子远沿上方仍是正常车道行, 宽度模型还成立, dev 不大.
             *   实测 87 个白带帧里形状一只出现 1 帧, 形状二有 3 帧并且持续 5~10 帧. */
            if((0 == track_overexposed) &&
               (((0 != track_cross_gap_len) &&
                 (track_cross_gap_len   >= (uint8)TRACK_CROSS_BAND_MIN_ROWS) &&
                 (track_cross_lane_below >= (uint8)TRACK_CROSS_LANE_MIN) &&
                 (track_cross_lane_above >= (uint8)TRACK_CROSS_LANE_MIN) &&
                 (track_cross_gap_lo     >= (uint8)TRACK_CROSS_NEAR_GATE)) ||
                ((0 != track_cross_gap_len) &&
                 (track_cross_gap_lo     >= (uint8)TRACK_CROSS_ON_BAND_ROW) &&
                 (track_cross_lane_above >= (uint8)TRACK_CROSS_ON_BAND_ABOVE) &&
                 (track_debug_w_fit      >= (uint8)TRACK_CROSS_ON_BAND_WFIT))) &&
               (track_dev <= (int16)TRACK_CROSS_DEV_MAX) &&
               (track_dev >= -(int16)TRACK_CROSS_DEV_MAX))
            {
                track_cross_confirm ++;
                if(track_cross_confirm >= (uint8)TRACK_CROSS_CONFIRM_FRAMES)
                {
                    if(0 != track_cross_lock_line())
                    {
                        track_cross_phase    = TRACK_CROSS_RUN;
                        track_cross_state_ms = now;
                        track_cross_covered  = 0;
                        track_cross_clear    = 0;
                        track_cross_confirm  = 0;
                        track_cross_abort    = 0;
                        track_cross_gone     = 0;
                        track_cross_lock_lo  = track_cross_gap_lo;
                        printf("XC,%lu,%u,%u,%u,%u,%d,%d\r\n",
                               (unsigned long)now,
                               (unsigned)track_cross_gap_lo, (unsigned)track_cross_gap_hi,
                               (unsigned)track_cross_lane_below, (unsigned)track_cross_lane_above,
                               (int)track_cross_lock_x0, (int)track_cross_lock_s);
                    }
                    else
                    {
                        track_cross_confirm = 0;                     /* 拟合不出直线就不接管 */
                    }
                }
            }
            else
            {
                track_cross_confirm = 0;
            }
            break;
        }

        case TRACK_CROSS_RUN:
        {
            if(0 != covers_la) { track_cross_covered = 1; }

            if(0 != element_ref_ring_active())                       /* 环岛接管: 十字立刻让位 */
            {
                track_cross_abort = 3;
            }

            if((now - track_cross_state_ms) >= (uint32)TRACK_CROSS_HOLD_MS)
            {
                track_cross_abort = 1;                               /* 超时 */
            }
            else if((0 == track_cross_covered) &&
                    ((now - track_cross_state_ms) >= (uint32)TRACK_CROSS_NOCOVER_MS))
            {
                track_cross_abort = 2;                               /* 800 ms 都没压到前瞻行 */
            }
            /* 出口只看几何: 白带整个从 [20,104] 消失 = 车已经开过这个十字。
               2026-12-07 高速不可用的根因: 原来还有一条"前瞻行看见实测中线且与锁线一致就退"，
               速度一高白带几百毫秒就扫过前瞻行，那条先满足 -> 锁线只覆盖十字的一半就松手。
               带子消失是距离事件，和速度无关，base 14~20 行为一致。 */
            if(0 == track_cross_gap_len)
            {
                if(track_cross_gone < 255U) { track_cross_gone ++; }
            }
            else
            {
                track_cross_gone = 0;
            }
            if((0 == track_cross_abort) && (0 != track_cross_covered) &&
               (track_cross_gone >= (uint8)TRACK_CROSS_GONE_FRAMES))
            {
                track_cross_clear = (uint8)TRACK_CROSS_CLEAR_FRAMES;
            }

            if((0 != track_cross_abort) ||
               (track_cross_clear >= (uint8)TRACK_CROSS_CLEAR_FRAMES))
            {
                track_cross_phase    = TRACK_CROSS_EXIT;
                track_cross_exit_cnt = (uint8)TRACK_CROSS_BLEND_FRAMES;
                if(255U != track_cross_gap_hi) { track_cross_exit_row = track_cross_gap_hi; }
                if(255U != track_cross_lock_lo)
                {
                    track_cross_path_rows = track_cross_write_line(track_cross_lock_lo);
                }
                printf("XE,%lu,%u,%u,%d,%d\r\n",
                       (unsigned long)now, (unsigned)track_cross_abort,
                       (unsigned)track_cross_clear,
                       (int)track_cross_lock_x0, (int)track_cross_lock_s);
                break;
            }

            if(255U != track_cross_gap_lo) { track_cross_lock_lo = track_cross_gap_lo; }
            /* 2026-12-07 教训: 不要等"白带压到前瞻行"才写（gap_lo 经常到不了 59，
               结果锁线整趟不生效，车又回到 -94 的盲走）。仍然从触发那一刻就写；
               环岛口/环出口那几段用 RING_GUARD + RING_ACTIVE 挡掉，不靠"压到才写"。 */
            if(255U != track_cross_lock_lo)
            {
                track_cross_path_rows = track_cross_write_line(track_cross_lock_lo);
            }
            else
            {
                track_cross_path_rows = 0;
            }
            break;
        }

        case TRACK_CROSS_EXIT:
        {
            if(255U != track_cross_lock_lo)
            {
                uint8 k = (uint8)((uint8)TRACK_CROSS_BLEND_FRAMES - track_cross_exit_cnt + 1U);
                int16 y;

                if(k > (uint8)TRACK_CROSS_BLEND_FRAMES) { k = (uint8)TRACK_CROSS_BLEND_FRAMES; }
                for(y = (int16)track_cross_lock_lo; y >= 0; y --)
                {
                    int32 elem;
                    /* 2026-12-10 (base 24 适配): 16 帧斜坡 = 30 cm, 出十字之后
                     * 循迹早就测到线了, 斜坡却还在按锁线写. 实测行一律不覆盖. */
                    if((TRACK_MID_BOTH_MEASURED   == track_mid_src[(uint8)y]) ||
                       (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[(uint8)y]))
                    {
                        continue;
                    }
                    elem = (int32)track_cross_line_x(y);
                    int32 base = (int32)track_mid_fixed[y];
                    int32 out  = (elem * (int32)((uint8)TRACK_CROSS_BLEND_FRAMES - k))
                               + (base * (int32)k);
                    out = out / (int32)TRACK_CROSS_BLEND_FRAMES;
                    if(out < 0)             { out = 0; }
                    if(out > (TRACK_W - 1)) { out = (TRACK_W - 1); }
                    track_mid_fixed[y]  = (uint8)out;
                    track_mid_src[y]    = TRACK_MID_ELEMENT;
                    track_mid_filled[y] = 0;
                }
                track_cross_path_rows = (uint8)((int16)track_cross_lock_lo + 1);
            }

            if(track_cross_exit_cnt > 0U) { track_cross_exit_cnt --; }
            if(0U == track_cross_exit_cnt)
            {
                track_cross_phase     = TRACK_CROSS_NONE;
                /* abort=2 = 从头到尾没压到前瞻行 -> 那不是十字（环里的宽白/接缝），不设冷却，
                   免得它把紧接着的真十字挡在冷却里（2026-12-07 csim 实测：第 4 次十字被吃掉） */
                track_cross_cool_ms   = (2U == track_cross_abort) ? 0U : now;
                track_cross_path_rows = 0;
                track_cross_confirm   = 0;
                track_cross_covered   = 0;
                track_cross_clear     = 0;
                track_cross_lock_lo   = 255U;
                track_cross_type      = TRACK_CROSS_TYPE_NONE;
            }
            break;
        }

        default:
        {
            track_cross_phase = TRACK_CROSS_NONE;
            break;
        }
    }

    if(TRACK_CROSS_RUN == track_cross_phase)
    {
        track_cross_slope = track_cross_lock_s;
        if((track_cross_lock_s >= (int16)TRACK_CROSS_OBLIQUE_SLOPE) ||
           (track_cross_lock_s <= -(int16)TRACK_CROSS_OBLIQUE_SLOPE))
        {
            track_cross_type = TRACK_CROSS_TYPE_OBLIQUE;
        }
        else
        {
            track_cross_type = TRACK_CROSS_TYPE_STRAIGHT;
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
#if (TRACK_CROSS_FILL_EN > 0)
    track_cross_fill_edges();                   /* 2026-12-10: 找拐点 + 补边线(拉满) */
#endif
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
#if ELEMENT_ENABLE
        /* 2026-12-08: 跟着 ELEMENT_ENABLE 一起关. 环岛候选/锁定状态机在 V5.21 之后
         * 已经能被 control.c(V5.31 环岛测速) 和 track.c(环岛中线接管) 直接消费,
         * 所以光关 element_update() 关不掉环岛层; 这里关掉 process 才是整层静默.
         * ELEMENT_ENABLE=1 时行为与之前完全一致(零改动). */
        element_ref_process();
#endif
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