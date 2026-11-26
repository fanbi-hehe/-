/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 共享行特征 -> 左右边线 -> 中线 -> 偏差 / 路径状态）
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
track_frame_features_t track_frame_features;
uint8 track_reference_mid[TRACK_H];
uint8 track_wfol_reject_reason = TRACK_WFOL_NONE;
uint8 track_far_sample_success = 0;
uint8 track_near_sample_success = 0;

extern volatile uint32 system_tick_ms;
static uint32 track_legacy_frame_id = 0;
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

//====================================================内部缓存========================================================
static uint16 track_hist[256];

static uint8 track_mid_observed (uint8 y)
{
    return (uint8)(track_edge_valid[y] &&
                   ((TRACK_MID_BOTH_MEASURED == track_mid_src[y]) ||
                    (TRACK_MID_SINGLE_ESTIMATED == track_mid_src[y])));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     大津法（Otsu）自动阈值
// 返回参数     void
// 备注信息     只统计 ROI 内的灰度直方图, 结果限幅在 [TRACK_THR_MIN, TRACK_THR_MAX];
//              顺带算出 ROI 平均灰度与暗像素占比, 用于过曝判断
//-------------------------------------------------------------------------------------------------------------------
static void track_otsu (const uint8 *img)
{
    uint16 x, y, t;
    uint32 total = 0;
    uint32 dark  = 0;
    float  sum = 0.0f, sum_b = 0.0f, w_b = 0.0f, w_f = 0.0f;
    float  m_b, m_f, between, best = -1.0f;
    uint8  best_thr = 100;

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
// 每行只扫描一次。前 TRACK_MAX_RUNS 段供普通循迹保持 V5.5 行为，统计量覆盖整行。
//-------------------------------------------------------------------------------------------------------------------
static void track_extract_rows (const uint8 *img, uint8 thr, uint32 frame_id, uint32 now_ms)
{
    int16 y;

    memset(&track_frame_features, 0, sizeof(track_frame_features));
    track_frame_features.frame_id = frame_id;
    track_frame_features.timestamp_ms = now_ms;
    track_frame_features.threshold = thr;

    for(y = TRACK_ROI_TOP; y < TRACK_H; y ++)
    {
        const uint8 *row = img + y * TRACK_W;
        track_row_features_t *feature = &track_frame_features.rows[y];
        uint8 x = 0;
        uint8 total = 0;

        feature->leftmost = -1;
        feature->rightmost = -1;
        feature->valid = 1;

        while(x < TRACK_W)
        {
            uint8 start;
            uint8 end;
            uint8 width;

            while((x < TRACK_W) && (row[x] < thr)) { x ++; }
            if(x >= TRACK_W) { break; }
            start = x;
            while((x < TRACK_W) && (row[x] >= thr)) { x ++; }
            end = x - 1U;
            width = end - start + 1U;

            if(total < TRACK_MAX_RUNS)
            {
                feature->run_start[total] = start;
                feature->run_end[total] = end;
                feature->stored_run_count ++;
            }
            else
            {
                feature->overflow = 1;
            }
            total ++;

            if(feature->leftmost < 0) { feature->leftmost = start; }
            feature->rightmost = end;
            feature->white_sum += width;
            if(width > feature->largest_width) { feature->largest_width = width; }
        }

        feature->total_run_count = total;
        if(total > 0)
        {
            feature->left_touch = (uint8)(feature->leftmost == 0);
            feature->right_touch = (uint8)(feature->rightmost == (TRACK_W - 1));
        }
        if(total > track_frame_features.max_run_count)
        {
            track_frame_features.max_run_count = total;
        }
        if(feature->overflow) { track_frame_features.overflow_rows ++; }
    }
    track_frame_features.valid = 1;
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
        const track_row_features_t *row = &track_frame_features.rows[y];
        uint8 run_n = row->stored_run_count;

        found = 0;
        if(run_n > 0)
        {
            if(0 == have_prev)
            {
                // 底行: 优先取包含图像中心的白段, 没有就取最宽的一段
                for(i = 0; i < run_n; i ++)
                {
                    if((row->run_start[i] <= (TRACK_W / 2)) && (row->run_end[i] >= (TRACK_W / 2)))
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
                        if((row->run_end[i] - row->run_start[i]) >= widest)
                        {
                            widest = row->run_end[i] - row->run_start[i];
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
                    if(((int16)row->run_start[i] <= prev_mid) && ((int16)row->run_end[i] >= prev_mid))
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
                        int16 a  = (int16)row->run_start[i];
                        int16 b  = (int16)row->run_end[i];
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
            uint8 l = row->run_start[pick];
            uint8 r = row->run_end[pick];
            uint8 whiteout_row = 0;

            // Full-width coordinates are only a candidate. Reuse the complete row statistics.
            if((l <= 1) && (r >= (TRACK_W - 2)) &&
               (((uint16)row->white_sum * 100U / TRACK_W) >= TRACK_WHITEOUT_ROW_PCT))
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
// 函数简介     单边补线 + 半宽估计（两趟）
// 返回参数     void
// 备注信息     第一趟先统计"见过的最大合理宽度" w_est, 第二趟再逐行补线。
//              不能一边补线一边统计: 由下往上扫时底部几行左右都贴边(宽度被裁),
//              会先撞上兜底值把 w_est 永久设成画面半宽, 等扫到上面真正的宽度时已经晚了,
//              结果就是补出来的中线在某一列突然横跳一大截。
//-------------------------------------------------------------------------------------------------------------------
static void track_complete (void)
{
    int16 y;
    uint8 w_est = 0;

    // Width reference comes only from rows where both physical edges were observed.
    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        uint8 l = track_left[y];
        uint8 r = track_right[y];

        if(TRACK_MID_BOTH_MEASURED == track_mid_src[y])
        {
            uint8 w = (uint8)(r - l);
            if((w >= TRACK_MIN_WIDTH) && (w <= TRACK_MAX_WIDTH) && (w > w_est))
            {
                w_est = w;
            }
        }
    }
    if(0 == w_est)
    {
        w_est = TRACK_W / 2;
    }

    for(y = TRACK_H - 1; y >= TRACK_ROI_TOP; y --)
    {
        uint8 l = track_left[y];
        uint8 r = track_right[y];

        track_half_width[y] = (uint8)(w_est >> 1);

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
            return 1;
        }
        if((d > 0) && (y2 >= TRACK_ROI_TOP) && (y2 < TRACK_H) && track_mid_observed((uint8)y2))
        {
            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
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
                                         int8 *side, uint8 *row_count, uint8 *reject_reason)
{
    int16 y;
    int16 anchor = -1;
    int16 anchor_distance = TRACK_H;
    int8 anchor_side = 0;
    int32 mid_sum = 0;
    int32 y_sum = 0;
    uint8 rows = 0;

    *reject_reason = TRACK_WFOL_NONE;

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
        *reject_reason = TRACK_WFOL_NO_SINGLE_EDGE;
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
        *reject_reason = TRACK_WFOL_NOT_ENOUGH_ROWS;
        return 0;
    }

    *mid = (int16)((mid_sum + (int32)(rows / 2U)) / rows);
    *mean_y = (int16)((y_sum + (int32)(rows / 2U)) / rows);
    *side = anchor_side;
    *row_count = rows;
    return 1;
}

static void track_deviation (uint32 now)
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

    (void)near_hw;
    track_frame_stamp_ms = now;
    track_wfol_reject_reason = TRACK_WFOL_NONE;

    if(la < TRACK_ROI_TOP)        { la = TRACK_ROI_TOP; }
    if(la > (TRACK_H - 1))        { la = TRACK_H - 1; }
    near = la + 25;
    if(near > (TRACK_H - 1))      { near = TRACK_H - 1; }

    track_far_sample_success = 0;
    track_near_sample_success = 0;
    if(track_control_valid)
    {
        track_far_sample_success = track_sample_mid(la, &far_mid, &hw);
        if(track_far_sample_success)
        {
            track_near_sample_success = track_sample_mid(near, &near_mid, &near_hw);
        }
    }
    if(track_control_valid && track_far_sample_success && track_near_sample_success)
    {
        observation_valid = 1;
        dev = far_mid - (TRACK_W / 2);
        trend = far_mid - near_mid;
        if(hw < 1) { hw = 1; }
        norm = dev * 100 / hw;
        if(norm >  100) { norm =  100; }
        if(norm < -100) { norm = -100; }
    }

    // 仅增加诊断，不改变任何 WFOL 入口或安全条件。
    if(0 == observation_valid)
    {
        if(0 == track_whiteout_rows) { track_wfol_reject_reason = TRACK_WFOL_NO_WHITEOUT; }
        else if(track_overexposed) { track_wfol_reject_reason = TRACK_WFOL_OVEREXPOSED; }
        else if((0 == track_has_valid_path) || (TRACK_PATH_LOST == track_path_state))
        {
            track_wfol_reject_reason = TRACK_WFOL_NO_HISTORY_OR_LOST;
        }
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

        if(track_sample_whiteout_edge(near, &edge_mid, &edge_y, &edge_side, &edge_rows,
                                      &track_wfol_reject_reason))
        {
            int32 offset;
            int16 jump;
            trend = track_last_good_trend;
            if(trend > TRACK_WHITEOUT_TREND_LIMIT) { trend = TRACK_WHITEOUT_TREND_LIMIT; }
            if(trend < -TRACK_WHITEOUT_TREND_LIMIT) { trend = -TRACK_WHITEOUT_TREND_LIMIT; }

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
                track_wfol_reject_reason = TRACK_WFOL_NONE;
            }
            else
            {
                track_wfol_reject_reason = TRACK_WFOL_DEV_JUMP;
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
        track_reference_mid[i] = TRACK_W / 2;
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
    track_wfol_reject_reason = TRACK_WFOL_NONE;
    track_far_sample_success = 0;
    track_near_sample_success = 0;
    track_legacy_frame_id = 0;
    memset(&track_frame_features, 0, sizeof(track_frame_features));
}

void track_process_frame (const uint8 *image, uint32 frame_id, uint32 now_ms)
{
    uint16 y;

    if(NULL == image)
    {
        track_path_state = TRACK_PATH_LOST;
        track_path_confidence = 0;
        track_control_valid = 0;
        track_lost_flag = 1;
        track_dev = 0;
        track_dev_norm = 0;
        track_trend = 0;
        track_frame_features.valid = 0;
        return;
    }

    // 保存上一帧稳定参考，保持 V5.4 环岛观察的时间语义。
    for(y = 0; y < TRACK_H; y ++)
    {
        track_reference_mid[y] = track_mid_fixed[y];
    }

    track_otsu(image);

    // 手动阈值优先(串口 k/l 调), 0 表示用大津法
    if(0 != track_thr_manual)
    {
        track_threshold = track_thr_manual;
    }

    track_overexposed = (uint8)((track_mean >= TRACK_OVER_MEAN) &&
                                (track_threshold >= TRACK_OVER_THR) &&
                                (track_dark_pct < TRACK_OVER_DARK_PCT));

    track_extract_rows(image, track_threshold, frame_id, now_ms);
    track_edges();
    track_complete();
    track_limit_slew();
    track_smooth_mid();
    track_resample();
    track_count_lost();
    track_detect_narrow();
    track_deviation(now_ms);
}

void track_process (void)
{
    track_legacy_frame_id ++;
    track_process_frame((const uint8 *)mt9v03x_image, track_legacy_frame_id, system_tick_ms);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置手动阈值（0 = 回到自动大津法）
// 备注信息     蓝底和白色太接近、大津法阈值落在两者之间时，用手动阈值最稳
//-------------------------------------------------------------------------------------------------------------------
void track_set_manual_threshold (uint8 thr)
{
    track_thr_manual = thr;
}