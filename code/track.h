/*********************************************************************************************************************
* 文件名称          track
* 功能说明          稳定输入帧 -> 阈值 -> 共享行白段 -> 左右边线 -> 中线 -> 偏差 / 路径状态
* 硬件平台          TC264D 逐飞主板 V2.6 + 总钻风 MT9V03X（188x120 灰度）
* 赛道模型          白色 PVC 路面 + 蓝色背景，赛道两侧没有黑色边界线
*
* V5.6 基线约束：普通循迹算法和默认参数保持 V5.5；行特征可被元素影子观察复用，
*                  但本文件不输出任何元素控制量。
********************************************************************************************************************/

#ifndef _track_h_
#define _track_h_

#include "zf_common_headfile.h"

//====================================================1. 图像与 ROI=====================================================
#define TRACK_W                 (MT9V03X_W)             // 图像宽 188
#define TRACK_H                 (MT9V03X_H)             // 图像高 120
#define TRACK_ROI_TOP           (0)
#define TRACK_MID_STEP          (6)
#define TRACK_UNIFORM_NUM       (20)

//====================================================2. 参数（沿用 V5.5）==============================================
#define TRACK_LOOKAHEAD_ROW     (60)                    // 图像上方行号小=远处，下方行号大=近处
#define TRACK_LOOKAHEAD_MIN     (45)
#define TRACK_LOOKAHEAD_MAX     (95)
#define TRACK_MIN_WIDTH         (25)
#define TRACK_MAX_WIDTH         (150)
#define TRACK_MAX_RUNS          (8)                     // 为普通循迹兼容而保留；实际白段数另记
#define TRACK_BREAK_TOL         (30)
#define TRACK_SLOPE_LIMIT       (3)
#define TRACK_LOST_ROWS         (5)
#define TRACK_OBSTACLE_PCT      (60)
#define TRACK_OBSTACLE_ROWS     (8)
#define TRACK_OBSTACLE_EDGE     (4)

#define TRACK_THR_MIN           (50)
#define TRACK_THR_MANUAL        (0)
#define TRACK_THR_MAX           (235)
#define TRACK_DARK_LEVEL        (120)
#define TRACK_OVER_MEAN         (225)
#define TRACK_OVER_THR          (230)
#define TRACK_OVER_DARK_PCT     (2)

#define TRACK_WHITEOUT_ROW_PCT  (95)
#define TRACK_CONTROL_BAND_HALF (2)
#define TRACK_CONTROL_MIN_ROWS  (2)
#define TRACK_PATH_HOLD_MAX_MS  (120U)
#define TRACK_PATH_RECOVERY_MS  (60U)
#define TRACK_WHITEOUT_FOLLOW_MIN_ROWS (2)
#define TRACK_WHITEOUT_FOLLOW_SPAN     (5)
#define TRACK_WHITEOUT_TREND_LIMIT     (60)
#define TRACK_WHITEOUT_DEV_JUMP_MAX    (60)

typedef enum
{
    TRACK_EDGE_INVALID = 0,
    TRACK_EDGE_MEASURED,
    TRACK_EDGE_CLIPPED,
    TRACK_EDGE_EXTRAPOLATED
} track_edge_src_enum;

typedef enum
{
    TRACK_MID_INVALID = 0,
    TRACK_MID_BOTH_MEASURED,
    TRACK_MID_SINGLE_ESTIMATED,
    TRACK_MID_EXTRAPOLATED,
    TRACK_MID_WHITEOUT
} track_mid_src_enum;

typedef enum
{
    TRACK_PATH_LOST = 0,
    TRACK_PATH_NORMAL,
    TRACK_PATH_HOLD,
    TRACK_PATH_RECOVERY,
    TRACK_PATH_WHITEOUT_FOLLOW
} track_path_state_enum;

typedef enum
{
    TRACK_WFOL_NONE = 0,             // 普通观测有效或 WFOL 已接受
    TRACK_WFOL_NO_WHITEOUT,
    TRACK_WFOL_OVEREXPOSED,
    TRACK_WFOL_NO_HISTORY_OR_LOST,
    TRACK_WFOL_NO_SINGLE_EDGE,
    TRACK_WFOL_NOT_ENOUGH_ROWS,
    TRACK_WFOL_DEV_JUMP
} track_wfol_reject_enum;

/* 白段端点采用闭区间：width=end-start+1，相邻黑缝=next_start-current_end-1。 */
typedef struct
{
    uint8  run_start[TRACK_MAX_RUNS];
    uint8  run_end[TRACK_MAX_RUNS];
    int16  leftmost;                 // 无白段时为 -1
    int16  rightmost;                // 无白段时为 -1
    uint8  stored_run_count;         // 已保存、可供旧普通循迹使用的前 8 段
    uint8  total_run_count;          // 完整扫描得到的白段数，188 像素最多 94 段
    uint8  white_sum;
    uint8  largest_width;
    uint8  left_touch;
    uint8  right_touch;
    uint8  valid;
    uint8  overflow;
} track_row_features_t;

typedef struct
{
    uint32 frame_id;
    uint32 timestamp_ms;
    uint8  threshold;
    uint8  valid;
    uint8  overflow_rows;
    uint8  max_run_count;
    track_row_features_t rows[TRACK_H];
} track_frame_features_t;

//====================================================3. 处理结果======================================================
extern uint8  track_threshold;
extern uint8  track_bin_pct[5];
extern uint8  track_thr_manual;
extern uint8  track_left[TRACK_H];
extern uint8  track_right[TRACK_H];
extern uint8  track_mid[TRACK_H];
extern uint8  track_mid_fixed[TRACK_H];
extern uint8  track_half_width[TRACK_H];
extern uint8  track_left_src[TRACK_H];
extern uint8  track_right_src[TRACK_H];
extern uint8  track_mid_src[TRACK_H];
extern uint8  track_edge_valid[TRACK_H];
extern uint8  track_mid_uniform[TRACK_UNIFORM_NUM];
extern int16  track_dev;
extern int16  track_dev_norm;
extern int16  track_trend;
extern uint8  track_lost_flag;
extern uint8  track_narrow_flag;
extern uint8  track_overexposed;
extern int8   track_obstacle_side;
extern uint8  track_mean;
extern uint8  track_dark_pct;
extern uint8  track_lookahead_row;
extern uint8  track_whiteout_rows;
extern uint8  track_whiteout_run_max;
extern uint8  track_measured_rows;
extern uint8  track_control_valid;
extern uint8  track_far_rows;
extern uint8  track_near_rows;
extern uint8  track_path_state;
extern uint8  track_path_confidence;
extern uint32 track_path_hold_ms;
extern uint32 track_frame_stamp_ms;
extern int8   track_whiteout_follow_side;
extern uint8  track_whiteout_follow_rows;
extern uint32 track_whiteout_follow_ms;

extern track_frame_features_t track_frame_features;
extern uint8 track_reference_mid[TRACK_H];       // 当前帧处理前保存的上一帧稳定中线
extern uint8 track_wfol_reject_reason;
extern uint8 track_far_sample_success;
extern uint8 track_near_sample_success;

//====================================================4. 接口==========================================================
void track_process_frame(const uint8 *image, uint32 frame_id, uint32 now_ms);
void track_process(void);                          // 兼容旧调用；新主循环使用 track_process_frame
void track_set_lookahead(uint8 row);
void track_set_manual_threshold(uint8 thr);
void track_clear(void);

#endif
