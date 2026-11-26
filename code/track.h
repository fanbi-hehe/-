/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 左右边线 -> 中线 -> 偏差 / 元素标志）
* 硬件平台          TC264D 逐飞主板 V2.6 + 总钻风 MT9V03X（188x120 灰度）
* 赛道模型          白色 PVC 路面 + 蓝色背景，赛道两侧没有黑色边界线（见二轮面试规则）
*
* 算法来源
*   1. 逐飞 TC264 工程 image.c 的工程实现：ROI + 大津法 + 逐行白段 + 由近及远连续性跟踪 + 单边补线
*   2. 北科大智能视觉组技术报告的算法思想：逐行跳变点、宽度约束滤干扰、由近及远、
*      只有单边时按"赛道半宽"沿法线平移补出中线、中线均匀化、前瞻行取偏差
*
* 一句话概括
*   大津法切出白路 -> 从画面底部逐行"连续跟踪"白区 -> 每行取左右边界 -> 单边/断线时补线
*   -> 在前瞻行算偏差并归一化 -> 顺带给出十字 / 环岛 / 窄道 / 丢线 / 过曝 标志
********************************************************************************************************************/

#ifndef _track_h_
#define _track_h_

#include "zf_common_headfile.h"

//====================================================1. 图像与 ROI=====================================================
#define TRACK_W                 (MT9V03X_W)             // 图像宽 188
#define TRACK_H                 (MT9V03X_H)             // 图像高 120
#define TRACK_ROI_TOP           (0)                     // 从第几行开始处理: 0 = 整幅图都用上（低机位/全是赛道时用 0）
#define TRACK_MID_STEP          (6)                     // 相邻两行中线最多变化多少像素（防台阶跳变）
#define TRACK_UNIFORM_NUM       (20)                    // 中线均匀化后的采样点数

//====================================================2. 参数==========================================================
#define TRACK_LOOKAHEAD_ROW     (60)                    // 默认前瞻行, 行号越小看得越远
#define TRACK_LOOKAHEAD_MIN     (45)                    // 动态前瞻行的下限
#define TRACK_LOOKAHEAD_MAX     (95)                    // 动态前瞻行的上限
#define TRACK_MIN_WIDTH         (25)                    // 窄于此宽度视为丢线/窄道
#define TRACK_MAX_WIDTH         (150)                   // 宽于此宽度视为十字/宽道
#define TRACK_MAX_RUNS          (8)                     // 每行最多保存的白段数
#define TRACK_BREAK_TOL         (30)                    // 与上一行白段重叠小于 -30 像素判为断线
#define TRACK_SLOPE_LIMIT       (3)                     // 单行边线斜率限幅, 防止断线外推跑飞
#define TRACK_LOST_ROWS         (5)                     // 前瞻行以下有效行少于此数判为丢线
#define TRACK_CROSS_RATIO       (115)                   // 十字横向白带总跨度 / 入路口前赛道宽度
#define TRACK_CROSS_ROWS        (6)                     // 双侧展宽累计行数
#define TRACK_CROSS_BAND_ROWS   (3)                     // 连续横向白带行数
#define TRACK_CROSS_EXTEND      (8)                    // 左右各自相对入口赛道扩出的像素
#define TRACK_CROSS_WIDE_ADD    (10)                    // 横向跨度至少比入口宽度多出的像素
#define TRACK_CROSS_COVER       (70)                    // 横向跨度内有效白区占比，排除分离白块
#define TRACK_CROSS_MIN_RUN     (5)                     // 原始白段最短像素，过滤孤立噪点
#define TRACK_CROSS_NEAR_ROWS   (3)                     // 近端双边有效行数
#define TRACK_CROSS_REF_MAX_AGE (500U)
#define TRACK_CROSS_REF_TOP     (60)
#define TRACK_CROSS_REF_BOTTOM  (80)
#define TRACK_CROSS_REF_WIDTH_MAX (180)                 // 低机位近端参考允许的最大宽度
#define TRACK_ISLAND_MIN_ROWS   (3)
#define TRACK_ISLAND_DIR_VOTES  (2)                    // 十字: 这样的行数多于此值
#define TRACK_OBSTACLE_PCT      (60)                    // 窄道: 行宽小于下方参考行的 60%
#define TRACK_OBSTACLE_ROWS     (8)                     // 窄道: 连续行数多于此值
#define TRACK_OBSTACLE_EDGE     (4)                     // 边线相对下方 15 行内缩超过 4 px 才算被障碍顶住

// 过曝判断: 画面整体很亮 + 阈值顶到上限 + 白区外面已经几乎没有暗像素
#define TRACK_THR_MIN           (50)                    // 大津法阈值下限
#define TRACK_THR_MANUAL        (0)                     // 0 = 自动大津法; 非 0 = 强制用这个阈值(串口 k/l 调)
#define TRACK_THR_MAX           (235)                   // 大津法阈值上限（蓝底亮时要放宽到 230+）
#define TRACK_DARK_LEVEL        (120)
#define TRACK_OVER_MEAN         (225)
#define TRACK_OVER_THR          (230)
#define TRACK_OVER_DARK_PCT     (2)

// V5.2: whiteout is an observation label, not a frame-level fault by itself.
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

//====================================================3. 处理结果======================================================
extern uint8  track_threshold;
extern uint8  track_bin_pct[5];                         // 灰度分布: <100/100-150/150-190/190-215/>215 的百分比
extern uint8  track_thr_manual;                         // 当前手动阈值, 0 = 自动                          // 大津法阈值, 限幅在 [50, 200]
extern uint8  track_left[TRACK_H];                      // 左边线 x（无效行是外推值）
extern uint8  track_right[TRACK_H];                     // 右边线 x
extern uint8  track_mid[TRACK_H];                       // 原始中线 x
extern uint8  track_mid_fixed[TRACK_H];                 // 单边补线后的中线 x
extern uint8  track_half_width[TRACK_H];                // 估计的赛道半宽
extern uint8  track_left_src[TRACK_H];
extern uint8  track_right_src[TRACK_H];
extern uint8  track_mid_src[TRACK_H];
extern uint8  track_edge_valid[TRACK_H];                // 1 = 该行是真实跟踪到的（未外推）
extern uint8  track_mid_uniform[TRACK_UNIFORM_NUM];     // 均匀化后的中线（底->顶）
extern int16  track_dev;                                // 前瞻行偏差(px), 负=赛道偏左, 正=偏右
extern int16  track_dev_norm;                           // 偏差 / 半宽 * 100 (%)
extern int16  track_trend;                              // 远处相对近处的横向变化(px), 用来看弯的急缓
extern uint8  track_lost_flag;                          // 1 = 丢线
/* V5.4 shadow features: observation only, never a direct motor command. */
typedef struct
{
    uint8  cross_rows;
    uint8  cross_span;
    int16  cross_top;
    int16  cross_bottom;
    uint16 cross_ratio_max;       // horizontal span/reference_width * 100
    uint8  cross_band_rows;       // longest continuous transverse white band
    int16  cross_left_extend;     // expansion beyond the saved entry corridor
    int16  cross_right_extend;
    uint8  island_rows;
    uint8  island_span;
    int16  island_top;
    int16  island_bottom;
    int8   island_direction;      // +1 right corridor, -1 left corridor
    uint8  island_gap_avg;
    uint8  island_outer_avg;
} track_element_features_t;

extern track_element_features_t track_element_features;
extern uint8  track_cross_flag;                         // 1 = 十字 / 宽道
extern uint8  track_island_flag;                        // 1 = 环岛入口（中间夹一段蓝底）
extern uint8  track_narrow_flag;                        // 1 = 窄道 / 贴边障碍
extern uint8  track_overexposed;
extern int8   track_obstacle_side;                      // 障碍/窄道在哪一侧: -1 左, +1 右, 0 无/不确定
extern uint8  track_mean;                               // ROI 平均灰度
extern uint8  track_dark_pct;                           // ROI 中暗像素占比 %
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
extern uint32 track_frame_stamp_ms;                      // 当前实际使用的前瞻行
extern int8   track_whiteout_follow_side;                // -1 = 左边线可信，+1 = 右边线可信
extern uint8  track_whiteout_follow_rows;
extern uint32 track_whiteout_follow_ms;

//====================================================4. 接口==========================================================
void track_process(void);                               // 处理一帧（主循环里调用）
void track_set_lookahead(uint8 row);
void track_set_manual_threshold(uint8 thr);             // 0 = 回自动大津法                    // 按速度动态设置前瞻行
void track_clear(void);                                 // 清空结果

#endif
