/*********************************************************************************************************************
* 文件名称          track
* 功能说明          摄像头赛道识别（灰度图 -> 二值化 -> 左右边线 -> 中线 -> 偏差 / 路径状态）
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
*   -> 在前瞻行算偏差并归一化 -> 顺带给出窄道 / 丢线 / 过曝 标志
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
#define TRACK_LOOKAHEAD_ROW     (60)                    // 默认前瞻行, 越小看近处、越大看远处（低机位太远只剩细缝, 噪声大）
#define TRACK_LOOKAHEAD_MIN     (25)                    // 动态前瞻行的下限
#define TRACK_LOOKAHEAD_MAX     (95)                    // 动态前瞻行的上限
#define TRACK_MIN_WIDTH         (25)                    // 窄于此宽度视为丢线/窄道
#define TRACK_MAX_WIDTH         (150)                   // 宽于此宽度视为无效宽道, 不参与半宽估计
#define TRACK_MAX_RUNS          (8)                     // 每行最多保存的白段数
#define TRACK_BREAK_TOL         (30)                    // 与上一行白段重叠小于 -30 像素判为断线
#define TRACK_SLOPE_LIMIT       (3)                     // 单行边线斜率限幅, 防止断线外推跑飞
#define TRACK_LOST_ROWS         (5)                     // 前瞻行以下有效行少于此数判为丢线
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

// V5.4.2: 时间维防护. V5.4.1 及以前只有行间平滑, 没有帧间平滑, 视觉单帧跳变会直接进控制器.
#define TRACK_DEV_STEP_MAX             (12)      // dev 每帧最大变化(px); 实测 20 ms 车走不到 1 px
#define TRACK_WFOL_TREND_DECAY_MS      (400U)    // WFOL 持续超过此毫秒后, 冻结趋势开始衰减
#define TRACK_WFOL_TREND_DECAY_NUM     (97)      // 每个控制帧保留 97/100
#define TRACK_WFOL_TREND_DECAY_DEN     (100)

//====================================================2b. V5.4.3 宽度模型==============================================
// w(y) = a * (y - v_vp)
//   针孔相机 + 水平地面 + 定宽赛道 => 每行像素宽度对行号是仿射的, 不是"随行粗略变化".
//   v5.4.2 及以前用一个全局最大宽度铺满 120 行, 等于"用与行无关的量补与行相关的几何";
//   误差随行号单调增大, 在 LA 行附近最大(实测中位 30 px).
//   v_vp = 消失点行号, 只由俯角决定, 当常量;
//   a    = W*cos(theta)/h, 由赛道宽度/相机高度/俯角合成, 每帧用"双边实测行"估一次.
//   2026-11-28 实帧拟合: a≈1.67~1.78, v_vp≈-27~-33 (5 帧环岛/R2>0.99), 故默认 1.70 / -30.
#define TRACK_W_VVP             (-30)           // 消失点行号(图像坐标, 允许在画面外)
#define TRACK_W_A_DEFAULT       (1700U)         // a*1000 默认值(标定量), 首次成功拟合前使用
#define TRACK_W_A_ABS_MIN       (300U)          // a*1000 绝对下限
#define TRACK_W_A_ABS_MAX       (4000U)         // a*1000 绝对上限
#define TRACK_W_A_RATCHET_LO    (50U)           // 已有效时相对当前值允许的下沿(%)
#define TRACK_W_A_RATCHET_HI    (200U)          // 上沿(%)
#define TRACK_W_A_CONFIRM       (3U)            // 首次确定 a 需要 3 次互相一致的有效观测(不要求相邻帧)
#define TRACK_W_A_LP_DEN        (8U)            // a 的一阶低通分母
#define TRACK_W_SPAN_MIN        (20)            // (y - v_vp) 下限, 防止远处除小数
#define TRACK_W_ROW_MIN         (10)            // 参与拟合的单行宽度下限
#define TRACK_W_FIT_MIN_ROWS    (10U)           // 参与拟合的最少有效行数
#define TRACK_W_FIT_MIN_PCT     (80U)           // 残差合格行占比门槛(%), 不过则不更新 a
#define TRACK_W_MIN_PX          (3U)            // 逐行宽度下限
// V5.4.4: 模型宽的上限只用来"存得进 uint8 的 track_half_width[]"(480>>1 = 240), 不是物理约束。
// 以前误用 TRACK_W-2 当上限, 等于把"整条路面的投影宽度"当成"画面里能看到的像素数",
// 近处行因此被压掉 13~33 px; 而 a 一旦超过 1720, uint8 还会在底行回绕(1800 -> 268 -> 12)。
#define TRACK_W_MODEL_MAX       (480U)

//====================================================2c. V5.4.4 开口(几何失效)观测====================================
// 上面的透视模型给了两样东西: 一是逐行半宽, 二是"这一帧像不像一条定宽赛道"的判据.
// 十字和环岛的共同点不是"长得像某个形状", 而是"这条赛道在这一帧里模型撑不住":
//   实测宽度远大于 w(y), 或者整行全白(路面比画面还宽). 两者都会让单边补线的半宽失效,
//   也都会让中线在没有真实几何的情况下被合成出来.
// 所以本文件只负责把这件事量化成帧级观测量, 不做任何判决; 判决(十字/环岛)放在 element.c,
// 靠时间维去分: 开口一闪而过 = 十字/通过型开口, 一直开着 = 环岛.
//
// 行区间不是随便取的. w(y) = a*(y-v_vp) 在 y ≈ 81 处等于画面宽 188, 也就是说:
//   y < 81 的行, 正常路面本来就应该比画面窄 —— 只有这些行能判"宽没宽";
//   y > 81 的行本来就是满幅全白, 拿它们判开口等于拿几何必然当异常.
// band 取 [15, 64]: 上界 64 对应模型宽 160 px(留 28 px 余量), 下界 15 约 1.1 m, 更远处只剩背景/反光.
// near 行(>= 40, 约 0.55 m 以内)才算"车已经到开口跟前"; 只有远处几行变宽只是"看见了", 不是"进去了".
// 实测意义: 17 帧元素实拍里, 用 near 判据后十字 5/8、环岛 2/9 命中, 白场 7/7(本来就是白纸),
// 20 cm 标定靶 0/6; 不用 near 判据时环岛的正常路面帧也会被远端亮背景带成假阳性.
#define TRACK_OPEN_ROW_LO       (15)            // 判开口的行区间下界(远处)
#define TRACK_OPEN_ROW_HI       (64)            // 判开口的行区间上界(近处, 模型宽 160 px)
#define TRACK_OPEN_NEAR_ROW     (40)            // 记入 open_near 的行号门槛
#define TRACK_OPEN_WIDE_PCT     (125)           // 实测宽 >= 模型宽 *125% 判该行张开

extern uint8 track_open_rows;                   // band 内张开行数(含整行全白)
extern uint8 track_open_near;                   // 其中位于 y >= TRACK_OPEN_NEAR_ROW 的行数
extern uint8 track_open_run;                    // 最长连续张开行数
extern uint8 track_open_pct;                    // 最大 实测/模型 百分比(整行全白记 250)
extern uint8 track_open_white;                  // 张开行里"整行全白"的行数
extern int8  track_open_side;                   // 张开偏向: +1 右侧出界, -1 左侧出界, 0 对称/不明

// V5.4.4: 用上一帧的开口量反过来闸住 a 的学习.
// 2026-11-29 实测: 十字 6 帧自由拟合出 a=1729~2029(比标定值高 2%~19%), w_fit 却有 61~89 ——
// 因为 a 是从本帧中位数拟合来的, 整帧一起变宽时它会把"变宽"吸收成"a 变大了", 闸门拦不住.
// 而 a 一旦被开口帧带大, 退出元素后所有行的半宽都会偏大, 中线整体偏。
// 所以开口明显的帧一律不学 a, 只保留原值。
#define TRACK_W_SKIP_OPEN_ROWS  (8U)            // 上一帧张开行数 >= 此值则本帧不更新 a

// V5.4.2/V5.4.3 诊断量
extern uint16 track_debug_w_est;                // V5.4.4 起: 前瞻行的期望宽度(px), 可超画面宽, 最大 480
extern uint8  track_debug_la_src;               // 本帧前瞻行中线的来源(TRACK_MID_xxx)
extern uint16 track_debug_w_a_milli;            // 本帧实际使用的 a*1000
extern uint8  track_debug_w_fit;                // 本帧拟合合格行占比(%), 0 = 本帧未更新
extern uint8  track_debug_w_valid;              // 1 = 本帧的 a 已被实帧确认; 0 = 仍在用默认 a
extern int16  track_dev_raw;                    // 帧间限幅之前的原始偏差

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
