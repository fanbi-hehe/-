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
#define TRACK_LOOKAHEAD_ROW     (59)                    // V5.4.4: 28cm 机位. 40 是 20cm 机位下实车验证过的标定行;
                                                        //   2026-11-29 直道实拍拟合 a=1390 / v_vp=-26.9, 按"预瞄行模型宽度不变"
                                                        //   换算 y' = -27 + 1.223*(y+30) => 59. 预瞄行的像素偏差/半宽/增益全不变.
#define TRACK_LOOKAHEAD_MIN     (28)                    // V5.9: 30->28; 28 行 = 698 mm, 供 base 32 用
#define TRACK_LOOKAHEAD_MAX     (119)                    // 动态前瞻行的上限
#define TRACK_MIN_WIDTH         (25)                    // 窄于此宽度视为丢线/窄道
#define TRACK_MAX_WIDTH         (150)                   // 宽于此宽度视为无效宽道, 不参与半宽估计
#define TRACK_MAX_RUNS          (8)                     // 每行最多保存的白段数
#define TRACK_RUN_MERGE_GAP     (8)                     // V5.7.2: 两段白之间暗缝 <= 这个宽度就并成一段(px)
                                                        //   赛道是白板拼的, 接缝/胶带/一道阴影会切出几像素的暗带.
                                                        //   一旦被切开, 同一块路面就变成两段, track_edges() 只挑
                                                        //   "包含上一行中点"的那一段 —— 中线锁在小段上, 小段贴边后
                                                        //   track_complete() 又按"边 + 半宽"补, 目标被推出去半宽(59 px),
                                                        //   控制器跟着打死方向. 2026-11-30 夜那次右打就是这么来的.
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
#define TRACK_DEV_STEP_MAX             (6)       // dev 每帧最大变化(px).
#define TRACK_DEV_STEP_MAX_RING        (12)      /* [V5.33] 环岛窗口内回到 13:07 那版的 12:
                                                   * 入环/出环时中线一步跳 40+ px, 6 会把基础环的响应拖后 ~7 帧,
                                                   * 而环岛的偏置/帧数就是按 12 标定的. 环岛外仍是 6. */
                                                  // 2026-12-08: 12 -> 6. 物理上限: ratio 到 0.30 时
                                                  // yaw ≈ 0.96 rad/s, × 前瞻 395 mm = 380 mm/s ≈ 274 px/s
                                                  // ≈ 6 px/帧; 12 等于放过了视觉的假跳变(实测单帧 18 px)
#define TRACK_LOST_HOLD_MS             (60U)     // 2026-12-08: LOST 头 60 ms 保持上一帧 dev/trend.
                                                  // 实测掉线中位 12 帧(0.26 s), 一进来就清零会让转向
                                                  // 一帧从 -210 掉到 0, 恢复再甩回 -280 —— 弯里不丝滑的主因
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
//   2026-11-29 28cm 机位一帧直道实拍: a=1.390, v_vp=-26.9 (R2=0.9999, 96 行) —— 模型是图像空间的,
//   所以抬高机位后不再猜"高度比", 直接拿实帧拟合值, 所有行号用它换算.
#define TRACK_W_VVP             (-27)           // 消失点行号(图像坐标, 允许在画面外); 28cm 实拍拟合 -26.9
#define TRACK_W_A_DEFAULT       (1390U)         // a*1000 默认值(标定量), 首次成功拟合前使用
                                                //   2026-11-29 光心抬到 28cm 后一帧直道实拍拟合: a=1390, R2=0.9999 (96 行)
#define TRACK_W_A_FREEZE        (1)             // V5.4.4 夜: 1 = a 固定为 TRACK_W_A_DEFAULT, 不学习
                                                //   a=W*cos(theta)/h 是安装常量(相机高度/俯角/赛道宽),
                                                //   实测弯道里会漂 +9~32%(弦长), 失明/搬运时会被污染后锁死,
                                                //   所以冻结: 上电即默认值(28cm 机位 1390), 只保留 w_fit 诊断.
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
// 行区间不是随便取的(行号原按 20cm 机位标注; 28cm 机位按 y' = -27 + 1.223*(y+30) 换算, 保持各行模型像素宽度不变).
// w(y) = a*(y-v_vp) 在 20cm 机位 y ≈ 81 处等于画面宽 188; 28cm(a=1390) 要到 y ≈ 108 才等于画面宽,
//   实测底部 100~119 行贴边(整行白). 正常路面本来就比画面窄的行才能判"宽没宽"; 满幅全白的行拿它们判开口
//   等于拿几何必然当异常.
// band 取 20cm:[15,64] -> 28cm:[28,88]: 上界对应模型宽 160 px(留 28 px 余量), 下界模型宽 76 px, 更远处只剩背景/反光.
// near 行 20cm:>=40 -> 28cm:>=59 才算"车已经到开口跟前"; 只有远处几行变宽只是"看见了", 不是"进去了".
// 实测意义: 17 帧元素实拍里, 用 near 判据后十字 5/8、环岛 2/9 命中, 白场 7/7(本来就是白纸),
// 20 cm 标定靶 0/6; 不用 near 判据时环岛的正常路面帧也会被远端亮背景带成假阳性.
#define TRACK_OPEN_ROW_LO       (28)            // 判开口的行区间下界(远处); 20cm 机位是 15
#define TRACK_OPEN_ROW_HI       (88)            // 判开口的行区间上界(近处, 模型宽 160 px); 20cm 机位是 64
#define TRACK_OPEN_NEAR_ROW     (59)            // 记入 open_near 的行号门槛; 20cm 机位是 40
#define TRACK_OPEN_WIDE_PCT     (125)           // 实测宽 >= 模型宽 *125% 判该行张开
#define TRACK_FILL_OPEN_MIN_ROWS (4)            // V5.4.4 白天: 带内张开行 >= 此值才做"开口补线"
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
#define TRACK_FILL_GAP_EN         (1)   /* 2026-12-10: 打开. 环岛窗口内不生效(见 track_fill_gap_mid 开头),
                                         * 所以环岛老方案的测试条件不变. 要退回旧行为改 0 即可. */
#define TRACK_FILL_GAP_MIN_ROWS   (2)   /* 洞 >= 这么多行才补(1 行的交给 la 滑动) */
#define TRACK_FILL_GAP_MAX_ROWS   (34)  /* 洞超过这么多行不补: 透视上已经不是同一条路 */
#define TRACK_FILL_GAP_SLOPE_MAX  (3)   /* 锚点斜率限幅(px/行), 与开口补线一致 */
#define TRACK_FILL_GAP_ANCHOR_PCT (40)  /* 锚点行实测宽 >= 模型宽*40% 才算正常赛道锚点.
                                         * 洞两侧常只剩 6 px 残片(反光/转角外侧), 那种行也标着
                                         * 双边实测, 拿它当锚点会把 dev 补成 +-80 的假值.
                                         * 实测 10:51 那 637 帧: 145 个洞里 48 个是这种残片锚点. */
#define TRACK_LA_SLIDE_MAX        (10)  /* 前瞻点带内(+-TRACK_CONTROL_BAND_HALF)找不到时,
                                         * 最多往外滑多少行; 0 = 关掉滑动 */

extern uint8 track_open_rows;                   // band 内张开行数(含整行全白)
extern uint8 track_open_near;                   // 其中位于 y >= TRACK_OPEN_NEAR_ROW 的行数
extern uint8 track_open_run;                    // 最长连续张开行数
extern uint8 track_open_pct;                    // 最大 实测/模型 百分比(整行全白记 250)
extern uint8 track_open_white;                  // 张开行里"整行全白"的行数
extern int8  track_open_side;                   // 张开偏向: +1 右侧出界, -1 左侧出界, 0 对称/不明

//====================================================2f. V5.12 原始白段几何特征（只观察）=============================
// 目的：给元素层（十字/环岛）提供“形状”量。track_edges 的选段+限幅会把拐点抹平，
//       所以这里在同一帧再扫一遍原始白段，只记录，不改边界/中线/dev，不影响基础循迹。
// 成本：120 行 × 一次白段扫描 ≈ 0.2~0.4 ms。
#define TRACK_GEOM_ENABLE           (1)     // 0 = 不算（省 ~0.3 ms）；1 = 算（只写全局量）
#define TRACK_GEOM_SCAN_LO          (10)    // 扫描行下界（远处）
#define TRACK_GEOM_SCAN_HI          (118)   // 扫描行上界（近处）
#define TRACK_GEOM_JUMP_PX          (6)     // 相邻行边界列差 >= 此值算断点/拐点（188 宽 ≈ 94 宽的 3 列）
#define TRACK_GEOM_LANE_PCT_LO      (50)    // 车道有效：实测宽/模型宽 下限(%)
#define TRACK_GEOM_LANE_PCT_HI      (170)   // 车道有效：上限(%)
#define TRACK_GEOM_CLIP_EDGE        (2)     // 边界 <= 此值 / >= TRACK_W-1-此值 算贴边

extern uint8 track_geom_lane_rows;      // 车道有效行数（不贴边且宽在模型 50%~170%）
extern uint8 track_geom_full_rows;      // 整行全白行数
extern uint8 track_geom_clip_l_run;     // 左侧最长连续贴边行数
extern uint8 track_geom_clip_r_run;     // 右侧最长连续贴边行数
extern uint8 track_geom_lost_l_run;     // 左侧最长连续非实测行数（贴边+外推）
extern uint8 track_geom_lost_r_run;     // 右侧最长连续非实测行数
extern uint8 track_geom_break_l;        // 左边界断点数（|dcol| >= JUMP 的次数）
extern uint8 track_geom_break_r;        // 右边界断点数
extern uint8 track_geom_corner_l_row;   // 左拐点行（0 = 本帧无）
extern uint8 track_geom_corner_l_col;
extern uint8 track_geom_corner_r_row;   // 右拐点行（0 = 本帧无）
extern uint8 track_geom_corner_r_col;
extern uint8 track_geom_valley_row;     // 最宽行（环岛“谷底/口部”候选，0 = 无）
extern uint8 track_geom_valley_w;       // 该行实测宽(px)
extern int8  track_geom_open_side;      // 宽行偏向：-1 只左贴，+1 只右贴，0 对称/无
extern uint8 track_geom_run_max;        // 单行最大白段数（诊断：断点/接缝）

//====================================================2d. V5.4.5 环岛（单侧开口 + 拉线）状态机==============
// 参考 CSDN《智能车学习日记【四】————环岛》的做法, 判据用实测最稳的"单侧开口":
//   环岛入口/出口在图像上都是"某一侧边线连续丢一段(贴边到画面外)" —— 就是开口(死区).
//   开口上沿(远角)/下沿(近角)/长度 + "开口是否连到底部(入环口)":
//     1) 开口两端都有实测行      -> 远处看见环岛入口(SEE/STRAIGHT)
//     2) 开口一直连到近端没有下沿 -> 车已经到了环岛口, 拉线入环(ENTER)
//     3) 开口消失, 岛侧变成连续单边 -> 环内(INNER, 不补线)
//     4) 外沿(出口侧)出现开口     -> 拉线出环(EXIT), 之后摆正/恢复
// 右环岛: 岛在右 => 入口开口在右边线, 出口开口在左边线; 左环岛镜像(track_ring_dir=-1, 串口 '5').
typedef enum
{
    TRACK_RING_NONE = 0,        // 0 不在环岛
    TRACK_RING_SEE,             // 1 远处看见并判出环岛
    TRACK_RING_STRAIGHT,        // 2 环岛直行部分
    TRACK_RING_ENTER,           // 3 拉线转入环岛
    TRACK_RING_INNER,           // 4 环内转弯(不补线)
    TRACK_RING_EXIT,            // 5 拉线出环
    TRACK_RING_ALIGN,           // 6 出环后摆正(继续往出口方向)
    TRACK_RING_GO              // 7 拉线直行, 等中线恢复
} track_ring_phase_enum;

typedef struct
{
    uint8 found;                // 1 = 本帧找到
    uint8 row;                  // 拐点所在行
    uint8 x;                    // 拐点 x
} track_corner_struct;

#define TRACK_RING_ENABLE           (0)         // V5.4.6: 0 = 隔离环岛状态机, 只留拐点/开口诊断
                                                //   2026-11-29 实测: 入口只要 3 帧 gap 就进 SEE, SEE->STRAIGHT 无条件,
                                                //   STRAIGHT 900 ms 兜底强制进 ENTER, INNER 只有出口开口或 9 s 总超时能出;
                                                //   结果整圈 99% 的帧锁在 INNER, base 被 ELEMENT_RING_BASE_SCALE 压到 78%.
                                                //   关掉后 element.c 走自己的 OPEN/RING 判据(V5.4.4 行为), 环岛代码保留待修.
#define TRACK_RING_DIR_DEFAULT      (1)         // +1 = 右环岛(顺时针, 出口左), -1 = 左环岛(镜像)
#define TRACK_CORNER_GAP_MIN        (6)         // 单侧连续"丢边线/贴边"行 >= 此值算一个开口
#define TRACK_CORNER_GAP_MAX        (70)        // 两端都有下沿时开口最长行数(防把底部整片白区当开口)
#define TRACK_CORNER_GAP_OPEN_MAX   (100)       // 开口连到底部(入环口)时的最长行数
#define TRACK_CORNER_GAP_OPEN_TOP   (84)        // 开口连到底部时, 上沿必须高于这一行才算"环岛口";
                                                //   (底部整片白区的上沿在 95~112 行, 必须排除, 否则会被当成出口开口)
#define TRACK_CORNER_ROW_MIN        (6)         // 开口/拐点搜索行区间(行号越大越近; 弯接环岛时开口可能从很远处就出现)
#define TRACK_CORNER_ROW_MAX        (112)
#define TRACK_CORNER_MID_PROM       (7)         // 中拐点(鼓包)突出度(px), 只做诊断/备用
#define TRACK_RING_CONFIRM_FRAMES   (3)         // 判环/失去开口的连续确认帧数
#define TRACK_RING_INNER_MIN_MS     (800U)      // 环内至少待这么久才允许判出口(防一进环就误判出环)
#define TRACK_RING_EXIT_GAP_MIN     (10)        // 出环开口最短行数(底部白区是"连到底"的开口, 不算)
#define TRACK_RING_ENTER_ROW        (44)        // 开口上沿低到这一行 => 准备拉线入环
#define TRACK_RING_INNER_ROW        (60)        // 开口上沿更低 => 直接进环内
#define TRACK_RING_EXIT_ROW         (46)        // 出口侧开口上沿低到这一行 => 拉线出环
#define TRACK_RING_ALIGN_ROW        (58)        // 出口开口上沿过低 => 摆正
#define TRACK_RING_PULL_ENTER_BIAS  (30)        // 入环拉线端点相对开口边线内缩(px)
#define TRACK_RING_PULL_EXIT_BIAS   (30)        // 出环拉线端点相对开口边线内缩(px)
#define TRACK_RING_PULL_UP_ROWS     (25)        // 拉线向远端延伸行数(让前瞻行也落在拉线上)
#define TRACK_RING_TIMEOUT_MS       (9000U)     // 状态机总超时(从 SEE 起算)
#define TRACK_RING_ENTER_TIMEOUT_MS (900U)      // STRAIGHT/ENTER 卡住兜底

extern uint8  track_ring_phase;
extern int8   track_ring_dir;
extern track_corner_struct track_corner_low_l, track_corner_low_r;
extern track_corner_struct track_corner_mid_l, track_corner_mid_r;
extern track_corner_struct track_corner_up_l,  track_corner_up_r;
extern uint8  track_ring_gap_len_l,   track_ring_gap_len_r;
extern uint8  track_ring_gap_open_l,  track_ring_gap_open_r;
void  track_ring_reset(void);
void  track_ring_set_dir(int8 dir);
int8  track_ring_get_dir(void);
void  track_ring_adjust_row_shift(int16 dir);
int16 track_ring_get_row_shift(void);
void  track_set_running(uint8 running);

//====================================================2e. V5.7 十字（主动重建）======================================
// 与 2c 的开口"观测"不同, 这里做的是判决 + 路径生成:
//   1) 逐行把 band 内的行分成三类:
//        OK   双边实测, 两边都没贴边, 宽度 <= 模型 125%
//        OPEN 对称张开: 两边都没贴边但超宽 / 两边都贴边 / 整行全白
//        其他 单边贴边(弯道) 或 断线(反光/阴影) —— 都不算开口
//      单边贴边不算开口, 是十字和"急弯/180"的唯一分界: 弯道只有一边出画面.
//   2) 从近端往远端扫, 取最低的一段连续 OPEN = 十字口. 下沿 = 下拐点, 上沿 = 上拐点.
//   3) 入口 6 行拟合斜率, 出口 3 行拟合斜率, 中间用三次 Hermite 连接(位置+切线连续);
//      出口不可见时按入口斜率延伸, 并把横向偏移限幅在 TRACK_CROSS_MAX_DRIFT 内.
// 为什么不再按"开口持续多久"分类: 11-29 实测 cross_28cm_1 有 62 帧(1.24 s)撑过 250 ms 门槛,
//   于是整个十字被归成 RING, base 被压到 78%, 而且 hold_valid 恒 0 —— 分类只改了标签和速度,
//   路径仍然由 track_fill_open_mid() 的 1 行斜率线性外推给出, 这才是"有些场景能跑、有些跑不了"的原因.
#define TRACK_CROSS_ENABLE          (0)         // 2026-12-10: 锁线那套关掉, 改用下面的拐点+拉满         // 2026-12-10: 移植 V5.19 锁线版, 默认开; 串口 ':' 现场开关
#define TRACK_CROSS_ROW_LO          (34)        // band 下界(远, 约 610 mm)
#define TRACK_CROSS_ROW_HI          (88)        // band 上界(近, 模型宽 160 px); 再近是满幅白, 判不了宽度
#define TRACK_CROSS_TRUST_ROW_HI    (107)       // 入口可信区搜索上界(模型宽 186 px, 再大就必然满幅)
#define TRACK_CROSS_GAP_MIN         (5)         // 最短开口行数
#define TRACK_CROSS_GAP_NEAR_ROW    (28)        // 口部下沿要低到这一行才算"车已到跟前"(28 = band 下界, 等于不限制)
                                                //   V5.7.2: 原来是 40. 2026-11-30 夜实测: 路口变宽的那几行
                                                //   一直落在 28~58 的远半区, gap_lo 到不了 40, 状态机永远不点火.
                                                //   "车还在外面"这道关由 track_cross_ok_below(近端还要有 OK 行)来把,
                                                //   不需要再加一道行号门槛.
#define TRACK_CROSS_OK_BELOW_MIN    (4)         // 入口侧至少这么多行 OK 才允许接管(在 8 行窗口内计, 不要求连续)
#define TRACK_CROSS_OK_BELOW_SPAN   (8)         // 入口侧 OK 行统计窗口(行)
#define TRACK_CROSS_FIT_MIN         (60U)       // V5.7.4: 进 RUN 还要求 w_fit >= 此值(脚下这帧像个正常定宽赛道),
                                                //   这一条把"远区变宽但脚下是好的路面"和"整幅都乱"分开.
#define TRACK_CROSS_KEEP_ROWS       (3)         // V5.7.4: RUN 期间只要 open_rows >= 此值就认为"路口还开着",
                                                //   继续把路画下去; 掉到 0~2 连续 4 帧才退出.
#define TRACK_CROSS_SINGLE_OPEN_PCT (125)       // 单边贴边的行: 实测宽 >= 模型 150% 才算张开
                                                //   2026-11-30 夜补: 原判据"单边贴边一律不算开口"把丁字路口/横向支路
                                                //   整个排除掉了 —— 实测 data/1130,v57 里十字口只往左张开,
                                                //   左边线贴边、右边线实测, 于是每一行都被判成"弯道",
                                                //   连续 OPEN 段被切成 5~7 行, 状态机永远起不来.
                                                //   弯道贴边时宽度只比模型多几 px(边线刚出画面), 到不了 150%,
                                                //   所以这一条仍然把弯道挡在外面.
#define TRACK_CROSS_CONFIRM_FRAMES  (2)         // 进 APPROACH 的连续确认帧数
#define TRACK_CROSS_ON_BAND_ROW     (96)        // 带子近沿顶到窗口下沿 = 车已经骑上去
#define TRACK_CROSS_ON_BAND_ABOVE   (4)         // 骑上带时: 带子远沿**上方**的车道行数
#define TRACK_CROSS_ON_BAND_WFIT    (60U)       // 骑上带时: 宽度模型合格率下限(几何还可信)
#define TRACK_CROSS_DEV_MAX         (25)        // 进十字时 |dev| 上限: 十字是正着进的,
                                                // 环出口/大偏差处不是
#define TRACK_CROSS_CLEAR_FRAMES    (2)         // 出口确认帧（原 4：X2->X3 只隔 0.2 m，4 帧太慢）
#define TRACK_CROSS_BLEND_FRAMES    (16)        // 出口斜坡帧数（8 帧=160ms 在 base20 太陡）
#define TRACK_CROSS_MAX_MS          (3500U)     // 单次接管总时长上限
#define TRACK_CROSS_FIT_ROWS        (6)         // 入口斜率拟合行数(近->远)
#define TRACK_CROSS_EXIT_FIT_ROWS   (3)         // 出口斜率拟合行数
#define TRACK_CROSS_SLOPE_LIMIT     (4000)      // 入口/出口斜率限幅, 单位 0.001 px/行(即 ±4 px/行)
#define TRACK_CROSS_MAX_DRIFT       (70)        // 虚拟出口相对入口的最大横向偏移(px)
#define TRACK_CROSS_OBLIQUE_SLOPE   (2000)      // |斜率| >= 此值(0.001 px/行, 即 2 px/行) 记斜入
#define TRACK_CROSS_OBLIQUE_OFFSET  (20)        // 出口中心与入口延长线偏差 >= 此值 记斜入

// V5.19 十字直线锁线（取代 V5.7 的 Hermite）。判据来自 2026-12-04 手推视频 723 帧离线复算：
//   白带 + 带上下方都有车道行 + 带近沿 >= 36，连续 2 帧 -> 4/4 次十字全部命中、环段零误触。
// 调参顺序：先看 XC/XE 打印（串口），再动这里的数；一次只改一个。
#define TRACK_CROSS_BAND_ROW_LO     (20)        // 白带搜索行区间(远)
#define TRACK_CROSS_BAND_ROW_HI     (104)       // 白带搜索行区间(近)
#define TRACK_CROSS_BAND_MIN_ROWS   (10)       // 白带最短行数（47cm 深的十字实测 26~34 行；7 行的薄白条是环里的假带）         // 白带最短行数
#define TRACK_CROSS_BAND_PCT        (160)       // 实测宽 > 160% 模型算白带
#define TRACK_CROSS_LANE_PCT_LO     (60)        // 车道行: 宽 >= 60% 模型
#define TRACK_CROSS_LANE_PCT_HI     (160)       // 车道行: 宽 <= 160% 模型
#define TRACK_CROSS_LANE_SPAN       (6)         // 带上下各统计几行
#define TRACK_CROSS_LANE_ROW_HI     (110)       // 带下方车道行的搜索下限(再近就是车底)
#define TRACK_CROSS_LANE_MIN        (2)         // 带上下各至少几行车道行
#define TRACK_CROSS_NEAR_GATE       (60)        // 2026-12-10: 36 -> 60. 带近沿必须到车前 40cm 内,
                                                // 否则锁线锚在远处垃圾上(16:25 环出口 gap_lo=37 那两次)
#define TRACK_CROSS_FIT_SPAN        (12)        // 拟合入口直线时在带下方找几行
#define TRACK_CROSS_FIT_MIN_ROWS    (3)         // 最少几行才拟合
#define TRACK_CROSS_LOCK_SLOPE_MAX  (300)       // 锁线斜率上限 0.001 px/行(0.3 px/行).
                                                // 实测真十字 |s| = 10~106; 800 放过了 -538 这种垃圾
#define TRACK_CROSS_EXIT_TOL        (12)        // 出口: 实测中线与锁线差 <= 此值(px)
#define TRACK_CROSS_HOLD_MS         (3200U)     // 单次接管上限(24 速度下 47cm 白带 ~1.0 s)
#define TRACK_CROSS_NOCOVER_MS      (1400U)     // 24 速度: 远端触发后到压上带子约 0.4~0.6 s      // 这么久还没压到前瞻行就放弃
#define TRACK_CROSS_COOLDOWN_MS     (250U)      // 退出冷却（原 800：相邻两个十字只隔 1 s）
#define TRACK_CROSS_GONE_FRAMES     (6)         // 白带消失这么多帧 = 出口（距离事件，和速度无关）
#define TRACK_CROSS_RING_GUARD_MS   (2500U)     // 2026-12-10: 1200 -> 2500. 环出口还要拐 2 s 才出得来

typedef enum
{
    TRACK_CROSS_NONE = 0,       // 0 普通循迹
    TRACK_CROSS_APPROACH,       // 1 已看到十字口, 等确认
    TRACK_CROSS_RUN,            // 2 正在按规划的穿越路径走
    TRACK_CROSS_EXIT            // 3 出口已出现, 融合回基础中线
} track_cross_phase_enum;

typedef enum
{
    TRACK_CROSS_TYPE_NONE = 0,
    TRACK_CROSS_TYPE_STRAIGHT,  // 正入
    TRACK_CROSS_TYPE_OBLIQUE    // 斜入(入口有斜率, 或出口中心明显偏离入口延长线)
} track_cross_type_enum;

extern uint8 track_cross_phase;         // TRACK_CROSS_xxx
extern uint8 track_cross_type;          // TRACK_CROSS_TYPE_xxx
extern uint8 track_cross_gap_lo;        // 口部下沿行号(255 = 本帧没看到)
extern uint8 track_cross_gap_len;       // 开口长度(行)
extern uint8 track_cross_exit_row;      // 本帧出口锚点行号(255 = 用的虚拟出口)
extern int16 track_cross_slope;         // 本帧入口斜率, 单位 0.001 px/行(正 = 往右下)
extern uint8 track_cross_path_rows;     // 本帧被元素路径覆盖的行数(0 = 没接管)

/* ---- 2026-12-10: 找拐点 + 补边线(拉满) 版十字 -------------------------
 * 每帧独立, 无状态机. 两侧都找到拐点(边线跳变量 >= JUMP_PX) 就当十字,
 * 把拐点上方的实测边线竖直拉满到图像底部, 其余交给 track_complete().
 * 现场 16:22 真十字帧实测: maxdL 11~28, maxdR 27~39, 68% 像素饱和(>=250). */
#define TRACK_CROSS_FILL_EN       (1)        /* 2026-12-10: 只在看到对面拐点时补 */        /* 2026-12-10: 先关, 救车 */       // 0 = 关
#define TRACK_CROSS_FILL_ROW_LO   (16)      // 找丢线区的行区间(远)
#define TRACK_CROSS_FILL_ROW_HI   (106)     // 找丢线区的行区间(近)
#define TRACK_CROSS_FILL_FOOT_LO  (106)     // "脚下"窗口: 斜率锚点只从这里出(该侧实测行)
#define TRACK_CROSS_FILL_FOOT_HI  (119)
#define TRACK_CROSS_FILL_FOOT_MIN (4)       // 脚下窗口里该侧至少要这么多实测行
#define TRACK_CROSS_FILL_GAP_MIN  (6)       // 单侧连续丢线多少行才补
#define TRACK_CROSS_FILL_DEV_MAX  (60)      // |dev| 上限(只做安全兜底)
#define TRACK_CROSS_FILL_SLOPE_MAX (400)    // 斜率上限 0.4 px/行
#define TRACK_CROSS_FILL_EXTEND_MAX (14)    // 从锚点往上最多外推这么多行(再远斜率误差太大)
#define TRACK_CROSS_FILL_RESID_MAX  (3.0f)  // 拟合野点门限(px)
#define TRACK_CROSS_FILL_KSTEP_MAX  (30)    // 斜率每帧最多变化(0.001 px/行)
extern uint8 track_cross_fill_rows;     // 本帧补边线的行数(0 = 没补)
extern uint8 track_cross_fill_mode;     // 1 = 脚下斜率延长

extern uint8 track_debug_w_resid;       // 实测宽相对"冻结 a"的合格行占比(%), 用来验 a=1390
void  track_cross_reset(void);
void  track_cross_set_enable(uint8 en);     // V5.19: 运行期开关(串口 '3'), 默认 TRACK_CROSS_ENABLE
uint8 track_cross_get_enable(void);

// V5.4.4: 用上一帧的开口量反过来闸住 a 的学习.
// 2026-11-29 实测: 十字 6 帧自由拟合出 a=1729~2029(比标定值高 2%~19%), w_fit 却有 61~89 ——
// 因为 a 是从本帧中位数拟合来的, 整帧一起变宽时它会把"变宽"吸收成"a 变大了", 闸门拦不住.
// 而 a 一旦被开口帧带大, 退出元素后所有行的半宽都会偏大, 中线整体偏。
// 所以开口明显的帧一律不学 a, 只保留原值。
#define TRACK_W_SKIP_OPEN_ROWS  (8U)            // 上一帧张开行数 >= 此值则本帧不更新 a

// V5.4.2/V5.4.3 诊断量
extern uint16 track_debug_w_est;                // V5.4.4 起: 前瞻行的期望宽度(px), 可超画面宽, 最大 480
extern uint8  track_debug_la_src;               // 本帧   前瞻行中线的来源(TRACK_MID_xxx)
extern uint16 track_debug_w_a_milli;            // 本帧实际使用的 a*1000
extern uint8  track_debug_w_fit;                // 本帧拟合合格行占比(%), 0 = 本帧未更新
extern uint8  track_debug_gap_fill;            /* 2026-12-10: 本帧空档补线补的行数 */
extern uint8  track_debug_la_slide;           /* 2026-12-10: 本帧前瞻点往外滑了几行 */
extern uint8  track_debug_w_valid;              // 1 = 本帧的 a 已被实帧确认; 0 = 仍在用默认 a
// V5.4.6: 前瞻调度的曲率观测量(三点二阶差分, 见 track_curvature_scan)
extern int16  track_debug_curv_d2;              // x'' 的离散二阶差分(px, 跨 3 个采样点 = 18.8 行), 有符号
extern uint8  track_debug_curv_ok;              // 1 = 至少有一组三点全部来自实测(BOTH/SINGLE)
extern uint8  track_debug_curv_n;               // 本帧有效三点组数 0~3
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
    TRACK_MID_WHITEOUT,
    TRACK_MID_ELEMENT          // V5.7: 元素层规划的穿越路径(十字). 不是实测, 但有几何依据.
                               //   和 SINGLE_ESTIMATED 的区别: 那个是"补出来的", 这个是"算出来的".
                               //   控制层可以信(不会触发 HOLD/LOST), 但宽度模型/曲率/单边跟随都不采信.
} track_mid_src_enum;

typedef enum
{
    TRACK_PATH_LOST = 0,
    TRACK_PATH_NORMAL,
    TRACK_PATH_HOLD,
    TRACK_PATH_RECOVERY,
    TRACK_PATH_WHITEOUT_FOLLOW
} track_path_state_enum;

/* ---- 2026-12-08: 中线整体拟合 (S 弯 / 曲率) ------------------------------
 * 扫描出来的是"一条线", 不是一个点: 前瞻行附近每一行只要中线来源有效就是一个观测.
 * 对 u = y - la 做最小二乘二次拟合  x(u) = c0 + c1*u + c2*u^2, 一次给出三个量,
 * 而且三者出自同一份数据 (旧的 dev 取一点, trend 取两点, d2 取三点, 三个算法三个噪声):
 *     dev   = c0 - W/2               前瞻行的横向偏差 (与旧 dev 同量纲)
 *     trend = x(la) - x(la+SPAN)     与旧 trend 同量纲 (far - near), Kt/Kff 不用改
 *     curv  = 2*c2 * 1000            px/行^2 x1000, 正 = 行号变大中线往右 (与 d2 同号)
 * 质量: fit_rows 参与行数, fit_rms 残差(px x10). 两者都合格才采用; 否则这一帧退回
 * 原来的两点法 —— 拟合不能把"看不清"变成"看起来很顺".
 * 为什么值得: 旧 trend 是相隔 30 行的两个点相减, 单点噪声直接放大成 1/30 的斜率噪声;
 * 拟合用 40 行左右, 残差还能当场算出来, 顺便把曲率一起给出来 (曲率前馈就用它).
 * `&` 现场开关, 便于 A/B. */
/* ---- 2026-12-08: trend 看前方 ------------------------------------------
 * 原来的 trend = mid(la) - mid(la+30), 两个点都落在车前 270~395 mm, 也就是"后方";
 * 窄口/弯的信息在 500 mm 以外, 从来没被取过 —— 用移植版原样跑现场帧,
 * dev=+4 / trend=-5, 判成"居中直道", 而窄口中心其实偏左 13 px.
 * 改成 trend = mid(la-30) - mid(la) (690 mm 与 395 mm 的差), 符号约定不变
 * (都是"远的减近的"), Kt/Kff 不用动. 采不到时退回原定义, 再不行用拟合值. */
/* ---- 2026-12-08: 全白直行(十字 / 大片白) -------------------------------
 * 白区里中线没有意义. 与其让它按单边补线去"补"出一条可能是弯的线, 不如直接走直线:
 *   条件  白行 >= ROWS, 未过曝, 且实测行 < MIN_ROWS (有一把实测行就说明路面回来了)
 *   动作  dev/norm/trend 归零, 状态保持 NORMAL, 速度不动
 *   防呆  连续超过 MAX_MS 就放弃, 交回原来的 LOST / 停车逻辑
 * dev 的帧间限幅(6 px/帧)照常生效, 所以进白区的过渡是平滑的. */
#define TRACK_WHITE_STRAIGHT_EN         (1)
#define TRACK_WHITE_STRAIGHT_ROWS       (12U)
#define TRACK_WHITE_STRAIGHT_MIN_ROWS   (8U)    /* 白行下限: 低于此说明是"黑的看不见", 该走 LOST */
#define TRACK_WHITE_STRAIGHT_CONFIRM_MS (40U)   /* 连续确认: 单帧反光不生效 */
#define TRACK_WHITE_STRAIGHT_MAX_MS     (1500U)
extern uint8 track_white_straight;                      // 1 = 本帧按全白直行处理
#define TRACK_BLIND_W_PCT       (130)                   // 实测: 正常车道 88~100%, 白带 133~158% -> 130 是干净的分界                   // 前瞻行实测宽 > 模型宽 x 此%=盲区(白带边界)
#define TRACK_BLIND_HOLD_EN     (1)                     /* 2026-12-10: 盲区保持原曲率(原来那套) */
#define TRACK_FAR_PAIR_ROW_LO   (20)                    /* "对面拐点"搜索区间 */
#define TRACK_FAR_PAIR_ROW_HI   (52)
#define TRACK_FAR_PAIR_MIN_ROWS (4)                     /* 两侧都实测的行数 >= 此值 -> 对面可见 */
extern uint8 track_blind;                               // 1 = 十字盲区
extern uint8 track_far_pair;                            // 1 = 对面拐点可见(可以补线了)

#define TRACK_TREND_AHEAD       (1)
#define TRACK_TREND_AHEAD_SPAN  (30)    // 往前看几行(行号减).
                                        // 2026-12-08 23:00 试过 40: 现场两帧上 trend 反而变小
                                        // (30 行 -15 / 40 行 -13), 因为 row 19~29 的中线已经饱和在 82~84,
                                        // 再往远处看没有新信息. 所以要打得更早得加增益, 不是加跨度.
#define TRACK_TREND_AHEAD_MAX   (80)    // |远端 与 la 的中线差| 超过此值不可信(单边/出画).
                                        // 跨度加到 40 行后, 合法差值也变大, 60 -> 80.

#define TRACK_FIT_ENABLE        (1)
#define TRACK_FIT_UP            (16)     // 前瞻行往上(远处)取几行 (2026-12-08: 20->16, 收窄平均跨度)
#define TRACK_FIT_DOWN          (22)     // 往下(近处)取几行 (2026-12-08: 28->22)
#define TRACK_FIT_MIN_ROWS      (10U)    // 至少几行才采用
#define TRACK_FIT_MIN_SPAN      (16)     // 参与行必须跨多少行(防止全挤在一侧)
#define TRACK_FIT_RMS_MAX       (35)     // 残差上限, px x10 (= 3.5 px)
#define TRACK_FIT_TREND_SPAN    (30)     // trend 的跨行数, 与旧 near = la+30 对齐
#define TRACK_FIT_SEG_MIN_ROWS  (7U)     // 近/远分段各自的最少行数
#define TRACK_FIT_SEG_MIN_SPAN  (6)      // 分段最少跨度(行)
#define TRACK_FIT_S_MIN         (25)     // S 判定: 两段曲率都 >= 这个数才算"真有拐点"(x1000)

#define TRACK_FIT_CURV_MAX      (400)    // |curv| 上限 (px/行^2 x1000)

extern int16  track_fit_dev;                    // 拟合给出的前瞻行偏差(px)
extern int16  track_fit_trend;                  // 拟合给出的 far-near(px), 与旧 trend 同量纲
extern int16  track_fit_curv;                   // 拟合曲率(px/行^2 x1000)
extern uint8  track_fit_rows;                   // 本帧参与拟合的行数
extern uint8  track_fit_rms;                    // 本帧拟合残差(px x10)
extern uint8  track_fit_ok;                     // 1 = 本帧拟合可用
extern int16  track_fit_curv_near;               // 近段(la+2..la+22)曲率 x1000
extern int16  track_fit_curv_far;                // 远段(la-16..la-2)曲率 x1000
extern uint8  track_fit_s;                       // 1 = 两段曲率反号(S 弯/拐点)

void  track_fit_set_enable(uint8 en);           // 串口 `&`
uint8 track_fit_get_enable(void);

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
extern int16  track_trend_lag;                          // [V5.33] 老定义 trend = mid(la)-mid(la+30),
                                                        //   只给环岛窗口的 13:07 转向律用; 基础环用上面那个(看前方)                              // 远处相对近处的横向变化(px), 用来看弯的急缓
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
