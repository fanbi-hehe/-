/*********************************************************************************************************************
* 文件名            element_ref
* 功能说明          元素层参考移植：环岛（LiuSoso2007 TC264-ZongZuanFeng-Camera-Car 的 Camera.c）
* 硬件平台          TC264D 逐飞 V2.6 + 总钻风 MT9V03X（188x120 灰度）
*
* 移植说明
*   参考工程用的是 188x120 原图 -> 94x60 压缩二值图（CameraGetBinaryImage），
*   Pixle[row][col]=1 表示亮（白色赛道），=0 表示暗（背景 / 岛）。
*   本文件直接在 188x120 原图上工作：
*     - 行/列阈值一律 = 参考值 x2（下表中每项都写了 "原值 / 换算值"）；
*     - 像素访问 EREF_PIX(y,x) 现算（gray > track_threshold ? 1 : 0），
*       不额外占 22.5 KB 的二值图 RAM；
*     - 结构映射：
*         ImageDeal[row].LeftBorder/RightBorder  ->  track_left[y] / track_right[y]
*         ImageDeal[row].Center                  ->  track_mid_fixed[y]
*         IsLeftFind/IsRightFind == 'T'          ->  track_*_src[y] == TRACK_EDGE_MEASURED
*         ImageSensorMid(47)                     ->  94
*         LCDW / LCDH                            ->  188 / 120
*         SCAN_BASE_START_ROW(59) / END(55)      ->  118 / 110
*         Half_Bend_Wide[]（94 宽手工表）         ->  EREF_HALF_BEND(y) 见下
*   补出来的中线一定标 TRACK_MID_SINGLE_ESTIMATED + track_mid_filled=1，绝不冒充实测。
*
* 范围（2026-12-03 与 lead 对齐）
*   本文件只做**环岛**（8 态状态机 + 断点/丢线初判 + 谷底/入口拐点 + EXIT1/EXIT2/RECOVERY + 两点拉线补线）。
*   十字**不移植**参考的“稳定行+列跳变+两点连线”：
*     lead 用 ref_cross_probe.py 在 0211 十字录像上实测，换到 188x120 后 711 帧只命中 0~2 帧
*     （stable 5/6/8 x jump 4/6 都试过）；我们 28cm + 白 PVC 过曝，路口两侧边界是被整片白/斜入
*     吃掉的，不存在“干净直线上的列突跳”。十字继续走 element.c V5.14 的几何失效判据。
*   斑马线 / 车库 / 长直道 / 弯道 不移植。
*
* 调用
*   由 track.c 的 track_process() 在 track_geom_scan() 之后、track_limit_slew() 之前调用：
*       element_ref_process();
*   给 element.c 的查询：
*       element_ref_ring_active() / element_ref_ring_dir() / element_ref_ring_phase() /
*       element_ref_cross_active() / element_ref_should_hold()
********************************************************************************************************************/

#ifndef _ELEMENT_REF_H_
#define _ELEMENT_REF_H_

#include "code/track.h"

/* ================================ 坐标系与限幅 ================================ */
#define EREF_W                  188
#define EREF_H                  120
#define EREF_MID                (EREF_W / 2)        /* 参考 ImageSensorMid=47 -> 94 */
#define EREF_BASE_ROW           118                 /* 参考 SCAN_BASE_START_ROW=59 -> 118 */
#define EREF_SCAN_START_ROW     108                 /* 参考 Get_AllLine 起点 54 -> 108 */
#define EREF_SCAN_TOP_ROW       18                  /* 参考扫描上界 9 -> 18 */
#define EREF_LIMIT_LEFT         1                   /* 参考 LimitL: >=1 */
#define EREF_LIMIT_RIGHT        186                 /* 参考 LimitH: <=LCDW-2(92) -> 186（我们的坏列在 187） */

/* ================================ 圆环：断点 / 丢线 ================================ */
#define EREF_JUMP_THRESHOLD     2                   /* 参考 RING_JUMP_THRESHOLD=1px -> 2px */
#define EREF_JUMP_SCAN_MIN_ROW  14                  /* 参考 7  -> 14 */
#define EREF_JUMP_SCAN_MAX_ROW  80                  /* 参考 40 -> 80 */
#define EREF_HOMESIDE_MIN_ROW   20                  /* 参考 10 -> 20 */
#define EREF_HOMESIDE_MAX_ROW   70                  /* 参考 35 -> 70 */
#define EREF_HOMESIDE_LOST_TH   16                  /* 参考 8 行 -> 16 行 */
/* [V5.45] 右环单独放宽到 2: 2026-12-10 12:02 单独跑右环时 0 个窗口,
 * 帧上 csim 显示环口处 br=61(本侧整片丢) 但 jR<3 挡住了判据(90% 的帧都卡这一位)。
 * 我们这条赛道右环的内边线是光滑弧, 逐行跳变不到 3 次; 左环够, 所以左环一直正常。 */
/* [V5.54] 锁定门槛: 开口行数要真的开起来。2026-12-10 19:49 右环 #4 在 open=7、本侧只丢 26
 * 的'半口'上被 6 帧确认放过 -> 提前进场, 一圈 4.9 s 就过完(正常是 10.7 s)。
 * 真环岛锁定点 open=22~38, 12-02 那批帧也是 open=35, 都不受影响。 */
#define EREF_LOCK_OPEN_MIN      12U
#define EREF_JUMP_MIN_COUNT_R   2
#define EREF_JUMP_MIN_COUNT     3                   /* 参考 RING_JUMP_MIN_COUNT=3（次数不缩放） */
/* [V5.46] 右环的对侧上限单独放到 3: 12:02 那批帧里右环判据能过, 但 bit3
 * (对侧跳变 + 对侧丢线 > 1) 每两三帧打断一次, 凑不到连续 10 帧, 于是整趟 0 个窗口。 */
#define EREF_JUMP_OTHER_MAX_R   3
#define EREF_JUMP_OTHER_MAX     1                   /* 参考 RING_JUMP_OTHER_MAX=1（次数不缩放） */
#define EREF_OTHER_EDGE_MARGIN  6                   /* 参考 margin=3 px -> 6 px */
#define EREF_OTHER_EDGE_ROWS    6                   /* 参考 ">3 行" -> ">6 行" */
#define EREF_BAND_LOST_MIN_ROW  20                  /* 诊断: 边线丢失统计行范围(与 csim bl/br 同口径) */
#define EREF_BAND_LOST_MAX_ROW  80

#define EREF_EDGE_NEAR          8                   /* 参考 "<=4/>=LCDW-5" 的贴边判定 2 倍化 */
#define EREF_ROW50_EDGE         6                   /* 参考 "<=3/>=LCDW-4" -> 6 / 182 */
#define EREF_ENTRY_JUMP_DIST    20                  /* 参考 10 px -> 20 px */
/* 自动调试日志: 状态机切换时 + 环内每 N 帧一行(经 WiFi 0x30 文本通道)
   格式: RSET,ms,new,old,rings,fr,valley,jL,jR,mL,mR,off,open,wfit,bias,bl,br
         R,ms,ph,rings,fr,valley,jL,jR,mL,mR,off,open,wfit,bias,bl,br / RCLR,ms,ph,rings */
#define EREF_LOG_ENABLE        (1)
/* [V5.23] 版本指纹：串口/日志里的 RVER 行就是这串，改环岛行为时顺手改它 */
#define EREF_VERSION_STR       "V5.32"

#define EREF_LOG_DIV           (4U)
/* [V5.47] 右环单独的确认帧数: 10 -> 6。
 * 2026-12-10 12:02 那批帧: 右环判据连续全过最多 6 帧(65..70), 71 帧又 jR<2, 10 帧永远凑不满
 * -> 整趟 0 个窗口, 表现就是"看运气"。左环条件连续成立, 仍用 10U。 */
#define EREF_LOCK_CONFIRM_FRAMES_R 6U
#define EREF_LOCK_CONFIRM_FRAMES 10U                /* [2026-12-03] 入口判据要连续成立这么多帧才真锁定: S 弯顶点只是短暂丢线, 环岛入口能丢好几米 */
#define EREF_ENTRY_OTHER_LOST_MAX 10                /* [2026-12-03 实车数据] 环岛入口"对侧"带内丢线上限: 环岛是单侧丢线(24/7), 十字是两侧对称丢线(37/43) -> 用它对侧<=10 把十字挡掉 */
/* [V5.58] APPROACH 入口判据里 valley 行号的门槛。参考实现是 >68(按它自己的机位),
 * 但 2026-12-10 20:29 这条左环的 valley 一直停在 60 -> 卡在 APPROACH 220 帧进不去。
 * 实测我们这条赛道环口 valley 落在 55~65。 */
#define EREF_ENTRY_VALLEY_ROW      55
#define EREF_ENTRY_LOST_TOL        18               /* [V5.42] 8 -> 18. 实车(12-10 四版对比):
                                                     * 进了 ENTRY 的窗口本侧丢线都升到 61(饱和);
                                                     * 没进的只到 25~28 / 39~42, 而峰值在锁定那几帧就到 56~58,
                                                     * 8 的容差让它们永远差 14~19 行。18 让 39~42 能进,
                                                     * 而出环口那种"本侧掉到 20~25"仍然被挡(25+18=43 < 56).
                                                     * 原注释: 少了 = 这个口正在被甩到车后(出口口), 不拐 */
#define EREF_NEAR_MOUTH_LOST_TH    20               /* [V5.19] APPROACH 里本侧丢线降到 20 行以下 = 正在经过近处出环口
                                                       (峰值一般 56~61, 近口最低 12~17, 所以 20 在两者中间) */
#define EREF_NEAR_MOUTH_FRAMES     3U               /* [V5.19] 连续 3 帧低于上面阈值 = 确认掠过了近口(不废弃窗口) */
#define EREF_RING_EXIT_CLEAN_FRAMES 50U
/* 环岛各相位的转向偏置(千分之转向比, 正=右转; 左环 dir=-1 会自动取负)。
   2026-12-03 实车: 入环时补线把 dev 只拉到 -20(ratio -0.05), 车根本不进环 -> 直接给偏置。 */
#define EREF_STEER_CONFIRM   (0)                 /* 2026-12-03 实车: 出环口也会被锁成假入口, CONFIRM/APPROACH 一律不给转向 */
#define EREF_STEER_APPROACH  (0)
#define EREF_STEER_ENTRY     (100)                /* 2026-12-03 实车: 140 拐得太紧(在圆心转) -> 降到 100 */
/* [V5.56] 环内偏置按方向分开。INSIDE 段原来是 0(转向全交给基础线), 但左环环内
 * 基础线读出来是'直/往右'(19:55 实测 dev -1~+52、turn -2~+130), 车直着冲出去。
 * 右环靠 dev 就有 +104, 不用加。
 * 历史(别丢): 2026-12-08 曾把 INSIDE 设成 150(= 半个满舵), 实车是"拐进去后又一个超级大拐";
 * 之后 INSIDE 一直给 0。所以这次左环只给 40, 不要往 100 以上加。 */
/* [V5.57] 识别到几次环岛之后就自动关掉环岛层(发 r 重置)。 */
#define EREF_RING_USE_MAX    (2U)
#define EREF_STEER_INSIDE_L  (40)
#define EREF_STEER_INSIDE_R  (0)
/* [V5.50] 出环偏置按方向分开: 右环旁边是白柜子, 拐小了直接锁上去; 左环原来偏大。 */
#define EREF_STEER_EXIT1_L   (110)                /* 左环 EXIT1 */
#define EREF_STEER_EXIT2_L   (70)                 /* 左环 EXIT2 */
#define EREF_STEER_EXIT1_R   (145)                /* 右环 EXIT1(原来 120, 加 25) */
#define EREF_STEER_EXIT2_R   (95)                 /* 右环 EXIT2(原来 80, 加 15) */
/* [V5.50] 认出出环点之后先沿当前路径再走几帧, 再开始加出环偏置。
 * 2026-12-10: 识别到出环点的瞬间车其实还在环内, 马上拐会拐早(右环就是拐早+撞柜子)。
 * 10 帧 = 0.2 s, base 15.3 下约 6 cm。 */
/* [V5.52] 出环延迟按方向分开(用户: '右环再调调, 拐弯延时再给一点点') */
#define EREF_EXIT1_DELAY_FRAMES_L (5U)    /* 左环 0.10 s ≈ 3 cm */
#define EREF_EXIT1_DELAY_FRAMES_R (8U)    /* 右环 0.16 s ≈ 5 cm(旁边是白柜子, 宁愿晚拐) */
#define EREF_EXIT1_DELAY_FRAMES   EREF_EXIT1_DELAY_FRAMES_L   /* 兼容旧引用 */
/* 运行时调偏置(串口 / 和 *): 不用重刷就能找值, 掉电恢复上面默认值。 */
#define EREF_STEER_STEP      (20)
#define EREF_ENTRY_CONFIRM_LOST 3                   /* 参考 5 行里 3 行丢线（帧内窗口，不缩放） */

/* ================================ 圆环：出环 / 恢复 ================================ */
#define EREF_EXIT_POINT_HOLD    1U                  /* 参考 RING_EXIT_POINT_HOLD_FRAMES=1（帧数不变） */
/* [V5.43] EXIT1/EXIT2 早退判据: 真实线回来了(白带消失 + 几何恢复)就立刻撤偏置。
 * 2026-12-10 11:47 最后一个右环: EXIT2 还揣着 +50, 而补线已撤、dev 变成 -30,
 * 命令从 +200 甩到 -200, 车冲出赛道。 */
#define EREF_EXIT_CLEAN_OPEN_ROWS    8U
#define EREF_EXIT_CLEAN_WFIT         80U
#define EREF_EXIT_CLEAN_OFF          25
#define EREF_EXIT_CLEAN_FRAMES       3U
#define EREF_EXIT1_SCAN_HI      110                 /* 参考 55 -> 110 */
#define EREF_EXIT1_SCAN_LO      30                  /* 参考 15 -> 30 */
#define EREF_EXIT2_SCAN_HI      90                  /* 参考 45 -> 90 */
#define EREF_EXIT2_COL_SPAN     16                  /* 参考 8 列 -> 16 列 */
#define EREF_EXIT1_LEFT_COL_MAX 120                 /* 参考右环判据 prev_col<60 -> 120 */
#define EREF_EXIT1_RIGHT_COL_MIN 66                 /* 参考左环判据 prev_col>33 -> 66 */
#define EREF_RECOVERY_SCAN_MIN  20                  /* 参考 10 -> 20 */
#define EREF_RECOVERY_SCAN_MAX  100                 /* 参考 50 -> 100 */
#define EREF_RECOVERY_COL_LIMIT 70                  /* 参考 35 -> 70 */
#define EREF_RECOVERY_MAX_COL_DIFF 2                /* 参考 1 -> 2 */
#define EREF_RECOVERY_EXIT_ROW  60                  /* 参考 30 -> 60 */
#define EREF_RECOVERY_RIGHT_EXIT_COL 170            /* 参考 85 -> 170 */
#define EREF_RECOVERY_LEFT_EXIT_COL  16             /* 参考 8  -> 16 */
#define EREF_EXIT2_PASS_ROW     28                  /* 参考 14 -> 28 */

/* ================================ 圆环：补线 ================================ */
#define EREF_FILL_ENTRY_OFFSET  20                  /* 参考 FILL_ENTRY_OFFSET=10 -> 20 */
#define EREF_FILL_INSIDE_OFFSET 28                  /* 参考 FILL_INSIDE_OFFSET=14 -> 28 */
#define EREF_FILL_EXIT1_OFFSET  16                  /* 参考 FILL_EXIT1_OFFSET=8 -> 16 */
#define EREF_FILL_EXIT2_OFFSET  12                  /* 参考 FILL_EXIT2_OFFSET=6 -> 12 */
#define EREF_FILL_RECOVERY_OFFSET 0
/* 参考用 94 宽的 Half_Bend_Wide[] 手工表（近端约 39）；我们取
   max(track_half_width[y], 78) 作为 188 宽上的等价量（39*2=78），
   近端真实半宽更大时用几何半宽。*/
#define EREF_HALF_BEND_MIN      78

/* ================================ 圆环：状态机 ================================ */
#define EREF_RING_CONFIRM_MAX_FRAMES  30U           /* 30 帧(0.6 s)还找不到谷底 -> 放弃这次锁定(多半是出环口/假入口) */
#define EREF_RING_APPROACH_MAX_FRAMES 220U          /* [V5.19] APPROACH 超时 4.4 s(150->220): 现在要等“掠过近口后近口重开”,
                                                       base 14 慢速时 20:14 右环那次的 132 帧会变成 ~170 帧 */
/* [V5.61] ENTRY 最短帧数: 入环偏置 ±100 至少要作用这么久。
 * 2026-12-10 20:54 左环 ENTRY 只有 14 帧(0.28 s), 车没拐进去。 */
#define EREF_RING_ENTRY_MIN_FRAMES    65U   /* 2026-12-10 20:5x 算过账:
                                                  * base 12.6 -> 0.25 m/s; ratio 0.10 对应 R≈0.75 m
                                                  * -> 偏航率 ≈19 deg/s. ENTRY 只有 14 帧(0.28 s) = 5 deg,
                                                  * 30 帧 = 11 deg, 而进环需 20~30 deg -> 至少要 1.2~1.5 s.
                                                  * 跑通的环岛 ENTRY 实测 47~78 帧, 所以取 65. */
#define EREF_RING_ENTRY_MAX_FRAMES    2000U
/* [V5.44] INSIDE 最短帧数: 过关口太快的"出环判据"一律不认。
 * 2026-12-10 11:53 右环 INSIDE 只有 25 / 42 帧(左环 107 / 229): 锁上了、也进了 ENTRY,
 * 但半秒就被 Ring_Find_Exit1_Corners / RXM 判成出环口, 车只"点了一下头". */
/* [V5.59] INSIDE 最短帧数按方向分开。2026-12-10 20:42 那趟:
 *   右环 INSIDE 295~384 帧(5.9~7.7 s) 正常;
 *   左环只有 81~207 帧(1.6~4.1 s), 而且整趟没有一条 RXM —— 是角点判据在 70 帧闸门
 *   一开就命中, 车提前出环。 */
#define EREF_RING_INSIDE_MIN_FRAMES_L 180U
#define EREF_RING_INSIDE_MIN_FRAMES_R  70U
#define EREF_RING_INSIDE_MIN_FRAMES   EREF_RING_INSIDE_MIN_FRAMES_L   /* 兼容旧引用 */
#define EREF_RING_INSIDE_MAX_FRAMES   400U            /* [V5.22] 原来是 2000(等于没有兜底)。
                                                       2026-12-07/08 实车: 出环角点一帧没命中就一直绕岛
                                                       (左环 INSIDE 1453 帧 / 右环 1394 帧 = 29 s 还在转)。
                                                       成功窗口 INSIDE 最长 273 帧(5.5 s)，取 400 帧(8 s) 兜底：
                                                       超了说明已经绕了一圈还没认出出环口，强制走 EXIT1->EXIT2->RECOVERY */
#define EREF_RING_EXIT1_MAX_FRAMES    45U
#define EREF_ENTRY_LATCH_FRAMES          60U      /* [V5.25] 谷底触发锁存 60 帧(1.2 s)：
                                                    谷底和"本侧开口回升"不一定同帧，2026-12-08 左环 13:30:01
                                                    谷底 97 时 bl=0，等 bl 回到 61 时 valley 已掉到 15 → 永远不拐。 */
#define EREF_RING_INSIDE_MOUTH_OPEN      50U      /* [V5.30] 回到 base18 下标定好用的门槛 50(白带全开才拐)；
                                                     25 太早——19:36 数据里左环早拐后车头对墙(19:39:00 窗口 INSIDE 365 帧/RECOVERY 75 帧)。 */
#define EREF_RING_INSIDE_MOUTH_FRAMES    3U       /* [V5.30] 连续 3 帧(和 base18 标定一致) */
#define EREF_RING_INSIDE_MOUTH_MIN_FRAMES 40U     /* [V5.32] 回到 13:07 那版(V5.24)的 40 帧闸门 */
#define EREF_RING_INSIDE_MOUTH_LOW       12U      /* [V5.27] 必须先见过"窄开口"(open<=12)才允许触发，
                                                     防止入环瞬间那段大白带漏进来误触发 */
#define EREF_RING_EXIT1_MIN_FRAMES    10U           /* [V5.22] EXIT1(+100) 至少 10 帧(0.2 s)：
                                                       实车 12 次窗口里 EXIT1 全是 1~2 帧，+100 段只有 20~40 ms，
                                                       等于没给转向；和 V5.20 的 EXIT2 最小帧数同一个道理 */
#define EREF_RING_RECOVERY_WAIT       10U           /* 参考 RING_RECOVERY_ACQUIRE_MAX_FRAMES */
#define EREF_RING_RECOVERY_MIN_FRAMES 15U           /* [V5.28] RECOVERY 至少 15 帧(0.3 s) 才清窗口：
                                                       右环实测 RECOVERY 只 1 帧就清, 车还在出环口、速度锁刚放开
                                                       就跳到阶段速度; 保 0.3 s 让出环在锁速下走完 */
#define EREF_RING_EXIT_COOLDOWN       50U           /* 参考出环冷却 50 帧 */
#define EREF_RING_EXIT2_MAX_FRAMES    60U           /* [我们加的兜底] EXIT2 参考实现没有超时(已知坑); 60 帧 = 1.2 s */
#define EREF_RING_EXIT2_MIN_FRAMES_R  55U          /* [V5.26] 右环(方向 2)的 EXIT2 最短 55 帧(1.1 s)：
                                                       2026-12-08 实车: 右环"完美"那次 EXIT2 是 60 帧(超时) = 1.2 s 的 +50；
                                                       坏的那次 exit2_row_increased 提前成立, EXIT2 只 16 帧(0.32 s) -> 出环口没拐过去、直直冲出赛道。
                                                       左环 EXIT2 18 帧就够(实测正常)，所以只对右环放宽。 */
#define EREF_RING_EXIT2_MIN_FRAMES    15U           /* [V5.20] EXIT2 至少保持 15 帧(0.3 s) 才允许切 RECOVERY：
                                                       出环转向只有 EXIT1(100)/EXIT2(50) 两段(RECOVERY 的 bias 是 0)。
                                                       2026-12-07 实车: 右环 EXIT2 只停 1 帧就被清 -> 没拐出去; 左环自然停 13 帧 -> 能出环 */

/* 8 态（与参考一一对应） */
#define EREF_RING_IDLE      0
#define EREF_RING_CONFIRM   1
#define EREF_RING_APPROACH  2
#define EREF_RING_ENTRY     3
#define EREF_RING_INSIDE    4
#define EREF_RING_EXIT1     5
#define EREF_RING_EXIT2     6
#define EREF_RING_RECOVERY  7

/* ================================ 对外接口 ================================ */
void  element_ref_init(void);
void  element_ref_process(void);                    /* 插在 track_geom_scan() 之后、track_limit_slew() 之前 */
void  element_ref_ring_force(int8 dir);
void  element_ref_ring_use_reset(void);    /* [V5.57] 发 r 时清零环岛计数并解除锁死 */             /* V5.15 融合: V5.14 判到环岛时点火参考状态机 (+1 右 / -1 左) */                    /* 插在 track_geom_scan() 之后、track_limit_slew() 之前 */

uint8 element_ref_ring_active(void);                /* 1 = 圆环已锁定（含全部 8 态） */
uint8 element_ref_ring_candidate(void);             /* V5.21: 初判预确认或已锁定；十字必须立即让位，不能等 CONFIRM */
int8  element_ref_ring_dir(void);                   /* -1 = 左环(参考 direction=1) / +1 = 右环(=2) / 0 */
uint8 element_ref_ring_phase(void);                 /* EREF_RING_xxx */
uint8 element_ref_cross_active(void);               /* 恒 0：十字不在本文件（走 element.c V5.14），保留接口只为对账 */
uint8 element_ref_should_hold(void);                /* 1 = 出环恢复首帧，建议保持上一帧转向 */
int16 element_ref_steer_bias(void);                 /* 千分之转向比偏置: 正=右转, 0=不给 (已按 dir 取号) */
void  element_ref_steer_adjust(int16 delta);         /* 运行时加减所有相位的偏置(钳 0..300) */
int16 element_ref_steer_get(uint8 idx);              /* idx 0..5 = CONFIRM/APPROACH/ENTRY/INSIDE/EXIT1/EXIT2 */

/* ================================ 调试观测量（上车调参用） ================================ */
/* link_wifi.c 示波器 ch1/3/4/5/6/7/9/10/11/12/13 和串口 '?' 都只读这几个接口 */
uint8 element_ref_left_jumps  (void);                /* 本帧左侧边界断点数 */
uint8 element_ref_right_jumps (void);                /* 本帧右侧边界断点数 */
int16 element_ref_miss_left   (void);                /* 本帧本侧丢线行数(左) */
int16 element_ref_miss_right  (void);                /* 本帧本侧丢线行数(右) */
int16 element_ref_off_line    (void);                /* 参考 ImageStatus.OFFLine */
uint8 element_ref_band_lost_l  (void);               /* 20..80 行左边线非实测行数(诊断) */
uint8 element_ref_band_lost_r  (void);               /* 右边线同上 */
int   element_ref_ring_valley  (void);                /* APPROACH 谷底行(px), <0 = 本帧没找到 */
int   element_ref_ring_corner  (void);                /* 入口拐点行, <0 = 无 */
uint16 element_ref_ring_frames (void);               /* 当前相位已持续帧数 */
int16 element_ref_rings        (void);               /* 参考 image_element_rings: 0/1左/2右 */
uint8 element_ref_left_fail    (void);
uint8 element_ref_left_ok      (void);               /* 左环入口判据已连续成立帧数(0..EREF_LOCK_CONFIRM_FRAMES) */
uint8 element_ref_right_ok     (void);               /* 右环同上 */               /* 左环入口判据失败位图: 0=全过; bit0 missR>60 bit1 off>60 bit2 jL<3 bit3 jR其他>1 bit4 对侧贴边 bit5 冷却 bit6 本侧丢线<16 */
uint8 element_ref_right_fail   (void);               /* 右环同上, bit0 missL>30 bit1 off>32 */

#endif
