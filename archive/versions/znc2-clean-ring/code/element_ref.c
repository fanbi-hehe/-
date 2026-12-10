#include "code/element_ref.h"

/* 毫秒 tick(定义在 isr.c, 和 track.c / control.c 一样局部声明) */
extern volatile uint32 system_tick_ms;

/*********************************************************************************************************************
* element_ref.c -- 十字 / 环岛：参考实现移植（LiuSoso2007 TC264-ZongZuanFeng-Camera-Car, Camera.c）
*
* 一切行/列阈值 = 参考（94x60）x2；参考的 8 态圆环状态机、断点/丢线初判、谷底/入口拐点、
* EXIT1/EXIT2/RECOVERY 出环、两点拉线补线、十字"稳定行+列跳变"入口，全部按原结构保留。
*
* 与参考的对应关系见 element_ref.h 顶部注释；下面每个 static 函数上方注明参考函数名与行号。
* 注意：本文件只写 track_mid_fixed / track_mid_src / track_mid_filled 和 track_left/right 的画线值，
*       不把补线行标成"实测"（track_*_src 保持原值），避免污染曲率/宽度模型。
********************************************************************************************************************/

/* track.h 没有导出 track_mid_filled（track.c:27 是全局变量）。这里先本地声明；
   建议后续把它移进 track.h。 */
extern uint8 track_mid_filled[TRACK_H];

/* ======================================== 参考全局量的对应 ======================================== */
#define EREF_LEFT_OK(y)   (TRACK_EDGE_MEASURED == track_left_src[(y)])
#define EREF_RIGHT_OK(y)  (TRACK_EDGE_MEASURED == track_right_src[(y)])
#define EREF_LEFT(y)      ((int)track_left[(y)])
#define EREF_RIGHT(y)     ((int)track_right[(y)])

/* 对参考 Pixle[row][col] 的等价访问：Pixle=1 白(赛道)、0 黑(背景/岛)，并叠加本帧的"画线"覆盖。 */
static int16 s_paint_col[EREF_H];                  /* 本帧被拉线涂白的列，-1 = 无 */

static int eref_pix (int row, int col)
{
    if((row < 0) || (row >= EREF_H) || (col < 0) || (col >= EREF_W))
    {
        return 0;
    }
    if(col == (int)s_paint_col[row])
    {
        return 1;                                   /* 参考实现会把补线画进二值图，这里用覆盖模拟 */
    }
    return (mt9v03x_image[row][col] > track_threshold) ? 1 : 0;
}

/* ======================================== 图像状态（参考 ImageStatus） ======================================== */
static int16 s_off_line;                            /* 参考 ImageStatus.OFFLine */
static int16 s_miss_left;                           /* 参考 ImageStatus.Miss_Left_lines */
static int16 s_miss_right;                          /* 参考 ImageStatus.Miss_Right_lines */
static uint8 s_band_lost_l;                         /* 20..80 行左边线非实测行数(诊断用) */
static uint8 s_band_lost_r;                         /* 20..80 行右边线非实测行数(诊断用) */

/* 参考 Get_AllLine()（Camera.c:350-484）的 OFFLine / Miss_*_lines 部分。
   从 BASE-10 行向上扫，连续丢线计数；跑到"宽 <=16"或"右边界 <=24 / 左边界 >=164"就停。 */
static void eref_status_scan (void)
{
    int row;
    int16 ml = 0;
    int16 mr = 0;
    uint8 lok;
    uint8 rok;

    s_off_line   = EREF_SCAN_TOP_ROW;
    s_miss_left  = 0;
    s_miss_right = 0;

    for(row = EREF_SCAN_START_ROW; row > EREF_SCAN_TOP_ROW; row --)
    {
        lok = EREF_LEFT_OK(row);
        rok = EREF_RIGHT_OK(row);

        ml = (0 != lok) ? 0 : (int16)(ml + 1);
        mr = (0 != rok) ? 0 : (int16)(mr + 1);

        s_miss_left  = ml;
        s_miss_right = mr;
        s_off_line   = (int16)row;

        /* 参考: Miss_L>3 && Miss_R>3 && !(两侧本行都 W) -> 停 */
        if((ml > 3) && (mr > 3) && !((0 == lok) && (0 == rok)))
        {
            break;
        }
        if((EREF_RIGHT(row) - EREF_LEFT(row)) <= 16)
        {
            break;
        }
        if((EREF_RIGHT(row) <= 24) || (EREF_LEFT(row) >= 164))
        {
            break;
        }
    }

    /* 诊断用: 20..80 行左右边线“非实测”行数, 和 csim 输出的 bl/br 同口径 */
    {
        int yy;
        uint8 bl = 0U;
        uint8 br = 0U;

        for(yy = EREF_BAND_LOST_MIN_ROW; yy <= EREF_BAND_LOST_MAX_ROW; yy ++)
        {
            if(TRACK_EDGE_MEASURED != track_left_src[yy])  { bl ++; }
            if(TRACK_EDGE_MEASURED != track_right_src[yy]) { br ++; }
        }
        s_band_lost_l = bl;
        s_band_lost_r = br;
    }
}

/* ======================================== 圆环：画线 / 补线 ======================================== */
#define EREF_LIMIT_BORDER(x) do{ if((x) < EREF_LIMIT_LEFT) (x) = EREF_LIMIT_LEFT; \
                                 if((x) > EREF_LIMIT_RIGHT) (x) = EREF_LIMIT_RIGHT; }while(0)

static int eref_half_bend (int row)
{
    int hw = (int)track_half_width[row];
    return (hw < EREF_HALF_BEND_MIN) ? EREF_HALF_BEND_MIN : hw;
}

/* 参考 Ring_DrawAndUpdate()（Camera.c:1371-1410）：两点直线补线 + 同步写回边界/中线。
   border_side: 'L' / 'R'（0 表示只写中线，不写边界）。 */
static void Ring_DrawAndUpdate (uint8 direction, int s_row, int s_col,
                                int e_row, int e_col, uint8 border_side)
{
    int row;
    int col;
    int r_start;
    int r_end;
    float k;
    int b;

    (void)direction;

    if(s_row < e_row) { r_start = s_row; r_end = e_row; }
    else              { r_start = e_row; r_end = s_row; }

    if(s_row != e_row)
    {
        k = (float)(e_col - s_col) / (float)(e_row - s_row);
        b = s_col - (int)(k * (float)s_row);
    }
    else
    {
        k = 0.0f;
        b = s_col;
    }

    for(row = r_start; row <= r_end; row ++)
    {
        if((row < 0) || (row >= EREF_H))
        {
            continue;
        }
        col = (int)(k * (float)row) + b;

        if((col >= 0) && (col < EREF_W))
        {
            s_paint_col[row] = (int16)col;          /* 等价于参考的 Pixle[row][col] = IMG_WHITE */
        }

        if((row <= EREF_BASE_ROW) && (row > s_off_line) && (col >= 0) && (col < EREF_W))
        {
            if('L' == border_side)
            {
                int l = col;
                EREF_LIMIT_BORDER(l);
                track_left[row] = (uint8)l;
            }
            else if('R' == border_side)
            {
                int r = col;
                EREF_LIMIT_BORDER(r);
                track_right[row] = (uint8)r;
            }
            track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);
        }
    }
}

/* 参考 Ring_Get_Fill_Offset()（Camera.c:1500-1513） */
static int Ring_Get_Fill_Offset (uint8 ring_state)
{
    switch(ring_state)
    {
    case EREF_RING_CONFIRM:
    case EREF_RING_APPROACH: return EREF_FILL_ENTRY_OFFSET;
    case EREF_RING_ENTRY:    return EREF_FILL_ENTRY_OFFSET;
    case EREF_RING_INSIDE:   return EREF_FILL_INSIDE_OFFSET;
    case EREF_RING_EXIT1:    return EREF_FILL_EXIT1_OFFSET;
    case EREF_RING_EXIT2:    return EREF_FILL_EXIT2_OFFSET;
    case EREF_RING_RECOVERY: return EREF_FILL_RECOVERY_OFFSET;
    default:                 return 0;
    }
}

/* 补中线时写"补线"标记：不冒充实测。 */
/* [V5.39] 补线写完之后统一标"来源"。
   原来一律标 TRACK_MID_SINGLE_ESTIMATED，但 track.c 的 track_mid_observed() 要求
   (TRACK_MID_ELEMENT) 或 (track_edge_valid && 实测/单边估计)；
   环岛整幅白时 track_edge_valid=0，于是补了线控制层也读不到 -> la_src=0、dev=0、
   P 项失效（2026-12-10 11:02 左环 ENTRY: dev 恒 0，turn 只剩 bias+trend，车没拐进去）。 */
static void eref_mark_mid_src (uint8 row)
{
    track_mid_src[row] = (uint8)((0 != track_edge_valid[row]) ?
                                 (uint8)TRACK_MID_SINGLE_ESTIMATED :
                                 (uint8)TRACK_MID_ELEMENT);
    track_mid_filled[row] = 1;
}

static void eref_write_mid (int row, int x)
{
    if((row < 0) || (row >= EREF_H))
    {
        return;
    }
    if(x < 0)   { x = 0; }
    if(x > 187) { x = 187; }
    track_mid_fixed[row] = (uint8)x;
    eref_mark_mid_src((uint8)row);
}

/* ======================================== 圆环：状态变量与基元 ======================================== */
static int16 s_rings = 0;                           /* 参考 ImageFlag.image_element_rings: 0/1(左)/2(右) */
static int16 s_ring_phase = EREF_RING_IDLE;         /* 参考 ImageFlag.image_element_rings_flag */
static uint16 s_ring_state_frames = 0U;
static uint8  s_ring_feature_count = 0U;
static uint8  s_ring_edge_squeezed = 0U;
static uint8  s_ring_inside_mouth_frames = 0U;      /* [V5.24] INSIDE 里 open_rows 冲高的连续帧数 */
static int    s_ring_prev_valley_row = -1;
static uint8  s_ring_home_lost_peak = 0U;           /* CONFIRM/APPROACH 期间本侧丢线峰值 */
static uint8  s_ring_approach_close_frames = 0U;    /* V5.19: 本侧丢线连续低于阈值(近处出环口)的帧数 */
static uint8  s_ring_near_mouth_passed = 0U;        /* V5.19: 已经掠过近处那个出环口 */
/* [V5.41] 诊断: APPROACH 入口判据的三条输入, 只给 R 行遥测用 */
static uint8  s_dbg_home_lost = 0U;
static uint8  s_dbg_peak      = 0U;
static uint8  s_dbg_near      = 0U;
/* [V5.43] EXIT1/EXIT2 里"真实线回来了"的连续帧数: 白带消失 + 几何恢复 -> 立刻撤偏置 */
static uint8  s_ring_exit_clean = 0U;
static int    s_ring_entry_corner_row = -1;
static int    s_ring_entry_corner_col = -1;
static int    s_ring_exit1_corner1_row = -1;
static int    s_ring_exit1_corner1_col = -1;
static int    s_ring_exit1_corner2_row = -1;
static int    s_ring_exit1_corner2_col = -1;
static uint8  s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
static uint8  s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
static int    s_ring_recovery_valley_row = -1;
static int    s_ring_recovery_valley_col = -1;
static int    s_ring_prev_recovery_valley_row = -1;
static uint16 s_ring_exit_cooldown = 0U;

static int s_left_jump_other_lost = 0;
static int s_right_jump_other_lost = 0;
/* 十字不移植：没有 s_cross_* 状态 */
static uint8 s_left_jump_count = 0U;
static uint8 s_right_jump_count = 0U;
/* 运行时偏置(上电取 element_ref.h 默认值, 串口 / * 可调) */
static int16 s_st_confirm  = EREF_STEER_CONFIRM;
static int16 s_st_approach = EREF_STEER_APPROACH;
static int16 s_st_entry    = EREF_STEER_ENTRY;
static int16 s_st_inside   = EREF_STEER_INSIDE;
static int16 s_st_exit1_l  = EREF_STEER_EXIT1_L;   /* [V5.50] 左环出环偏置 */
static int16 s_st_exit2_l  = EREF_STEER_EXIT2_L;
static int16 s_st_exit1_r  = EREF_STEER_EXIT1_R;   /* [V5.50] 右环出环偏置 */
static int16 s_st_exit2_r  = EREF_STEER_EXIT2_R;
static uint8 s_log_div = 0U;                        /* 环内日志分频 */
static uint8 s_log_boot = 0U;                       /* [V5.23] 版本指纹只打一次 */
static uint8 s_left_ok_frames  = 0U;              /* 左环入口判据连续成立帧数 */
static uint8 s_right_ok_frames = 0U;              /* 右环入口判据连续成立帧数 */
static uint8 s_ring_inside_clean = 0U;            /* INSIDE 里几何干净的连续帧数(出环兜底) */
static uint8 s_left_fail = 0U;                     /* 左环入口判据失败位图(诊断) */
static uint8 s_right_fail = 0U;                    /* 右环入口判据失败位图(诊断) */

/* 参考 Ring_Set_State()（Camera.c:666-708） */
static void Ring_Set_State (uint8 state)
{
#if EREF_LOG_ENABLE
    /* 相位切换那一帧就把几何一起打出来: 入口/出口只有几帧, 周期行 R 可能开不到 */
    printf("RSET,%lu,%u,%d,%d,%u,%d,%u,%u,%d,%d,%d,%u,%u,%d,%u,%u\r\n",
           (unsigned long)system_tick_ms, (unsigned)state, (int)s_ring_phase, (int)s_rings,
           (unsigned)s_ring_state_frames, (int)s_ring_prev_valley_row,
           (unsigned)s_left_jump_count, (unsigned)s_right_jump_count,
           (int)s_miss_left, (int)s_miss_right, (int)s_off_line,
           (unsigned)track_open_rows, (unsigned)track_debug_w_fit,
           (int)element_ref_steer_bias(), (unsigned)s_band_lost_l, (unsigned)s_band_lost_r);
    /* [V5.20] 进 EXIT1/EXIT2 时把出环两个角点(行,列)也打出来:只有 RX 行, 不影响 R/RSET 格式 */
    if((EREF_RING_EXIT1 == state) || (EREF_RING_EXIT2 == state))
    {
        printf("RX,%lu,%u,%d,%d,%d,%d\r\n",
               (unsigned long)system_tick_ms, (unsigned)state,
               (int)s_ring_exit1_corner1_row, (int)s_ring_exit1_corner1_col,
               (int)s_ring_exit1_corner2_row, (int)s_ring_exit1_corner2_col);
    }
#endif
    s_ring_phase = (int16)state;
    s_ring_state_frames = 0U;
    s_ring_inside_clean = 0U;
    s_ring_inside_mouth_frames = 0U;
    s_ring_feature_count = 0U;
    s_ring_home_lost_peak = 0U;
    s_ring_approach_close_frames = 0U;
    s_ring_near_mouth_passed = 0U;

    if(EREF_RING_CONFIRM == state)
    {
        s_left_ok_frames = 0U;                  /* 候选已升级为正式环岛，清掉预确认历史 */
        s_right_ok_frames = 0U;
        s_ring_prev_valley_row = -1;
        s_ring_exit1_corner1_row = -1;
        s_ring_exit1_corner1_col = -1;
        s_ring_exit1_corner2_row = -1;
        s_ring_exit1_corner2_col = -1;
        s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
        s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
        s_ring_entry_corner_row = -1;
        s_ring_entry_corner_col = -1;
        s_ring_recovery_valley_row = -1;
        s_ring_recovery_valley_col = -1;
        s_ring_prev_recovery_valley_row = -1;
    }
    else if(EREF_RING_INSIDE == state)
    {
        s_ring_exit1_corner1_row = -1;
        s_ring_exit1_corner1_col = -1;
        s_ring_exit1_corner2_row = -1;
        s_ring_exit1_corner2_col = -1;
        s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
        s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
    }
    else if(EREF_RING_RECOVERY == state)
    {
        s_ring_recovery_valley_row = -1;
        s_ring_recovery_valley_col = -1;
        s_ring_prev_recovery_valley_row = -1;
    }
}

/* 参考 Ring_Clear_State()（Camera.c:711-734）：清状态 + 出环冷却 50 帧 */
static void Ring_Clear_State (void)
{
#if EREF_LOG_ENABLE
    printf("RCLR,%lu,%d,%d\r\n", (unsigned long)system_tick_ms, (int)s_ring_phase, (int)s_rings);
#endif
    s_rings = 0;
    s_ring_phase = EREF_RING_IDLE;
    s_ring_inside_mouth_frames = 0U;
    s_left_ok_frames = 0U;                   /* abort/clear 后不得残留候选占用十字 */
    s_right_ok_frames = 0U;
    s_ring_inside_clean = 0U;
    s_ring_state_frames = 0U;
    s_ring_feature_count = 0U;
    s_ring_exit1_corner1_row = -1;
    s_ring_exit1_corner1_col = -1;
    s_ring_exit1_corner2_row = -1;
    s_ring_exit1_corner2_col = -1;
    s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
    s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
    s_ring_entry_corner_row = -1;
    s_ring_entry_corner_col = -1;
    s_ring_recovery_valley_row = -1;
    s_ring_recovery_valley_col = -1;
    s_ring_prev_recovery_valley_row = -1;
    s_ring_edge_squeezed = 0U;
    s_ring_exit_cooldown = EREF_RING_EXIT_COOLDOWN;
}

/* V5.17: 放弃当前环岛但不算出环, 清掉出环冷却(下一个口马上还要判) */
static void Ring_Abort_State (void)
{
    Ring_Clear_State();
    s_ring_exit_cooldown = 0U;
}

/* 参考 Ring_Check_Border_Jump()（Camera.c:1113-1177）：统计目标侧相邻行边界断点。 */
static int Ring_Check_Border_Jump (uint8 direction, int threshold,
                                   int min_row, int max_row, int *other_lost_count)
{
    int row;
    int prev_col = -1;
    int curr_col;
    int count = 0;

    *other_lost_count = 0;

    for(row = max_row; row >= min_row; row --)
    {
        if(1U == direction)
        {
            if(0 == EREF_LEFT_OK(row))
            {
                if((prev_col >= 0) && (0 != EREF_LEFT_OK(row + 1)))
                {
                    curr_col = EREF_LEFT(row + 1);
                    if((curr_col - prev_col > threshold) || (curr_col - prev_col < -threshold))
                    {
                        count ++;
                        if(0 == EREF_RIGHT_OK(row + 1))
                        {
                            (*other_lost_count) ++;
                        }
                    }
                }
                prev_col = -1;
                continue;
            }
            curr_col = EREF_LEFT(row);
        }
        else
        {
            if(0 == EREF_RIGHT_OK(row))
            {
                if((prev_col >= 0) && (0 != EREF_RIGHT_OK(row + 1)))
                {
                    curr_col = EREF_RIGHT(row + 1);
                    if((curr_col - prev_col > threshold) || (curr_col - prev_col < -threshold))
                    {
                        count ++;
                        if(0 == EREF_LEFT_OK(row + 1))
                        {
                            (*other_lost_count) ++;
                        }
                    }
                }
                prev_col = -1;
                continue;
            }
            curr_col = EREF_RIGHT(row);
        }

        if(prev_col >= 0)
        {
            if((curr_col - prev_col > threshold) || (curr_col - prev_col < -threshold))
            {
                count ++;
                if(((1U == direction) && (0 == EREF_RIGHT_OK(row)))
                   || ((2U == direction) && (0 == EREF_LEFT_OK(row))))
                {
                    (*other_lost_count) ++;
                }
            }
        }
        prev_col = curr_col;
    }
    return count;
}

/* 参考 Ring_OtherSide_Too_Much_Edge()（Camera.c:2078-2100）：对侧贴边行数否决。 */
static uint8 Ring_OtherSide_Too_Much_Edge (uint8 direction)
{
    int row;
    int edge_rows = 0;

    for(row = 60; row >= 30; row --)
    {
        if(1U == direction)
        {
            if((0 == EREF_RIGHT_OK(row)) || (EREF_RIGHT(row) >= (EREF_W - EREF_OTHER_EDGE_MARGIN)))
            {
                edge_rows ++;
            }
        }
        else
        {
            if((0 == EREF_LEFT_OK(row)) || (EREF_LEFT(row) <= EREF_OTHER_EDGE_MARGIN))
            {
                edge_rows ++;
            }
        }
    }
    return (uint8)(edge_rows > EREF_OTHER_EDGE_ROWS);
}

/* 参考 Ring_HomeSide_Lost_Count()（Camera.c:2108-2124） */
static int Ring_HomeSide_Lost_Count (uint8 direction, int min_row, int max_row)
{
    int row;
    int lost = 0;

    for(row = max_row; row >= min_row; row --)
    {
        if(1U == direction)
        {
            if(0 == EREF_LEFT_OK(row)) { lost ++; }
        }
        else
        {
            if(0 == EREF_RIGHT_OK(row)) { lost ++; }
        }
    }
    return lost;
}

/* 参考 Ring_Find_Approach_Valley()（Camera.c:1180-1337）：第 100 行贴边 -> 外移后回落点。 */
static int Ring_Find_Approach_Valley (uint8 direction, int *valley_col)
{
    int row;
    int prev_col = 0;
    int curr_col;
    uint8 moved_away = 0U;
    uint8 is_lost;
    int row_at_edge;
    int at_edge;
    int diff;
    int k;

    if(1U == direction)
    {
        row_at_edge = (0 == EREF_LEFT_OK(100)) || (EREF_LEFT(100) <= EREF_ROW50_EDGE);
    }
    else
    {
        row_at_edge = (0 == EREF_RIGHT_OK(100)) || (EREF_RIGHT(100) >= (EREF_W - 1 - EREF_ROW50_EDGE));
    }

    if(0 != row_at_edge)
    {
        uint8 phase = 1U;

        s_ring_edge_squeezed = 1U;
        moved_away = 0U;

        for(row = 100; row >= 22; row --)
        {
            if(1U == direction)
            {
                if(0 == EREF_LEFT_OK(row)) { continue; }
                curr_col = EREF_LEFT(row);
            }
            else
            {
                if(0 == EREF_RIGHT_OK(row)) { continue; }
                curr_col = EREF_RIGHT(row);
            }

            at_edge = (1U == direction) ? (curr_col <= EREF_EDGE_NEAR)
                                        : (curr_col >= (EREF_W - 1 - EREF_EDGE_NEAR));

            if(1U == phase)
            {
                if(0 == at_edge)
                {
                    phase = 2U;
                    prev_col = curr_col;
                }
                continue;
            }

            diff = curr_col - prev_col;
            if(0 == moved_away)
            {
                if(((1U == direction) && (diff > 0)) || ((2U == direction) && (diff < 0)))
                {
                    moved_away = 1U;
                }
            }
            else
            {
                if(((1U == direction) && (diff <= 0)) || ((2U == direction) && (diff >= 0)))
                {
                    if((row - 2) >= 10)
                    {
                        is_lost = 0U;
                        for(k = 2; k <= 10; k += 2)
                        {
                            if((row - k) < 10) { break; }
                            if(1U == direction)
                            {
                                if(0 == EREF_LEFT_OK(row - k)) { is_lost ++; }
                            }
                            else
                            {
                                if(0 == EREF_RIGHT_OK(row - k)) { is_lost ++; }
                            }
                        }
                        if(is_lost >= EREF_ENTRY_CONFIRM_LOST)
                        {
                            prev_col = curr_col;
                            continue;
                        }
                    }
                    *valley_col = prev_col;
                    return row;
                }
            }
            prev_col = curr_col;
        }
        return -1;
    }

    if(0 != s_ring_edge_squeezed)
    {
        moved_away = 0U;

        for(row = 100; row >= 10; row --)
        {
            if(1U == direction)
            {
                if(0 == EREF_LEFT_OK(row)) { continue; }
                curr_col = EREF_LEFT(row);
            }
            else
            {
                if(0 == EREF_RIGHT_OK(row)) { continue; }
                curr_col = EREF_RIGHT(row);
            }

            if(100 == row)
            {
                prev_col = curr_col;
                continue;
            }

            diff = curr_col - prev_col;
            if(0 == moved_away)
            {
                if(((1U == direction) && (diff > 0)) || ((2U == direction) && (diff < 0)))
                {
                    moved_away = 1U;
                }
            }
            else
            {
                if(((1U == direction) && (diff <= 0)) || ((2U == direction) && (diff >= 0)))
                {
                    if((row - 2) >= 10)
                    {
                        is_lost = 0U;
                        for(k = 2; k <= 10; k += 2)
                        {
                            if((row - k) < 10) { break; }
                            if(1U == direction)
                            {
                                if(0 == EREF_LEFT_OK(row - k)) { is_lost ++; }
                            }
                            else
                            {
                                if(0 == EREF_RIGHT_OK(row - k)) { is_lost ++; }
                            }
                        }
                        if(is_lost >= EREF_ENTRY_CONFIRM_LOST)
                        {
                            prev_col = curr_col;
                            continue;
                        }
                    }
                    *valley_col = prev_col;
                    return row;
                }
            }
            prev_col = curr_col;
        }
        return -1;
    }

    return -1;
}

/* 参考 Ring_Find_Entry_Corner()（Camera.c:946-1028）：从对侧边缘横向扫入口拐点。 */
static uint8 Ring_Find_Entry_Corner (uint8 direction, int *corner_row, int *corner_col)
{
    int row;
    int scan_min_row;
    int prev_dist = -1;
    int curr_dist;
    int jump_col;
    int col;
    int scan_min = (int)s_off_line + 1;
    uint8 in_black;

    *corner_row = -1;
    *corner_col = -1;

    scan_min_row = scan_min;
    for(row = EREF_BASE_ROW; row >= scan_min_row; row --)
    {
        if(2U == direction)
        {
            jump_col = EREF_W - 1;
            in_black = 0U;
            for(col = 0; col < (EREF_W - 1); col ++)
            {
                if(0 != in_black)
                {
                    if((0 == eref_pix(row, col)) && (1 == eref_pix(row, col + 1)))
                    {
                        jump_col = col;
                        break;
                    }
                }
                else
                {
                    if((1 == eref_pix(row, col)) && (0 == eref_pix(row, col + 1)))
                    {
                        in_black = 1U;
                    }
                }
            }
            curr_dist = jump_col;
        }
        else
        {
            jump_col = 0;
            in_black = 0U;
            for(col = EREF_W - 1; col > 0; col --)
            {
                if(0 != in_black)
                {
                    if((0 == eref_pix(row, col)) && (1 == eref_pix(row, col - 1)))
                    {
                        jump_col = col;
                        break;
                    }
                }
                else
                {
                    if((1 == eref_pix(row, col)) && (0 == eref_pix(row, col - 1)))
                    {
                        in_black = 1U;
                    }
                }
            }
            curr_dist = (EREF_W - 1) - jump_col;
        }

        if((prev_dist >= 0)
           && (((curr_dist - prev_dist) > EREF_ENTRY_JUMP_DIST)
               || ((prev_dist - curr_dist) > EREF_ENTRY_JUMP_DIST)))
        {
            if((row - 4) <= s_off_line)
            {
                prev_dist = curr_dist;
                continue;
            }
            *corner_row = row;
            *corner_col = jump_col;
            return 1U;
        }
        prev_dist = curr_dist;
    }
    return 0U;
}

/* 参考 Ring_Find_Exit1_Corners()（Camera.c:1413-1475） */
static uint8 Ring_Find_Exit1_Corners (uint8 direction,
                                      int *corner1_row, int *corner1_col,
                                      int *corner2_row, int *corner2_col)
{
    int row;
    int col;
    int prev_col;
    int increasing_seen;

    *corner1_row = -1;
    *corner1_col = -1;
    *corner2_row = -1;
    *corner2_col = -1;

    prev_col = -1;
    increasing_seen = 0;
    for(row = EREF_EXIT1_SCAN_HI; row >= EREF_EXIT1_SCAN_LO; row --)
    {
        if(2U == direction) { col = EREF_LEFT(row); }
        else                { col = EREF_RIGHT(row); }

        if((col < 1) || (col >= (EREF_W - 1))) { continue; }

        if(prev_col >= 0)
        {
            if(2U == direction)
            {
                if(col > (prev_col + 2)) { increasing_seen = 1; }
                if((0 != increasing_seen) && (col < (prev_col - 2)))
                {
                    if(prev_col < EREF_EXIT1_LEFT_COL_MAX)
                    {
                        *corner1_row = row + 1;
                        *corner1_col = prev_col;
                        break;
                    }
                }
            }
            else
            {
                if(col < (prev_col - 2)) { increasing_seen = 1; }
                if((0 != increasing_seen) && (col > (prev_col + 2)))
                {
                    if(prev_col > EREF_EXIT1_RIGHT_COL_MIN)
                    {
                        *corner1_row = row + 1;
                        *corner1_col = prev_col;
                        break;
                    }
                }
            }
        }
        prev_col = col;
    }

    for(row = EREF_EXIT2_SCAN_HI; row >= 2; row --)
    {
        if(2U == direction)
        {
            for(col = EREF_W - 1; col > (EREF_W - 1 - EREF_EXIT2_COL_SPAN); col --)
            {
                if((0 == eref_pix(row, col))
                   && (1 == eref_pix(row + 1, col))
                   && (1 == eref_pix(row + 2, col)))
                {
                    *corner2_row = row;
                    *corner2_col = col;
                    break;
                }
            }
        }
        else
        {
            for(col = 0; col < EREF_EXIT2_COL_SPAN; col ++)
            {
                if((0 == eref_pix(row, col))
                   && (1 == eref_pix(row + 1, col))
                   && (1 == eref_pix(row + 2, col)))
                {
                    *corner2_row = row;
                    *corner2_col = col;
                    break;
                }
            }
        }
        if(*corner2_row >= 0) { break; }
    }

    return (uint8)((*corner1_row >= 0) && (*corner2_row >= 0));
}

/* 参考 Ring_Update_Exit_Point()（Camera.c:1479-1497） */
static void Ring_Update_Exit_Point (int row, int col,
                                    int *cached_row, int *cached_col, uint8 *miss_frames)
{
    if(row >= 0)
    {
        *cached_row = row;
        *cached_col = col;
        *miss_frames = 0U;
    }
    else if(*miss_frames <= EREF_EXIT_POINT_HOLD)
    {
        (*miss_frames) ++;
        if(*miss_frames > EREF_EXIT_POINT_HOLD)
        {
            *cached_row = -1;
            *cached_col = -1;
        }
    }
}

/* 参考 Ring_Find_Recovery_Corner_On_Row()（Camera.c:1031-1080） */
static uint8 Ring_Find_Recovery_Corner_On_Row (uint8 direction, int row, int *corner_col)
{
    int col;

    *corner_col = -1;

    if(2U == direction)
    {
        if(1 == eref_pix(row, 0)) { return 0U; }

        for(col = 1; col < EREF_W; col ++)
        {
            if((1 == eref_pix(row, col - 1)) && (0 == eref_pix(row, col)))
            {
                if(col > EREF_RECOVERY_COL_LIMIT)
                {
                    *corner_col = col;
                    return 1U;
                }
                return 0U;
            }
        }
    }
    else if(1U == direction)
    {
        if(1 == eref_pix(row, EREF_W - 1)) { return 0U; }

        for(col = EREF_W - 2; col >= 0; col --)
        {
            if((1 == eref_pix(row, col + 1)) && (0 == eref_pix(row, col)))
            {
                if(col < (EREF_W - 2 - EREF_RECOVERY_COL_LIMIT))
                {
                    *corner_col = col;
                    return 1U;
                }
                return 0U;
            }
        }
    }
    return 0U;
}

/* 参考 Ring_Find_Recovery_Corner()（Camera.c:1083-1110） */
static uint8 Ring_Find_Recovery_Corner (uint8 direction, int *corner_row, int *corner_col)
{
    int row;
    int current_col;
    int upper_col;

    *corner_row = -1;
    *corner_col = -1;

    for(row = EREF_RECOVERY_SCAN_MAX; row >= EREF_RECOVERY_SCAN_MIN; row --)
    {
        if(0 == Ring_Find_Recovery_Corner_On_Row(direction, row, &current_col))
        {
            continue;
        }
        if(0 == Ring_Find_Recovery_Corner_On_Row(direction, row - 1, &upper_col)
           || ((upper_col - current_col) > EREF_RECOVERY_MAX_COL_DIFF)
           || ((current_col - upper_col) > EREF_RECOVERY_MAX_COL_DIFF))
        {
            continue;
        }
        *corner_row = row;
        *corner_col = current_col;
        return 1U;
    }
    return 0U;
}

/* 参考 Ring_Rebuild_Recovery_Border()（Camera.c:1516-1581） */
static void Ring_Rebuild_Recovery_Border (uint8 direction)
{
    int row;
    int col;
    int black_segment_seen;

    if(s_ring_recovery_valley_row <= s_off_line)
    {
        return;
    }

    if(2U == direction)
    {
        Ring_DrawAndUpdate(direction, EREF_BASE_ROW, EREF_W - 1,
                           s_ring_recovery_valley_row, s_ring_recovery_valley_col, 'R');
    }
    else
    {
        Ring_DrawAndUpdate(direction, EREF_BASE_ROW, 0,
                           s_ring_recovery_valley_row, s_ring_recovery_valley_col, 'L');
    }

    for(row = s_ring_recovery_valley_row - 1; row > s_off_line; row --)
    {
        if((2U == direction) && (EREF_RIGHT(row) == (EREF_W - 1)))
        {
            black_segment_seen = 0;
            for(col = EREF_W - 2; (col >= 0) && (col >= EREF_LEFT(row)); col --)
            {
                if((0 == black_segment_seen)
                   && (0 == eref_pix(row, col)) && (1 == eref_pix(row, col + 1)))
                {
                    black_segment_seen = 1;
                }
                else if((0 != black_segment_seen)
                        && (1 == eref_pix(row, col)) && (0 == eref_pix(row, col + 1)))
                {
                    track_right[row] = (uint8)col;
                    break;
                }
            }
        }
        else if((1U == direction) && (EREF_LEFT(row) == 0))
        {
            black_segment_seen = 0;
            for(col = 1; (col < EREF_W) && (col <= EREF_RIGHT(row)); col ++)
            {
                if((0 == black_segment_seen)
                   && (0 == eref_pix(row, col)) && (1 == eref_pix(row, col - 1)))
                {
                    black_segment_seen = 1;
                }
                else if((0 != black_segment_seen)
                        && (1 == eref_pix(row, col)) && (0 == eref_pix(row, col - 1)))
                {
                    track_left[row] = (uint8)col;
                    break;
                }
            }
        }
        track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);
        eref_mark_mid_src((uint8)row);
    }
}

/* 参考 Ring_Rebuild_Fill()（Camera.c:1584-1826）：按 8 态重建中线。 */
static void Ring_Rebuild_Fill (uint8 direction)
{
    int row;
    int col;
    int black_segment_seen;
    int fill_offset = Ring_Get_Fill_Offset((uint8)s_ring_phase);

    switch(s_ring_phase)
    {
    case EREF_RING_CONFIRM:
        for(row = EREF_BASE_ROW; row > s_off_line; row --)
        {
            eref_write_mid(row, ((EREF_LEFT(row) + EREF_RIGHT(row)) / 2));
        }
        break;

    case EREF_RING_APPROACH:
        if(s_ring_entry_corner_row >= 0)
        {
            if(1U == direction)
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, 0,
                                   s_ring_entry_corner_row, s_ring_entry_corner_col, 'L');
            }
            else
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, EREF_W - 1,
                                   s_ring_entry_corner_row, s_ring_entry_corner_col, 'R');
            }
        }
        else if(0 != s_ring_edge_squeezed)
        {
            if(1U == direction)
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, 0, 100, 0, 'L');
            }
            else
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, EREF_W - 1, 100, EREF_W - 1, 'R');
            }
        }
        else
        {
            for(row = EREF_BASE_ROW; row > s_off_line; row --)
            {
                if(1U == direction)
                {
                    eref_write_mid(row, EREF_RIGHT(row) - eref_half_bend(row) * 2 / 3 - fill_offset);
                }
                else
                {
                    eref_write_mid(row, EREF_LEFT(row) + eref_half_bend(row) * 2 / 3 + fill_offset);
                }
            }
        }
        break;

    case EREF_RING_ENTRY:
        if(s_ring_entry_corner_row > 0)
        {
            if(1U == direction)
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, EREF_W - 1,
                                   s_ring_entry_corner_row, s_ring_entry_corner_col, 'R');
            }
            else
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, 0,
                                   s_ring_entry_corner_row, s_ring_entry_corner_col, 'L');
            }

            for(row = s_ring_entry_corner_row - 1; row > s_off_line; row --)
            {
                if(2U == direction)
                {
                    black_segment_seen = 0;
                    for(col = EREF_LEFT(row) + 1; col <= EREF_RIGHT(row); col ++)
                    {
                        if((0 == black_segment_seen)
                           && (0 == eref_pix(row, col)) && (1 == eref_pix(row, col - 1)))
                        {
                            black_segment_seen = 1;
                        }
                        else if((0 != black_segment_seen)
                                && (1 == eref_pix(row, col)) && (0 == eref_pix(row, col - 1)))
                        {
                            track_left[row] = (uint8)col;
                            break;
                        }
                    }
                }
                else
                {
                    black_segment_seen = 0;
                    for(col = EREF_RIGHT(row) - 1; col >= EREF_LEFT(row); col --)
                    {
                        if((0 == black_segment_seen)
                           && (0 == eref_pix(row, col)) && (1 == eref_pix(row, col + 1)))
                        {
                            black_segment_seen = 1;
                        }
                        else if((0 != black_segment_seen)
                                && (1 == eref_pix(row, col)) && (0 == eref_pix(row, col + 1)))
                        {
                            track_right[row] = (uint8)col;
                            break;
                        }
                    }
                }
                track_mid_fixed[row] = (uint8)((EREF_LEFT(row) + EREF_RIGHT(row)) / 2);
                eref_mark_mid_src((uint8)row);
            }
        }
        else
        {
            for(row = EREF_BASE_ROW; row > s_off_line; row --)
            {
                if(1U == direction)
                {
                    eref_write_mid(row, EREF_MID - eref_half_bend(row) * 2 / 3 - fill_offset / 2);
                }
                else
                {
                    eref_write_mid(row, EREF_LEFT(row) + eref_half_bend(row) * 2 / 3 + fill_offset);
                }
            }
        }
        break;

    case EREF_RING_EXIT1:
        if((s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0))
        {
            if(1U == direction)
            {
                Ring_DrawAndUpdate(direction, s_ring_exit1_corner1_row, s_ring_exit1_corner1_col,
                                   s_ring_exit1_corner2_row, s_ring_exit1_corner2_col, 'R');
            }
            else
            {
                Ring_DrawAndUpdate(direction, s_ring_exit1_corner1_row, s_ring_exit1_corner1_col,
                                   s_ring_exit1_corner2_row, s_ring_exit1_corner2_col, 'L');
            }
        }
        for(row = EREF_BASE_ROW; row > s_off_line; row --)
        {
            if(1U == direction)
            {
                eref_write_mid(row, EREF_RIGHT(row) - eref_half_bend(row) * 2 / 3 - fill_offset);
            }
            else
            {
                eref_write_mid(row, EREF_LEFT(row) + eref_half_bend(row) * 2 / 3 + fill_offset);
            }
        }
        break;

    case EREF_RING_EXIT2:
        if(s_ring_exit1_corner2_row >= 0)
        {
            int corner2_r = s_ring_exit1_corner2_row;
            int corner2_c = s_ring_exit1_corner2_col;

            if(1U == direction)
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, EREF_W - 1,
                                   corner2_r, corner2_c, 'R');
            }
            else
            {
                Ring_DrawAndUpdate(direction, EREF_BASE_ROW, 0,
                                   corner2_r, corner2_c, 'L');
            }
            for(row = corner2_r - 1; row > s_off_line; row --)
            {
                if(1U == direction)
                {
                    eref_write_mid(row, EREF_RIGHT(row) - eref_half_bend(row) * 2 / 3 - fill_offset);
                }
                else
                {
                    eref_write_mid(row, EREF_LEFT(row) + eref_half_bend(row) * 2 / 3 + fill_offset);
                }
            }
        }
        else
        {
            for(row = EREF_BASE_ROW; row > s_off_line; row --)
            {
                if(1U == direction)
                {
                    eref_write_mid(row, EREF_RIGHT(row) - eref_half_bend(row) * 2 / 3 - fill_offset);
                }
                else
                {
                    eref_write_mid(row, EREF_LEFT(row) + eref_half_bend(row) * 2 / 3 + fill_offset);
                }
            }
        }
        break;

    case EREF_RING_INSIDE:
        for(row = EREF_BASE_ROW; row > s_off_line; row --)
        {
            eref_write_mid(row, ((EREF_LEFT(row) + EREF_RIGHT(row)) / 2));
        }
        break;

    case EREF_RING_RECOVERY:
        Ring_Rebuild_Recovery_Border(direction);
        break;

    default:
        for(row = EREF_BASE_ROW; row > s_off_line; row --)
        {
            if(1U == direction)
            {
                int x = (EREF_RIGHT(row) > 0) ?
                        (EREF_RIGHT(row) - eref_half_bend(row) - fill_offset) : EREF_MID;
                eref_write_mid(row, x);
            }
            else
            {
                int x = (EREF_LEFT(row) < (EREF_W - 1)) ?
                        (EREF_LEFT(row) + eref_half_bend(row) + fill_offset) : EREF_MID;
                eref_write_mid(row, x);
            }
        }
        break;
    }
}

/* 参考 Ring_State_Update()（Camera.c:1829-2056）：8 态圆环状态机。 */
static void Ring_State_Update (void)
{
    uint8 direction = (uint8)s_rings;
    int valley_col = -1;
    int valley_row;

    if((1U != direction) && (2U != direction))
    {
        Ring_Clear_State();
        return;
    }

    if(s_ring_state_frames < 65535U)
    {
        s_ring_state_frames ++;
    }

    switch(s_ring_phase)
    {
    case EREF_RING_CONFIRM:
    {
        uint8 home_lost = (1U == direction) ? s_band_lost_l : s_band_lost_r;   /* 和 R 行的 bl/br 同一个口径 */
        if(home_lost > s_ring_home_lost_peak) { s_ring_home_lost_peak = home_lost; }

        valley_row = Ring_Find_Approach_Valley(direction, &valley_col);
        if(valley_row >= 0)
        {
            s_ring_entry_corner_row = valley_row;
            s_ring_entry_corner_col = valley_col;
            Ring_Set_State(EREF_RING_APPROACH);
        }
        else if(s_ring_state_frames >= EREF_RING_CONFIRM_MAX_FRAMES)
        {
            /* V5.17: 和参考实现对齐 — 等不到谷底先进 APPROACH 继续等, 不要直接清.
               2026-12-04 实车右环就是锁定了但 30 帧没谷底被清掉 -> 根本不进 */
            Ring_Set_State(EREF_RING_APPROACH);
        }
        break;
    }

    case EREF_RING_APPROACH:
    {
        uint8 peak_prev;
        uint8 home_lost = (1U == direction) ? s_band_lost_l : s_band_lost_r;   /* 和 R 行的 bl/br 同一个口径 */
        /* [V5.41] 峰值先留一份旧值: 下面用"上一帧的峰值"做比较。
         * 原来是同帧先抬峰值再比较, 本帧创下新高(右环实测 61 行)之后,
         * 下一帧本侧回落到 50 就永远差 3 行进不去 —— 2026-12-10 11:22 右环就这么超时。 */
        peak_prev = s_ring_home_lost_peak;
        if(home_lost > s_ring_home_lost_peak) { s_ring_home_lost_peak = home_lost; }
        s_dbg_home_lost = home_lost;
        s_dbg_peak      = s_ring_home_lost_peak;
        if(home_lost < EREF_NEAR_MOUTH_LOST_TH)
        {
            if(s_ring_approach_close_frames < 255U) { s_ring_approach_close_frames ++; }
        }
        else
        {
            s_ring_approach_close_frames = 0U;
        }
        /* V5.19: 不放弃窗口. 本侧丢线先降后升是固定规律:
           降 = 正在经过近处的出环口, 升 = 前面入环口开始张开.
           记下“降过”这个事实, 后面才允许拐(见下面 ENTRY 判据) */
        if(s_ring_approach_close_frames >= EREF_NEAR_MOUTH_FRAMES)
        {
            s_ring_near_mouth_passed = 1U;
        }
        s_dbg_near = s_ring_near_mouth_passed;

        valley_row = Ring_Find_Approach_Valley(direction, &valley_col);
        if(valley_row >= 0)
        {
            s_ring_entry_corner_row = valley_row;
            s_ring_entry_corner_col = valley_col;
            /* V5.19: 只有确认已经掠过近处出环口(本侧丢线先降后升),
               且本侧开口已重新张开(丢线回到接近峰值), 才是前面那个入环口 -> 拐.
               没掠过近口就出现深拐点 = 锁定时车头已经贴着出环口, 不拐, 继续等前面那个口. */
            if((s_ring_state_frames >= 1U)
               && ((valley_row > 68)
                   || ((s_ring_prev_valley_row >= 0)
                       && ((s_ring_prev_valley_row - valley_row) > 6))))
            {
                if(0U != s_ring_near_mouth_passed)
                {
                    if((uint16)((uint16)home_lost + (uint16)EREF_ENTRY_LOST_TOL) >=
                       (uint16)peak_prev)
                    {
                        Ring_Set_State(EREF_RING_ENTRY);
                    }
                }
            }
        }
        if(valley_row >= 0)
        {
            s_ring_prev_valley_row = valley_row;
        }
        if(s_ring_state_frames >= EREF_RING_APPROACH_MAX_FRAMES)
        {
            Ring_Abort_State();
        }
        break;
    }

    case EREF_RING_ENTRY:
        valley_row = -1;
        if(0 != Ring_Find_Entry_Corner(direction, &valley_row, &valley_col))
        {
            s_ring_entry_corner_row = valley_row;
            s_ring_entry_corner_col = valley_col;
        }
        if((s_ring_state_frames >= 14U) && (s_ring_entry_corner_row >= 0))
        {
            if((valley_row >= 0) && (s_ring_prev_valley_row >= 0)
               && (((valley_row - s_ring_prev_valley_row) > 40)
                   || ((s_ring_prev_valley_row - valley_row) > 40)))
            {
                Ring_Set_State(EREF_RING_INSIDE);
                break;
            }
            if((valley_row < 0) && (s_ring_prev_valley_row >= 0))
            {
                Ring_Set_State(EREF_RING_INSIDE);
                break;
            }
        }
        s_ring_prev_valley_row = valley_row;
        if(s_ring_state_frames >= EREF_RING_ENTRY_MAX_FRAMES)
        {
            Ring_Set_State(EREF_RING_INSIDE);
        }
        break;

    case EREF_RING_INSIDE:
    {
        int c1r;
        int c1c;
        int c2r;
        int c2c;

        (void)Ring_Find_Exit1_Corners(direction, &c1r, &c1c, &c2r, &c2c);

        Ring_Update_Exit_Point(c1r, c1c,
            &s_ring_exit1_corner1_row, &s_ring_exit1_corner1_col, &s_ring_exit1_miss_frames);
        Ring_Update_Exit_Point(c2r, c2c,
            &s_ring_exit1_corner2_row, &s_ring_exit1_corner2_col, &s_ring_exit2_miss_frames);

        /* [V5.44] 角点判据要过了最短 INSIDE 时长才认(右环实测 25 帧就被它提前兑现) */
        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)
           && (s_ring_exit1_corner1_row >= 0) && (s_ring_exit1_corner2_row >= 0)
           && (s_ring_exit1_miss_frames <= EREF_EXIT_POINT_HOLD)
           && (s_ring_exit2_miss_frames <= EREF_EXIT_POINT_HOLD))
        {
            Ring_Set_State(EREF_RING_EXIT1);
            break;
        }

        /* [V5.24] 出环口识别。2026-12-08 三个窗口实测: 出环那一段整幅变白,
           track_open_rows 从 ~20 冲到 50~61 并持续 3~8 帧(右环 fr 261/265、左环 fr 329)。
           这是"路真开了"的物理标志, 比参考实现的"先收后放"角点稳得多(那张判据 340~365 帧 0 命中)。
           INSIDE 里命中就认作到出环口, 交给 EXIT1(+100)/EXIT2(+50) 拐出去。 */
        /* [V5.44] 白带判据同样要过最短时长 */
        if((s_ring_state_frames >= EREF_RING_INSIDE_MIN_FRAMES)
           && (track_open_rows >= (uint16)EREF_RING_INSIDE_MOUTH_OPEN))
        {
            if(s_ring_inside_mouth_frames < 255U) { s_ring_inside_mouth_frames ++; }
            if(s_ring_inside_mouth_frames >= EREF_RING_INSIDE_MOUTH_FRAMES)
            {
#if EREF_LOG_ENABLE
                printf("RXM,%lu,%u,%u,%u,%u\r\n", (unsigned long)system_tick_ms,
                       (unsigned)track_open_rows, (unsigned)s_ring_state_frames,
                       (unsigned)s_band_lost_l, (unsigned)s_band_lost_r);
#endif
                Ring_Set_State(EREF_RING_EXIT1);
                break;
            }
        }
        else
        {
            s_ring_inside_mouth_frames = 0U;
        }

        /* 兜底: 出环拐点一直找不到, 但物理上已经出环(几何干净 + 开口消失) -> 结束环岛窗口。
           2026-12-03 实车: 出环后 w_fit=100 / open_rows=0 连续几十帧, 状态还停在 INSIDE,
           车速一直挂在 85%, 而且 element.c 会一直把 V5.14 窗口清掉。 */
        if((0U == track_open_rows) && (track_debug_w_fit >= 88U) && (s_off_line <= 25))
        {
            if(s_ring_inside_clean < 255U) { s_ring_inside_clean ++; }
            if(s_ring_inside_clean >= EREF_RING_EXIT_CLEAN_FRAMES)
            {
                Ring_Clear_State();
                break;
            }
        }
        else
        {
            s_ring_inside_clean = 0U;
        }
        /* V5.22: INSIDE 兜底。出环角点判据很脆(2026-12-07/08 实测: 卡死窗口 340~365 帧
           里 corner1 一次都没命中)，一旦没命中这里原来只是把角点缓存清零重来 -> 车会一直
           贴着岛绕圈(左环 INSIDE 1453 帧 / 右环 1394 帧)。改成: 超过 400 帧(8 s) 就当已经
           绕完一圈、强制进 EXIT1，让 +100/+50 把方向松出来，再经 RECOVERY 收尾。 */
        if(s_ring_state_frames >= EREF_RING_INSIDE_MAX_FRAMES)
        {
            s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
            s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
            Ring_Set_State(EREF_RING_EXIT1);
            break;
        }
        break;
    }

    case EREF_RING_EXIT1:
    {
        int c1r;
        int c1c;
        int c2r;
        int c2c;
        uint8 exit1_passed = 0U;

        (void)Ring_Find_Exit1_Corners(direction, &c1r, &c1c, &c2r, &c2c);

        Ring_Update_Exit_Point(c2r, c2c,
            &s_ring_exit1_corner2_row, &s_ring_exit1_corner2_col, &s_ring_exit2_miss_frames);

        if((c1r < 0) || (c1r > 100)
           || ((2U == direction) && (s_ring_exit1_corner1_col >= 0)
               && (c1c > s_ring_exit1_corner1_col))
           || ((1U == direction) && (s_ring_exit1_corner1_col >= 0)
               && (c1c < s_ring_exit1_corner1_col)))
        {
            exit1_passed = 1U;
        }

        if(c1r >= 0)
        {
            s_ring_exit1_corner1_row = c1r;
            s_ring_exit1_corner1_col = c1c;
        }

        if(0 != exit1_passed)
        {
            if(s_ring_feature_count < 1U)
            {
                s_ring_feature_count ++;
            }
        }
        else
        {
            s_ring_feature_count = 0U;
        }

        /* [V5.43] 真实线回来了(白带消失 + 几何恢复)就立刻收工: 2026-12-10 11:47 最后一个右环,
         * EXIT1/EXIT2 还揣着 +100/+50, 而补线已撤、dev 变成 -30 -> 命令从 +200 甩到 -200 冲出去。 */
        if((track_open_rows <= EREF_EXIT_CLEAN_OPEN_ROWS) &&
           (track_debug_w_fit >= EREF_EXIT_CLEAN_WFIT) &&
           (s_off_line <= EREF_EXIT_CLEAN_OFF))
        {
            if(s_ring_exit_clean < 255U) { s_ring_exit_clean ++; }
        }
        else
        {
            s_ring_exit_clean = 0U;
        }
        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&
           (s_ring_state_frames >= (uint16)(((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R
                                                           : EREF_EXIT1_DELAY_FRAMES_L)
                                            + EREF_RING_EXIT1_MIN_FRAMES)))
        {
            Ring_Set_State(EREF_RING_RECOVERY);
            break;
        }

        /* V5.22: 再加最小帧数，保证 +100 段真的有时间作用到车上 */
        if((s_ring_state_frames >= (uint16)(((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R
                                                           : EREF_EXIT1_DELAY_FRAMES_L)
                                            + EREF_RING_EXIT1_MIN_FRAMES))
           && (s_ring_feature_count >= 1U)
           && (s_ring_exit1_corner2_row >= 0)
           && (s_ring_exit2_miss_frames <= EREF_EXIT_POINT_HOLD))
        {
            Ring_Set_State(EREF_RING_EXIT2);
            break;
        }

        if(s_ring_state_frames >= EREF_RING_EXIT1_MAX_FRAMES)
        {
            Ring_Set_State(EREF_RING_EXIT2);
        }
        break;
    }

    case EREF_RING_EXIT2:
    {
        int c1r;
        int c1c;
        int c2r;
        int c2c;
        uint8 exit2_row_increased = 0U;

        (void)Ring_Find_Exit1_Corners(direction, &c1r, &c1c, &c2r, &c2c);

        if((c2r <= EREF_EXIT2_PASS_ROW)
           && (s_ring_exit1_corner2_row >= 0)
           && (0U == s_ring_exit2_miss_frames)
           && (c2r > s_ring_exit1_corner2_row))
        {
            exit2_row_increased = 1U;
        }

        Ring_Update_Exit_Point(c2r, c2c,
            &s_ring_exit1_corner2_row, &s_ring_exit1_corner2_col, &s_ring_exit2_miss_frames);

        /* V5.20: 出环转向只有 EXIT1(100)/EXIT2(50) 两段（RECOVERY 的 bias 是 0）, 所以必须先保证 EXIT2 的持续时间.
           2026-12-07 实车: 右环 EXIT2 只停 1 帧就切 RECOVERY -> 车没拐出去,一直在环里绕; 同一天左环 EXIT2 自然停了 13 帧 -> 正常出环
           [V5.26] 右环单独放宽到 55 帧: 右环出环口要 ~1.1 s 的 +50 才拐得出去, 而 exit2_row_increased 会提前成立把它截短
           (2026-12-08 13:36 那次只 16 帧 -> 直直冲出赛道; 13:29 完美那次是 60 帧超时)。 */
        if((track_open_rows <= EREF_EXIT_CLEAN_OPEN_ROWS) &&
           (track_debug_w_fit >= EREF_EXIT_CLEAN_WFIT) &&
           (s_off_line <= EREF_EXIT_CLEAN_OFF))
        {
            if(s_ring_exit_clean < 255U) { s_ring_exit_clean ++; }
        }
        else
        {
            s_ring_exit_clean = 0U;
        }
        if((s_ring_exit_clean >= EREF_EXIT_CLEAN_FRAMES) &&
           (s_ring_state_frames >= EREF_RING_EXIT2_MIN_FRAMES))
        {
            Ring_Set_State(EREF_RING_RECOVERY);
            break;
        }
        if((s_ring_state_frames >= EREF_RING_EXIT2_MIN_FRAMES)
           && ((0 != exit2_row_increased) || (s_ring_state_frames >= EREF_RING_EXIT2_MAX_FRAMES)))
        {
            Ring_Set_State(EREF_RING_RECOVERY);
        }
        break;
    }

    case EREF_RING_RECOVERY:
        valley_row = -1;
        valley_col = -1;
        if(0 != Ring_Find_Recovery_Corner(direction, &valley_row, &valley_col))
        {
            s_ring_feature_count = 0U;

            if((s_ring_state_frames >= EREF_RING_RECOVERY_MIN_FRAMES)
               && (valley_row > EREF_RECOVERY_EXIT_ROW)
               && (((2U == direction) && (valley_col >= EREF_RECOVERY_RIGHT_EXIT_COL))
                   || ((1U == direction) && (valley_col <= EREF_RECOVERY_LEFT_EXIT_COL))))
            {
                Ring_Clear_State();
                break;
            }

            s_ring_recovery_valley_row = valley_row;
            s_ring_recovery_valley_col = valley_col;
            s_ring_prev_recovery_valley_row = valley_row;
        }
        else if(s_ring_prev_recovery_valley_row < 0)
        {
            if(s_ring_feature_count < EREF_RING_RECOVERY_WAIT)
            {
                s_ring_feature_count ++;
            }
            if(s_ring_feature_count >= EREF_RING_RECOVERY_WAIT)
            {
                Ring_Clear_State();
                break;
            }
        }
        break;

    default:
        Ring_Clear_State();
        break;
    }
}

/* ======================================== 圆环：初判与处理 ======================================== */
/* 参考 Element_Judgment_Left_Rings()（Camera.c:2129-2147） */
static void Element_Judgment_Left_Rings (void)
{
    uint8 fail = 0U;

    if(s_miss_right > 60)                                                    { fail |= 0x01U; }
    if(s_off_line > 60)                                                      { fail |= 0x02U; }
    if(s_left_jump_count < EREF_JUMP_MIN_COUNT)                              { fail |= 0x04U; }
    if((s_right_jump_count + s_right_jump_other_lost) > EREF_JUMP_OTHER_MAX) { fail |= 0x08U; }
    if(0 != Ring_OtherSide_Too_Much_Edge(1U))                                { fail |= 0x10U; }
    if(0U != s_ring_exit_cooldown)                                           { fail |= 0x20U; }
    if(Ring_HomeSide_Lost_Count(1U, EREF_HOMESIDE_MIN_ROW, EREF_HOMESIDE_MAX_ROW)
       < EREF_HOMESIDE_LOST_TH)                                              { fail |= 0x40U; }
    if(Ring_HomeSide_Lost_Count(2U, EREF_HOMESIDE_MIN_ROW, EREF_HOMESIDE_MAX_ROW)
       > EREF_ENTRY_OTHER_LOST_MAX)                                          { fail |= 0x80U; }

    /* [V5.54] 口要真的开了 */
    if(track_open_rows < (uint16)EREF_LOCK_OPEN_MIN)                         { fail |= 0x01U; }

    s_left_fail = (0 != s_rings) ? 0xFFU : fail;      /* 只做诊断，不参与判定 */

    if((0 != s_rings) || (0U != fail))
    {
        s_left_ok_frames = 0U;
        return;
    }
    /* 判据连续成立 EREF_LOCK_CONFIRM_FRAMES 帧才锁定: S 弯顶点的整片丢线是瞬态的 */
    if(s_left_ok_frames < 255U) { s_left_ok_frames ++; }
    if(s_left_ok_frames >= EREF_LOCK_CONFIRM_FRAMES)
    {
        s_left_ok_frames = 0U;
        s_rings = 1;
        Ring_Set_State(EREF_RING_CONFIRM);
    }
}

/* 参考 Element_Judgment_Right_Rings()（Camera.c:2150-2168） */
static void Element_Judgment_Right_Rings (void)
{
    uint8 fail = 0U;

    if(s_miss_left > 30)                                                     { fail |= 0x01U; }
    if(s_off_line > 32)                                                      { fail |= 0x02U; }
    if(s_right_jump_count < EREF_JUMP_MIN_COUNT_R)                           { fail |= 0x04U; }   /* [V5.45] 3 -> 2 */
    if((s_left_jump_count + s_left_jump_other_lost) > EREF_JUMP_OTHER_MAX_R) { fail |= 0x08U; }   /* [V5.46] 1 -> 3 */
    if(0 != Ring_OtherSide_Too_Much_Edge(2U))                                { fail |= 0x10U; }
    if(0U != s_ring_exit_cooldown)                                           { fail |= 0x20U; }
    if(Ring_HomeSide_Lost_Count(2U, EREF_HOMESIDE_MIN_ROW, EREF_HOMESIDE_MAX_ROW)
       < EREF_HOMESIDE_LOST_TH)                                              { fail |= 0x40U; }
    if(Ring_HomeSide_Lost_Count(1U, EREF_HOMESIDE_MIN_ROW, EREF_HOMESIDE_MAX_ROW)
       > EREF_ENTRY_OTHER_LOST_MAX)                                          { fail |= 0x80U; }

    /* [V5.54] 口要真的开了 */
    if(track_open_rows < (uint16)EREF_LOCK_OPEN_MIN)                         { fail |= 0x01U; }

    s_right_fail = (0 != s_rings) ? 0xFFU : fail;     /* 只做诊断，不参与判定 */

    if((0 != s_rings) || (0U != fail))
    {
        s_right_ok_frames = 0U;
        return;
    }
    if(s_right_ok_frames < 255U) { s_right_ok_frames ++; }
    if(s_right_ok_frames >= EREF_LOCK_CONFIRM_FRAMES_R)   /* [V5.47] 右环 10 -> 6 */
    {
        s_right_ok_frames = 0U;
        s_rings = 2;
        Ring_Set_State(EREF_RING_CONFIRM);
    }
}

/* ======================================== 十字（不移植） ========================================
* 参考的十字是“自底向上找 5 行连续稳定 -> 左边界右跳/右边界左跳 >=3 列 -> 上方 1 行无跳变
* -> 左右配对（行差 <=10） -> 两点拉线”。lead 用 ref_cross_probe.py 在我们的 0211 十字录像上
* 实测：换到 188x120 后 711 帧只命中 0~2 帧（stable 5/6/8 x jump 4/6 都试过），扫不到
* “连续稳定行 + 列突跳”——我们 28cm 机位 + 白 PVC 过曝，路口处两侧边界是被整片白/斜入吃掉的。
* 因此十字**继续走 element.c V5.14 的几何失效判据**（open_rows/open_near/open_white/w_fit），
* 本文件不提供十字补线，element_ref_cross_active() 恒 0。
***********************************************************************************************************/

/* ======================================== 主流程（参考 Scan_Element / Element_Handle） ======================================== */
static void eref_scan_element (void)
{
    if(s_ring_exit_cooldown > 0U)
    {
        s_ring_exit_cooldown --;
    }

    /* 每帧统计 14~80 行的相邻行边界断点（参考 Scan_Element 的默认行窗 7~40 的 2 倍）。 */
    s_left_jump_count  = (uint8)Ring_Check_Border_Jump(1U, EREF_JUMP_THRESHOLD,
                             EREF_JUMP_SCAN_MIN_ROW, EREF_JUMP_SCAN_MAX_ROW,
                             &s_left_jump_other_lost);
    s_right_jump_count = (uint8)Ring_Check_Border_Jump(2U, EREF_JUMP_THRESHOLD,
                             EREF_JUMP_SCAN_MIN_ROW, EREF_JUMP_SCAN_MAX_ROW,
                             &s_right_jump_other_lost);

    /* 圆环锁定后只推进圆环，不再识别新元素（十字由 element.c 负责）。 */
    if((0 != s_rings) || (EREF_RING_IDLE != s_ring_phase))
    {
        return;
    }

    Element_Judgment_Left_Rings();
    Element_Judgment_Right_Rings();
}

static void eref_element_handle (void)
{
    /* [V5.38] 补线恢复成"只要锁定就写"（= 13:07 那版）。
       V5.34 曾经把它推迟到 ENTRY 起，用来消掉假锁定期间按"想象中的环岛中线"走的问题；
       但副作用更大: ENTRY 那 0.2 s 里基础律拿到的还是原始环口几何, 老定义 trend 到 ±110 px
       (≈±160 milli), 把入环偏置 ±100 顶掉 —— 2026-12-10 10:52 左环"识别了没进去"就是这个:
       ENTRY 偏置 -100, 实测 turn 只有 -15; INSIDE 偏置 0, turn ≈ +10/-15。
       用户判断: S 弯几乎没有误判, 假锁定的代价可以接受, 先把"进得去"拿回来。 */
    if(1 == s_rings)
    {
        Ring_State_Update();
        if(1 == s_rings)
        {
            Ring_Rebuild_Fill(1U);
        }
    }
    else if(2 == s_rings)
    {
        Ring_State_Update();
        if(2 == s_rings)
        {
            Ring_Rebuild_Fill(2U);
        }
    }
}

/* ======================================== 对外接口 ======================================== */
void element_ref_init (void)
{
    int i;

    for(i = 0; i < EREF_H; i ++)
    {
        s_paint_col[i] = -1;
    }

    s_rings = 0;
    s_ring_phase = EREF_RING_IDLE;
    s_left_ok_frames = 0U;
    s_right_ok_frames = 0U;
    s_left_fail = 0U;
    s_right_fail = 0U;
    s_log_div = 0U;
    s_log_boot = 0U;
    s_ring_inside_clean = 0U;
    s_ring_inside_mouth_frames = 0U;
    s_ring_state_frames = 0U;
    s_ring_feature_count = 0U;
    s_ring_edge_squeezed = 0U;
    s_ring_prev_valley_row = -1;
    s_ring_home_lost_peak = 0U;
    s_ring_approach_close_frames = 0U;
    s_ring_near_mouth_passed = 0U;
    s_ring_entry_corner_row = -1;
    s_ring_entry_corner_col = -1;
    s_ring_exit1_corner1_row = -1;
    s_ring_exit1_corner1_col = -1;
    s_ring_exit1_corner2_row = -1;
    s_ring_exit1_corner2_col = -1;
    s_ring_exit1_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
    s_ring_exit2_miss_frames = EREF_EXIT_POINT_HOLD + 1U;
    s_ring_recovery_valley_row = -1;
    s_ring_recovery_valley_col = -1;
    s_ring_prev_recovery_valley_row = -1;
    s_ring_exit_cooldown = 0U;
    s_left_jump_other_lost = 0;
    s_right_jump_other_lost = 0;
    s_left_jump_count = 0U;
    s_right_jump_count = 0U;
    s_off_line = EREF_SCAN_TOP_ROW;
    s_miss_left = 0;
    s_miss_right = 0;
    s_band_lost_l = 0U;
    s_band_lost_r = 0U;
}

void element_ref_process (void)
{
    int i;

#if EREF_LOG_ENABLE
    /* [V5.23] 开跑第一帧打一行版本指纹：以后核版本直接看日志，不用再翻 ELF/HEX 时间戳。
       格式 RVER,<版本>,<编译日期>,<编译时间>,INSIDE转向,INSIDE上限帧,EXIT1最少帧 */
    if(0U == s_log_boot)
    {
        s_log_boot = 1U;
        printf("RVER,%s,%s,%s,%d,%d,%d\r\n", EREF_VERSION_STR, __DATE__, __TIME__,
               (int)EREF_STEER_INSIDE, (int)EREF_RING_INSIDE_MAX_FRAMES,
               (int)EREF_RING_EXIT1_MIN_FRAMES);
    }
#endif

    for(i = 0; i < EREF_H; i ++)
    {
        s_paint_col[i] = -1;
    }

    eref_status_scan();
    eref_scan_element();
    eref_element_handle();
#if EREF_LOG_ENABLE
    /* 环岛窗口内每 EREF_LOG_DIV 帧打一行: ms,ph,rings,fr,valley,jL,jR,mL,mR,off,open,wfit,bias,bl,br */
    if(0 != s_rings)
    {
        if(++ s_log_div >= EREF_LOG_DIV)
        {
            s_log_div = 0U;
            printf("R,%lu,%u,%d,%u,%d,%u,%u,%d,%d,%d,%u,%u,%d,%u,%u,%u,%u,%u\r\n",
                   (unsigned long)system_tick_ms,
                   (unsigned)s_ring_phase, (int)s_rings, (unsigned)s_ring_state_frames,
                   (int)s_ring_prev_valley_row, (unsigned)s_left_jump_count,
                   (unsigned)s_right_jump_count, (int)s_miss_left, (int)s_miss_right,
                   (int)s_off_line, (unsigned)track_open_rows, (unsigned)track_debug_w_fit,
                   (int)element_ref_steer_bias(), (unsigned)s_band_lost_l,
                   (unsigned)s_band_lost_r,
                   (unsigned)s_dbg_home_lost, (unsigned)s_dbg_peak, (unsigned)s_dbg_near);
        }
    }
    else
    {
        s_log_div = 0U;
    }
#endif
}

uint8 element_ref_ring_active (void)
{
    return (uint8)((0 != s_rings) || (EREF_RING_IDLE != s_ring_phase));
}

uint8 element_ref_ring_candidate (void)
{
    /* V5.21: s_left/right_ok_frames 在 track_cross_process() 之前更新。
       任一方向的初判开始连续成立就占用元素仲裁权，避免十字抢在 10 帧 CONFIRM 之前锁线。
       初判下一帧不成立会自清计数，不会制造 1.2 s 冷却；若十字已在 RUN，则立即交权，
       代价是一帧完整初判噪声也可能中止该次十字，需用 XR/XE(abort=3) 在车上专项观察。 */
    return (uint8)((0 != element_ref_ring_active()) ||
                   (0U != s_left_ok_frames) || (0U != s_right_ok_frames));
}

int8 element_ref_ring_dir (void)
{
    if(1 == s_rings) { return -1; }                 /* 参考 direction=1 = 左环 */
    if(2 == s_rings) { return  1; }                 /* 参考 direction=2 = 右环 */
    return 0;
}

uint8 element_ref_ring_phase (void)
{
    return (uint8)s_ring_phase;
}

uint8 element_ref_cross_active (void)
{
    /* 十字不移植（见文件中部说明），恒 0；十字速度/保持转向由 element.c V5.14 决定。 */
    return 0U;
}

uint8 element_ref_should_hold (void)
{
    return (uint8)((EREF_RING_RECOVERY == s_ring_phase)
                   && ((0U == s_ring_state_frames) || (s_ring_prev_recovery_valley_row < 0)));
}

/* 供 element.c / 日志查断点计数与丢线状态（可选） */
uint8 element_ref_left_jumps (void)     { return s_left_jump_count; }
uint8 element_ref_right_jumps (void)    { return s_right_jump_count; }
int16 element_ref_miss_left (void)      { return s_miss_left; }
int16 element_ref_miss_right (void)     { return s_miss_right; }
int16 element_ref_off_line (void)       { return s_off_line; }
uint8 element_ref_band_lost_l (void)    { return s_band_lost_l; }
uint8 element_ref_band_lost_r (void)    { return s_band_lost_r; }
int   element_ref_ring_valley  (void)   { return s_ring_prev_valley_row; }
int   element_ref_ring_corner  (void)   { return s_ring_entry_corner_row; }
uint16 element_ref_ring_frames (void)   { return s_ring_state_frames; }
int16 element_ref_rings        (void)   { return s_rings; }
/* 环岛转向偏置: 八态里直接给一个千分之转向比, 用 dir 取号(左环为负)。
   为什么需要: 2026-12-03 实车, 入环时补线把 dev 只拉到 -20 左右(ratio -0.05),
   按转向比算车只走 2 m 半径, 实际就是直着冲出环岛口 -> 车根本不进环。 */
int16 element_ref_steer_bias (void)
{
    int8 d = (2 == s_rings) ? (int8)(+1) : ((1 == s_rings) ? (int8)(-1) : (int8)0);

    if(0 == d)
    {
        return 0;
    }

    switch(s_ring_phase)
    {
    case EREF_RING_CONFIRM:  return (int16)(d * s_st_confirm);
    case EREF_RING_APPROACH: return (int16)(d * s_st_approach);
    case EREF_RING_ENTRY:    return (int16)(d * s_st_entry);
    case EREF_RING_INSIDE:   return (int16)(d * s_st_inside);
    case EREF_RING_EXIT1:
        /* [V5.50/52] 先沿原路径再走几帧, 再开始加出环偏置; 右环的延迟更长 */
        if(s_ring_state_frames < (uint16)((2 == s_rings) ? EREF_EXIT1_DELAY_FRAMES_R
                                                         : EREF_EXIT1_DELAY_FRAMES_L))
        {
            return 0;
        }
        return (int16)(d * ((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l));
    case EREF_RING_EXIT2:    return (int16)(d * ((2 == s_rings) ? s_st_exit2_r : s_st_exit2_l));
    default:                 return 0;
    }
}
static int16 eref_steer_clamp (int16 v)
{
    if(v < 0)   { v = 0; }
    if(v > 300) { v = 300; }
    return v;
}

void element_ref_steer_adjust (int16 delta)
{
    s_st_confirm  = eref_steer_clamp((int16)(s_st_confirm  + delta));
    s_st_approach = eref_steer_clamp((int16)(s_st_approach + delta));
    s_st_entry    = eref_steer_clamp((int16)(s_st_entry    + delta));
    s_st_inside   = eref_steer_clamp((int16)(s_st_inside   + delta));
    s_st_exit1_l  = eref_steer_clamp((int16)(s_st_exit1_l  + delta));
    s_st_exit2_l  = eref_steer_clamp((int16)(s_st_exit2_l  + delta));
    s_st_exit1_r  = eref_steer_clamp((int16)(s_st_exit1_r  + delta));
    s_st_exit2_r  = eref_steer_clamp((int16)(s_st_exit2_r  + delta));
}

int16 element_ref_steer_get (uint8 idx)
{
    switch(idx)
    {
    case 0: return s_st_confirm;
    case 1: return s_st_approach;
    case 2: return s_st_entry;
    case 3: return s_st_inside;
    case 4: return (int16)((2 == s_rings) ? s_st_exit1_r : s_st_exit1_l);
    case 5: return (int16)((2 == s_rings) ? s_st_exit2_r : s_st_exit2_l);
    default: return 0;
    }
}
/* V5.15 融合: element.c 的 V5.14 几何判据在实车上能稳定判到环岛(2026-12-03 实车 f98/f142),
   但参考实现的入口三连判(断点+对侧断点<=1+本侧丢线>=16)在实车帧上一次都没同时满足。
   所以让 V5.14 负责"点火", 参考实现负责八态 + 补线。 */
void element_ref_ring_force (int8 dir)
{
    if(0 != s_rings)
    {
        return;
    }
    if(0U != s_ring_exit_cooldown)
    {
        return;
    }
    if(dir > 0)
    {
        s_rings = 2;
    }
    else if(dir < 0)
    {
        s_rings = 1;
    }
    else
    {
        return;
    }
    Ring_Set_State(EREF_RING_CONFIRM);
}
uint8 element_ref_left_fail    (void)   { return s_left_fail; }
uint8 element_ref_left_ok      (void)   { return s_left_ok_frames; }
uint8 element_ref_right_ok     (void)   { return s_right_ok_frames; }
uint8 element_ref_right_fail   (void)   { return s_right_fail; }
