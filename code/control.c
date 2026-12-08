#include "code/control.h"
#include "code/element.h"
#include <math.h>

static volatile uint8 ctrl_state = CTRL_IDLE;
static uint8 ctrl_fault = CTRL_FAULT_NONE;
static uint8 ctrl_fault_event = CTRL_FAULT_NONE;
static uint8 ctrl_fault_brake_ticks = 0;
static volatile uint8 ctrl_run_done = 0;
static uint32 ctrl_start_tick = 0;
static uint32 ctrl_run_tick = 0;
extern volatile uint32 system_tick_ms;

static int16 ctrl_base_cmd = CTRL_BASE_DEFAULT;
static int8 ctrl_enc_dir_l = CTRL_LEFT_ENC_DIR;
static int8 ctrl_enc_dir_r = CTRL_RIGHT_ENC_DIR;
static int8 ctrl_steer_sign = CTRL_STEER_SIGN;

static float ctrl_base_f = 0.0f;
static float ctrl_base_out_f = 0.0f;
static uint8 ctrl_limit_reason = CTRL_LIMIT_NONE;
static uint8 ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
static uint32 ctrl_last_vision_ms = 0;
static uint32 ctrl_frame_dt_ms = 20;
static uint32 ctrl_last_la_change_ms = 0;
static uint8 ctrl_auto_lookahead = CTRL_AUTO_LOOKAHEAD_DEFAULT;
static int8  ctrl_la_band  = -1;              // V5.4.6: 自动前瞻当前档 0=S0(最近) 1=S1 2=S2(最远), -1=未初始化
static float ctrl_curv_ff_gain = CTRL_CURV_FF_GAIN_DEFAULT;   // V5.8: 曲率前馈增益(0=关)
static float ctrl_curv_abs_f      = 0.0f;      // V5.9.3: 滤波后的 |d2| (单帧尖峰被摊平)
extern uint8 element_ref_ring_candidate (void);   /* [V5.31] 环岛候选(锁上之前 10 帧)也要降速 */

static float ctrl_link_cap_base_f = 1.0e6f;    // V5.9.3: 斜坡后的限速 base (1e6 = 不限)

// V5.9.3: |d2| 一阶滤波. 实测 |d2| 中位 8、p90 20、max 80 —— 直接拿单帧值算限速,
//   一个坏帧就会把 base 从 20 砍到 6~12, 车身一顿. tau=100 ms: 单帧 80 只把 8 拉到 22,
//   真弯(持续 25) 三~四帧就跟上.
static void ctrl_curv_abs_update (uint32 dt_ms)
{
    float alpha = (float)dt_ms / CTRL_LINK_CAP_TAU_MS;
    int16 d2;

    if(alpha < 0.05f) { alpha = 0.05f; }
    if(alpha > 1.00f) { alpha = 1.00f; }

    if(0 == track_debug_curv_ok) { return; }        // 不可用时保持上一次的值

    d2 = track_debug_curv_d2;
    if(d2 < 0) { d2 = (int16)(-d2); }
    ctrl_curv_abs_f += alpha * ((float)d2 - ctrl_curv_abs_f);
}
static uint8 ctrl_la_speed_en  = CTRL_LA_SPEED_EN_DEFAULT;    // V5.8: 随速基准前瞻开关
static uint8 ctrl_la_confirm = 0;            // V5.4.6: 变近的连续确认计数
static uint8 ctrl_extended_speed = CTRL_EXTENDED_SPEED_DEFAULT;
static uint8 ctrl_ff_lut_enabled = CTRL_FF_LUT_DEFAULT;
static uint8 ctrl_speed_planner_enabled = CTRL_SPEED_PLANNER_DEFAULT;
static float ctrl_dev_f = 0.0f;
static float ctrl_trend_f = 0.0f;
static float ctrl_dev_kp = CTRL_DEV_KP_DEFAULT;
static float ctrl_dev_kp_ref = CTRL_DEV_KP_DEFAULT;   // V5.4.6: 用户调的绑定参数(在 REF_ROW 上)
static float ctrl_trend_kp = CTRL_TREND_KP_DEFAULT;
static float ctrl_trend_ff = CTRL_TREND_FF_DEFAULT;
static float ctrl_turn_ratio = 0.0f;
static float ctrl_hold_ratio = 0.0f;
static float ctrl_ratio_slew = CTRL_RATIO_SLEW_DEFAULT;
static float ctrl_target_l_f = 0.0f;
static float ctrl_target_r_f = 0.0f;
static uint8 ctrl_last_path_state = TRACK_PATH_LOST;

// V5.9: 前向声明 —— ctrl_auto_lookahead_update() 比它的定义先用到
static float ctrl_link_speed_cap_base (void);

static float ctrl_kp_cmd = CTRL_SPEED_KP;
static float ctrl_ki_cmd = CTRL_SPEED_KI;
static float ctrl_ff_cmd = CTRL_SPEED_FF;

static volatile uint32 ctrl_frame_seq = 0;
static volatile uint32 ctrl_last_frame_ms = 0;
static int16 ctrl_duty_l = 0;
static int16 ctrl_duty_r = 0;
static int16 ctrl_raw_speed_l = 0;
static int16 ctrl_raw_speed_r = 0;
static float ctrl_speed_l_f = 0.0f;
static float ctrl_speed_r_f = 0.0f;
static uint16 ctrl_stall_l_ms = 0;
static uint16 ctrl_stall_r_ms = 0;
static uint16 ctrl_reverse_l_ms = 0;
static uint16 ctrl_reverse_r_ms = 0;

// Baseline calibration state is retained.
static uint16 ctrl_cal_tick = 0;
static uint8 ctrl_cal_phase = 0;
static int32 ctrl_cal_sum = 0;

// V5.4.4: 元素层. 几何失效时把转向保持成"进入那一刻的样子", 不追被补出来的中线.
static uint8 ctrl_element_active_last = 0;
static float ctrl_element_hold_ratio   = 0.0f;
static uint8 ctrl_element_hold_last   = 0;      // V5.4.4 夜3: hold_valid 上一帧值, 0->1 时才采样保持值

typedef struct
{
    float kp;
    float ki;
    float last_err;
    float out;
} ctrl_pid_struct;

static ctrl_pid_struct ctrl_pid_l;
static ctrl_pid_struct ctrl_pid_r;

static uint8 ctrl_speed_filter_mode = CTRL_SPEED_FILTER_RAW;
static int16 ctrl_speed_hist_l[5];
static int16 ctrl_speed_hist_r[5];
static uint8 ctrl_speed_hist_index = 0;
static uint8 ctrl_speed_hist_count = 0;
static float ctrl_speed_ema_l = 0.0f;
static float ctrl_speed_ema_r = 0.0f;
static uint8 ctrl_speed_ema_valid = 0;

typedef struct
{
    uint32 t_ms;
    int16 dev;
    int16 trend;
    int16 turn_milli;
    int16 base_out_x10;
    int16 target_l_x10;
    int16 target_r_x10;
    int16 speed_l_x10;
    int16 speed_r_x10;
    int16 raw_l;
    int16 raw_r;
    int16 duty_l;
    int16 duty_r;
    uint16 hold_ms;
    uint8 path_state;
    uint8 confidence;
    uint8 white_rows;
    uint8 fault;
    uint8 limit_reason;
    uint8 lookahead_row;
    uint8 frame_dt_ms;
    int16 dev_raw;              // V5.4.2: 限幅前偏差
    int16 ratio_raw;            // V5.4.2: 三项合成、比例限幅之前的目标(千分)
    uint16 w_est;               // V5.4.2: 本帧全局宽度估计(V5.4.4 起=前瞻行期望宽度, 可超 255)
    uint8 la_src;               // V5.4.2: 前瞻行中线来源
    uint16 w_a_milli;           // V5.4.3: 宽度模型 a*1000
    uint8 w_fit;                // V5.4.3: 本帧拟合合格行占比(%), 0=未更新
    uint8 w_valid;              // V5.4.4: a 是否已被实帧确认(0=还在用默认值)
    // V5.4.4: 元素层（把观测和判决压成 4 B，dsram0 只够这么用）
    //   el: bit0-1 state | bit2-3 type | bit4-5 open_side(+1) | bit6 active | bit7 open_white>0
    uint8 el;
    uint8 open_rows;            // band 内张开行数
    uint8 open_pct;             // 最大 实测/模型 百分比
    uint8 open_run;             // 最长连续张开行数
    uint8 ring_phase;           // V5.4.5: 环岛状态机阶段(0=不在环岛)
    uint8 ring_up;              // V5.4.5: 岛侧上拐点行号(255=本帧没找到)
    uint8 ring_exit;            // V5.4.5: 出口侧中拐点行号(255=本帧没找到)
    uint8 ring_gap;             // V5.4.5: 岛侧开口长度(行)
    uint8 ring_open;            // V5.4.5: 岛侧开口连到底(=1, 车已到环岛口)
    uint8 ring_ogap;            // V5.4.5: 出口侧(外沿)开口长度
    uint8 ring_oopen;           // V5.4.5: 出口侧开口连到底(=1, 底部白区, 不算出口)
    // V5.7: 十字（主动重建）—— 6 B
    //   cross: bit0-1 phase | bit2-3 type | bit4 出口锚点成立 | bit5 本帧写了元素路径
    uint8 cross;
    uint8 cross_gap_lo;         // 口部下沿行号(255 = 本帧没看到)
    uint8 cross_gap_len;        // 开口长度(行)
    int16 cross_slope;          // 入口斜率, 单位 0.001 px/行(正 = 往右下)
    uint8 open_near;            // 张开行里落在近端的行数（以前没进日志，元素层进不去 OPEN 时查不到原因）
    uint8 w_resid;              // 实测宽相对"冻结 a"的合格行占比(%)，用来验 a=1390 到底对不对
    int8  curv_d2;              // V5.8: 本帧曲率二阶差分(有符号, 钳 +-127), 用来标定曲率前馈
} ctrl_log_struct;

/* V5.7.3: CPU0 DSPR(72 KB)放不下 448 x 72 B = 31.5 KB 的日志缓冲了。
 * 2026-12-01 链接报 ltc E112: 304 section(s) / 57K 无处安放 —— CPU0 侧已经贴着上限
 * (camera 22 KB + 日志 31.5 KB + 栈/CSA 14 KB)。
 * 日志只在按 Z 时读一次, 每帧只写 72 B, 挪到 CPU1 DSPR(120 KB)代价可以忽略;
 * CPU0 通过 SRI 写跨核 DSPR, 用法与 cpu0_main.c 里 frame_dump_image 完全相同。 */
#if defined(__TASKING__)
#pragma section all "cpu1_dsram"
#endif
static ctrl_log_struct ctrl_log[CTRL_LOG_SIZE];
#if defined(__TASKING__)
#pragma section all restore
#endif
static uint16 ctrl_log_index = 0;
static uint16 ctrl_log_total = 0;
static int16  ctrl_ratio_raw_milli = 0;   // V5.4.2: 限幅前目标比例
static uint8  ctrl_dev_rate_en   = CTRL_DEV_RATE_ENABLE;  // 2026-12-08: dev 速率项
static float  ctrl_dev_rate_t    = CTRL_DEV_RATE_T;       // 超前时间 s
static float  ctrl_dev_trk_pos   = 0.0f;                  // alpha-beta 位置估计
static float  ctrl_dev_trk_rate  = 0.0f;                  // alpha-beta 速率估计 px/s
static uint8  ctrl_dev_trk_vld   = 0;                     // 0 = 跟踪器还没吃到第一帧
static int16  ctrl_dev_rate_out  = 0;
static int16  ctrl_dev_rate_milli = 0;                    // 速率项折算成 ratio 千分(调试)

static float ctrl_absf (float v)
{
    return (v < 0.0f) ? -v : v;
}

static float ctrl_clampf (float v, float lo, float hi)
{
    if(v < lo) { return lo; }
    if(v > hi) { return hi; }
    return v;
}

static int16 ctrl_round_i16 (float v)
{
    return (int16)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static int16 ctrl_abs16 (int16 v)
{
    return (v < 0) ? -v : v;
}

static void ctrl_pid_reset (ctrl_pid_struct *pid)
{
    pid->kp = ctrl_kp_cmd;
    pid->ki = ctrl_ki_cmd;
    pid->last_err = 0.0f;
    pid->out = 0.0f;
}

static void ctrl_speed_filter_reset (void)
{
    uint8 i;
    for(i = 0; i < 5; i ++)
    {
        ctrl_speed_hist_l[i] = 0;
        ctrl_speed_hist_r[i] = 0;
    }
    ctrl_speed_hist_index = 0;
    ctrl_speed_hist_count = 0;
    ctrl_speed_ema_l = 0.0f;
    ctrl_speed_ema_r = 0.0f;
    ctrl_speed_ema_valid = 0;
    ctrl_speed_l_f = 0.0f;
    ctrl_speed_r_f = 0.0f;
    ctrl_raw_speed_l = 0;
    ctrl_raw_speed_r = 0;
}

static float ctrl_speed_average (const int16 *hist, uint8 samples)
{
    uint8 i;
    uint8 n = (ctrl_speed_hist_count < samples) ? ctrl_speed_hist_count : samples;
    int32 sum = 0;

    if(0 == n) { return 0.0f; }
    for(i = 0; i < n; i ++)
    {
        uint8 p = (uint8)((ctrl_speed_hist_index + 5U - 1U - i) % 5U);
        sum += hist[p];
    }
    return (float)sum / (float)n;
}

static void ctrl_speed_filter_push (int16 raw_l, int16 raw_r)
{
    ctrl_speed_hist_l[ctrl_speed_hist_index] = raw_l;
    ctrl_speed_hist_r[ctrl_speed_hist_index] = raw_r;
    ctrl_speed_hist_index = (uint8)((ctrl_speed_hist_index + 1U) % 5U);
    if(ctrl_speed_hist_count < 5U) { ctrl_speed_hist_count ++; }

    switch(ctrl_speed_filter_mode)
    {
        case CTRL_SPEED_FILTER_AVG3:
            ctrl_speed_l_f = ctrl_speed_average(ctrl_speed_hist_l, 3);
            ctrl_speed_r_f = ctrl_speed_average(ctrl_speed_hist_r, 3);
            break;
        case CTRL_SPEED_FILTER_AVG5:
            ctrl_speed_l_f = ctrl_speed_average(ctrl_speed_hist_l, 5);
            ctrl_speed_r_f = ctrl_speed_average(ctrl_speed_hist_r, 5);
            break;
        case CTRL_SPEED_FILTER_EMA:
            if(0 == ctrl_speed_ema_valid)
            {
                ctrl_speed_ema_l = raw_l;
                ctrl_speed_ema_r = raw_r;
                ctrl_speed_ema_valid = 1;
            }
            else
            {
                ctrl_speed_ema_l += CTRL_SPEED_EMA_ALPHA * ((float)raw_l - ctrl_speed_ema_l);
                ctrl_speed_ema_r += CTRL_SPEED_EMA_ALPHA * ((float)raw_r - ctrl_speed_ema_r);
            }
            ctrl_speed_l_f = ctrl_speed_ema_l;
            ctrl_speed_r_f = ctrl_speed_ema_r;
            break;
        case CTRL_SPEED_FILTER_RAW:
        default:
            ctrl_speed_l_f = raw_l;
            ctrl_speed_r_f = raw_r;
            break;
    }
}

static void ctrl_log_write (void)
{
    uint16 i = ctrl_log_index;

    ctrl_log[i].t_ms = system_tick_ms - ctrl_start_tick;
    ctrl_log[i].dev = track_dev;
    ctrl_log[i].trend = track_trend;
    ctrl_log[i].turn_milli = ctrl_round_i16(ctrl_turn_ratio * 1000.0f);
    ctrl_log[i].base_out_x10 = ctrl_round_i16(ctrl_base_out_f * 10.0f);
    ctrl_log[i].target_l_x10 = ctrl_round_i16(ctrl_target_l_f * 10.0f);
    ctrl_log[i].target_r_x10 = ctrl_round_i16(ctrl_target_r_f * 10.0f);
    ctrl_log[i].speed_l_x10 = ctrl_round_i16(ctrl_speed_l_f * 10.0f);
    ctrl_log[i].speed_r_x10 = ctrl_round_i16(ctrl_speed_r_f * 10.0f);
    ctrl_log[i].raw_l = ctrl_raw_speed_l;
    ctrl_log[i].raw_r = ctrl_raw_speed_r;
    ctrl_log[i].duty_l = ctrl_duty_l;
    ctrl_log[i].duty_r = ctrl_duty_r;
    ctrl_log[i].hold_ms = (track_path_hold_ms > 65535U) ? 65535U : (uint16)track_path_hold_ms;
    ctrl_log[i].path_state = track_path_state;
    ctrl_log[i].confidence = track_path_confidence;
    ctrl_log[i].white_rows = track_whiteout_rows;
    ctrl_log[i].fault = ctrl_fault;
    ctrl_log[i].limit_reason = ctrl_limit_reason;
    ctrl_log[i].lookahead_row = track_lookahead_row;
    ctrl_log[i].frame_dt_ms = (ctrl_frame_dt_ms > 255U) ? 255U : (uint8)ctrl_frame_dt_ms;
    ctrl_log[i].dev_raw = track_dev_raw;
    ctrl_log[i].ratio_raw = ctrl_ratio_raw_milli;
    ctrl_log[i].w_est = track_debug_w_est;
    ctrl_log[i].la_src = track_debug_la_src;
    ctrl_log[i].w_a_milli = track_debug_w_a_milli;
    ctrl_log[i].w_fit = track_debug_w_fit;
    ctrl_log[i].w_valid = track_debug_w_valid;
    ctrl_log[i].el = (uint8)((element_guidance.state & 0x03U) |
                             ((element_guidance.type & 0x03U) << 2) |
                             ((uint8)((int16)track_open_side + 1) << 4) |
                             ((element_guidance.active ? 1U : 0U) << 6) |
                             ((track_open_white > 0U ? 1U : 0U) << 7));
    ctrl_log[i].open_rows = track_open_rows;
    ctrl_log[i].open_pct = track_open_pct;
    ctrl_log[i].open_run = track_open_run;
    ctrl_log[i].ring_phase = track_ring_phase;
    if(track_ring_dir >= 0)
    {
        ctrl_log[i].ring_up   = track_corner_up_r.found ? track_corner_up_r.row : 255U;
        ctrl_log[i].ring_exit = track_corner_up_l.found ? track_corner_up_l.row : 255U;
        ctrl_log[i].ring_ogap = track_ring_gap_len_l;
        ctrl_log[i].ring_oopen = track_ring_gap_open_l;
    }
    else
    {
        ctrl_log[i].ring_up   = track_corner_up_l.found ? track_corner_up_l.row : 255U;
        ctrl_log[i].ring_exit = track_corner_up_r.found ? track_corner_up_r.row : 255U;
        ctrl_log[i].ring_ogap = track_ring_gap_len_r;
        ctrl_log[i].ring_oopen = track_ring_gap_open_r;
    }
    ctrl_log[i].ring_gap  = (track_ring_dir >= 0) ? track_ring_gap_len_r  : track_ring_gap_len_l;
    ctrl_log[i].ring_open = (track_ring_dir >= 0) ? track_ring_gap_open_r : track_ring_gap_open_l;

    // V5.7: 十字
    ctrl_log[i].cross = (uint8)((track_cross_phase & 0x03U) |
                                ((track_cross_type & 0x03U) << 2) |
                                ((255U != track_cross_exit_row) ? 0x10U : 0x00U) |
                                ((track_cross_path_rows > 0U)   ? 0x20U : 0x00U));
    ctrl_log[i].cross_gap_lo  = track_cross_gap_lo;
    ctrl_log[i].cross_gap_len = track_cross_gap_len;
    ctrl_log[i].cross_slope   = track_cross_slope;
    ctrl_log[i].open_near     = track_open_near;
    ctrl_log[i].w_resid       = track_debug_w_resid;
    ctrl_log[i].curv_d2       = (int8)((track_debug_curv_d2 > 127) ? 127 :
                                       ((track_debug_curv_d2 < -127) ? -127 : track_debug_curv_d2));

    ctrl_log_index = (uint16)((ctrl_log_index + 1U) % CTRL_LOG_SIZE);
    if(ctrl_log_total < CTRL_LOG_SIZE) { ctrl_log_total ++; }
}

static int16 ctrl_speed_limit (void)
{
    return ctrl_extended_speed ? CTRL_EXTENDED_SPEED_LIMIT : CTRL_SPEED_LIMIT;
}

static float ctrl_feedforward (uint8 wheel, float target)
{
    static const uint16 speed_table[8] = {0, 6, 12, 18, 24, 36, 48, 60};
    static const uint16 left_duty[8] = {0, 960, 1920, 2880, 3840, 5760, 7680, 9600};
    static const uint16 right_duty[8] = {0, 960, 1920, 2880, 3840, 5760, 7680, 9600};
    const uint16 *duty_table = (CTRL_RIGHT_WHEEL == wheel) ? right_duty : left_duty;
    float speed = ctrl_absf(target);
    float sign = (target < 0.0f) ? -1.0f : 1.0f;
    float duty = 0.0f;
    uint8 i;

    if(0 == ctrl_ff_lut_enabled) { return target * ctrl_ff_cmd; }
    for(i = 1; i < 8U; i ++)
    {
        if(speed <= (float)speed_table[i])
        {
            float position = (speed - (float)speed_table[i - 1]) /
                             (float)(speed_table[i] - speed_table[i - 1]);
            duty = (float)duty_table[i - 1] + position *
                   (float)(duty_table[i] - duty_table[i - 1]);
            return sign * duty;
        }
        duty = (float)duty_table[i];
    }
    return sign * duty;
}

static int16 ctrl_pid_calc (ctrl_pid_struct *pid, float target, float actual, float ff)
{
    float err;
    float delta;
    float old_trim;
    float candidate;
    float duty_unsat;
    float duty;

    if(ctrl_absf(target) < 0.001f)
    {
        pid->last_err = 0.0f;
        pid->out = 0.0f;
        return 0;
    }

    err = target - actual;
    delta = pid->kp * (err - pid->last_err) + pid->ki * err;
    old_trim = pid->out;
    candidate = ctrl_clampf(old_trim + delta, -CTRL_SPEED_TRIM_MAX, CTRL_SPEED_TRIM_MAX);
    duty_unsat = ff + candidate;

    if(((duty_unsat > (float)CTRL_DUTY_MAX) && (candidate > old_trim)) ||
       ((duty_unsat < -(float)CTRL_DUTY_MAX) && (candidate < old_trim)))
    {
        candidate = old_trim;
    }

    pid->out = candidate;
    pid->last_err = err;
    duty = ff + pid->out;
    duty = ctrl_clampf(duty, -(float)CTRL_DUTY_MAX, (float)CTRL_DUTY_MAX);
    return ctrl_round_i16(duty);
}

static void ctrl_reset_motion (void)
{
    ctrl_base_f = 0.0f;
    ctrl_base_out_f = 0.0f;
    ctrl_limit_reason = CTRL_LIMIT_NONE;
    ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
    ctrl_last_vision_ms = 0;
    ctrl_frame_dt_ms = 20;
    ctrl_dev_f = 0.0f;
    ctrl_trend_f = 0.0f;
    ctrl_turn_ratio = 0.0f;
    ctrl_hold_ratio = 0.0f;
    ctrl_target_l_f = 0.0f;
    ctrl_target_r_f = 0.0f;
    ctrl_duty_l = 0;
    ctrl_duty_r = 0;
    ctrl_stall_l_ms = 0;
    ctrl_stall_r_ms = 0;
    ctrl_reverse_l_ms = 0;
    ctrl_reverse_r_ms = 0;
    ctrl_run_tick = 0;
    ctrl_last_path_state = TRACK_PATH_LOST;
    ctrl_pid_reset(&ctrl_pid_l);
    ctrl_pid_reset(&ctrl_pid_r);
    ctrl_speed_filter_reset();
}

static void ctrl_enter_fault (uint8 fault)
{
    if(CTRL_FAULT_NONE == ctrl_fault)
    {
        ctrl_fault = fault;
        ctrl_fault_event = fault;
    }
    ctrl_state = CTRL_FAULT;
    ctrl_base_f = 0.0f;
    ctrl_base_out_f = 0.0f;
    ctrl_limit_reason = CTRL_LIMIT_NONE;
    ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
    ctrl_last_vision_ms = 0;
    ctrl_frame_dt_ms = 20;
    ctrl_target_l_f = 0.0f;
    ctrl_target_r_f = 0.0f;
    ctrl_turn_ratio = 0.0f;
    ctrl_duty_l = 0;
    ctrl_duty_r = 0;
    ctrl_fault_brake_ticks = CTRL_FAULT_BRAKE_MS / ENCODER_SAMPLE_MS;
    motor_brake(CTRL_LEFT_WHEEL);
    motor_brake(CTRL_RIGHT_WHEEL);
    ctrl_pid_reset(&ctrl_pid_l);
    ctrl_pid_reset(&ctrl_pid_r);
    ctrl_log_write();
}

static void ctrl_calib_step (void)
{
    ctrl_cal_tick ++;

    switch(ctrl_cal_phase)
    {
        case 0:
            motor_set_duty(CTRL_LEFT_WHEEL, CTRL_CAL_DUTY);
            motor_stop(CTRL_RIGHT_WHEEL);
            ctrl_cal_sum += encoder_get_delta(CTRL_LEFT_WHEEL);
            if(ctrl_cal_tick >= (CTRL_CAL_MS / ENCODER_SAMPLE_MS))
            {
                ctrl_enc_dir_l = (ctrl_cal_sum < 0) ? -1 : 1;
                ctrl_cal_sum = 0;
                ctrl_cal_tick = 0;
                ctrl_cal_phase = 1;
            }
            break;
        case 1:
            motor_stop(CTRL_LEFT_WHEEL);
            motor_set_duty(CTRL_RIGHT_WHEEL, CTRL_CAL_DUTY);
            ctrl_cal_sum += encoder_get_delta(CTRL_RIGHT_WHEEL);
            if(ctrl_cal_tick >= (CTRL_CAL_MS / ENCODER_SAMPLE_MS))
            {
                ctrl_enc_dir_r = (ctrl_cal_sum < 0) ? -1 : 1;
                ctrl_cal_sum = 0;
                ctrl_cal_tick = 0;
                ctrl_cal_phase = 2;
            }
            break;
        default:
            motor_stop(CTRL_LEFT_WHEEL);
            motor_stop(CTRL_RIGHT_WHEEL);
            ctrl_state = CTRL_IDLE;
            ctrl_cal_phase = 0;
            ctrl_cal_tick = 0;
            break;
    }
}

void control_init (void)
{
    motor_encoder_init();
    ctrl_state = CTRL_IDLE;
    ctrl_fault = CTRL_FAULT_NONE;
    ctrl_fault_event = CTRL_FAULT_NONE;
    ctrl_fault_brake_ticks = 0;
    ctrl_run_done = 0;
    ctrl_frame_seq = 0;
    ctrl_last_frame_ms = 0;
    ctrl_enc_dir_l = CTRL_LEFT_ENC_DIR;
    ctrl_enc_dir_r = CTRL_RIGHT_ENC_DIR;
    ctrl_cal_tick = 0;
    ctrl_cal_phase = 0;
    ctrl_cal_sum = 0;
    ctrl_reset_motion();
    control_log_reset();
}

void control_notify_frame (void)
{
    ctrl_frame_seq ++;
    ctrl_last_frame_ms = system_tick_ms;
}

void control_start (void)
{
    uint32 now = system_tick_ms;

    if(CTRL_RUN == ctrl_state) { return; }
    if(CTRL_IDLE != ctrl_state) { return; }
    if(CTRL_FAULT_NONE != ctrl_fault) { return; }
    if((0 == ctrl_frame_seq) || ((now - ctrl_last_frame_ms) > CTRL_VISION_TIMEOUT_MS)) { return; }
    if((TRACK_PATH_NORMAL != track_path_state) ||
       (track_path_confidence < 70U) ||
       ((now - track_frame_stamp_ms) > CTRL_VISION_TIMEOUT_MS))
    {
        return;
    }

    ctrl_reset_motion();
    control_log_reset();
    ctrl_run_done = 0;
    ctrl_start_tick = now;
    ctrl_state = CTRL_RUN;
}

void control_stop (void)
{
    ctrl_state = CTRL_IDLE;
    ctrl_base_f = 0.0f;
    ctrl_base_out_f = 0.0f;
    ctrl_limit_reason = CTRL_LIMIT_NONE;
    ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
    ctrl_last_vision_ms = 0;
    ctrl_frame_dt_ms = 20;
    ctrl_target_l_f = 0.0f;
    ctrl_target_r_f = 0.0f;
    ctrl_turn_ratio = 0.0f;
    ctrl_duty_l = 0;
    ctrl_duty_r = 0;
    ctrl_cal_phase = 0;
    ctrl_cal_tick = 0;
    motor_stop(CTRL_LEFT_WHEEL);
    motor_stop(CTRL_RIGHT_WHEEL);
    ctrl_pid_reset(&ctrl_pid_l);
    ctrl_pid_reset(&ctrl_pid_r);
}

void control_clear_fault (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    if(CTRL_FAULT == ctrl_state) { ctrl_state = CTRL_IDLE; }
    ctrl_fault = CTRL_FAULT_NONE;
    ctrl_fault_event = CTRL_FAULT_NONE;
    ctrl_fault_brake_ticks = 0;
    ctrl_stall_l_ms = 0;
    ctrl_stall_r_ms = 0;
    ctrl_reverse_l_ms = 0;
    ctrl_reverse_r_ms = 0;
    motor_stop(CTRL_LEFT_WHEEL);
    motor_stop(CTRL_RIGHT_WHEEL);
}

void control_emergency (void)
{
    ctrl_enter_fault(CTRL_FAULT_ESTOP);
}

uint8 control_get_fault (void) { return ctrl_fault; }

uint8 control_take_fault_event (void)
{
    uint8 event = ctrl_fault_event;
    ctrl_fault_event = CTRL_FAULT_NONE;
    return event;
}

void control_calibrate (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    motor_stop(CTRL_LEFT_WHEEL);
    motor_stop(CTRL_RIGHT_WHEEL);
    ctrl_reset_motion();
    ctrl_fault_brake_ticks = 0;
    ctrl_fault = CTRL_FAULT_NONE;
    ctrl_fault_event = CTRL_FAULT_NONE;
    ctrl_cal_sum = 0;
    ctrl_cal_tick = 0;
    ctrl_cal_phase = 0;
    ctrl_state = CTRL_CALIB;
}

//-------------------------------------------------------------------------------------------------------------------
// V5.4.6: Kd 与前瞻行绑定
//   Kd 的物理含义是 W/(L*f), 所以换个前瞻行就必须换 Kd, 否则等于换增益.
//   11-29 的教训: LA=45(500mm) 配 Kd=0.0023, 几何上该配 0.0020, 高了 15% -> S 弯更难看.
//   现在只让用户调 "REF_ROW 上的 Kd", 实际值 = ref * 403/L(当前行), 配对永远成立.
//   距离表 = docs/技术文档.md 第6节的实测行->距离, 经 y' = -27 + 1.223(y+30) 换到 28 cm 机位
//   (见 docs/调试文档.md 3.6). **换机位必须重算这两张表**.
//-------------------------------------------------------------------------------------------------------------------
// V5.9: 表扩到 28..88 行 (698..272 mm). 40 行以上(>546 mm)与 80 行以下(<301 mm)
//   都是按 20 cm 机位标定表经 y'=-27+1.223(y+30) 外推的, 误差约 ±2 行.
static const uint8  ctrl_la_row_tab[14]  = {28, 32, 36, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 88};
static const uint16 ctrl_la_dist_tab[14] = {698, 640, 588, 546, 500, 461, 426, 395, 368, 343, 322, 301, 283, 272};

// V5.9: 反解 距离(mm) -> 行号. 表按行号递增、距离递减, 段内线性插值.
static uint8 ctrl_la_row_from_mm (float mm)
{
    uint8 i;
    float d0, d1, pos;

    if(mm >= (float)ctrl_la_dist_tab[0])  { return ctrl_la_row_tab[0]; }
    if(mm <= (float)ctrl_la_dist_tab[13]) { return ctrl_la_row_tab[13]; }
    for(i = 1U; i < 14U; i ++)
    {
        if(mm >= (float)ctrl_la_dist_tab[i])
        {
            d0 = (float)ctrl_la_dist_tab[i - 1];
            d1 = (float)ctrl_la_dist_tab[i];
            pos = (d0 - mm) / (d0 - d1);
            return (uint8)((float)ctrl_la_row_tab[i - 1] +
                           pos * (float)((int16)ctrl_la_row_tab[i] - (int16)ctrl_la_row_tab[i - 1]));
        }
    }
    return ctrl_la_row_tab[13];
}


static float ctrl_la_distance_mm (uint8 row)
{
    uint8 i;
    float pos;

    if(row <= ctrl_la_row_tab[0]) { return (float)ctrl_la_dist_tab[0]; }
    for(i = 1; i < 14U; i ++)
    {
        if(row <= ctrl_la_row_tab[i])
        {
            pos = (float)(row - ctrl_la_row_tab[i - 1]) /
                  (float)(ctrl_la_row_tab[i] - ctrl_la_row_tab[i - 1]);
            return (float)ctrl_la_dist_tab[i - 1] +
                   pos * (float)((int16)ctrl_la_dist_tab[i] - (int16)ctrl_la_dist_tab[i - 1]);
        }
    }
    return (float)ctrl_la_dist_tab[13];
}

/* 2026-12-04 随速增益衰减. 只降不升 —— base_out 低于参考值时返回 1.0,
 * 所以低速段的转向手感与改动前完全一致, 只有高速才收增益.
 * 注意 ctrl_base_out_f 起步是 0, 不做"只降不升"就会在启动瞬间把 Kd 放大到 10 倍. */
static float ctrl_gain_speed_scale (void)
{
    float s = 1.0f;

    if(ctrl_base_out_f > (float)CTRL_GAIN_REF_BASE)
    {
        s = (float)CTRL_GAIN_REF_BASE / ctrl_base_out_f;
        if(s < CTRL_GAIN_SCALE_MIN) { s = CTRL_GAIN_SCALE_MIN; }
    }
    return s;
}

static void ctrl_dev_kp_bind (void)
{
    float dist = ctrl_la_distance_mm(track_lookahead_row);

    if(dist < 1.0f) { dist = 1.0f; }
    ctrl_dev_kp = ctrl_dev_kp_ref * (CTRL_DEV_KP_REF_MM / dist) * ctrl_gain_speed_scale();
}

/* 2026-12-08: dev 速率估计 (alpha-beta). 推导见 control.h CTRL_DEV_RATE_* 注释.
 * 输出 ctrl_dev_rate_out (px/s), 供 Kd*T 超前项使用. */
static void ctrl_dev_rate_update (int16 dev, uint32 dt_ms)
{
    float dt = (float)dt_ms / 1000.0f;
    float err;

    if(dt < 0.001f) { dt = 0.001f; }
    /* 首帧(发车/复位后)直接对齐位置, 速率保持 0: 否则 dev 从 0 跳到第一帧的值
     * 会被当成一次阶跃, 微分项在起步第一帧甩出 100+ px/s -> 发车又拐。 */
    if(0 == ctrl_dev_trk_vld)
    {
        ctrl_dev_trk_pos  = (float)dev;
        ctrl_dev_trk_rate = 0.0f;
        ctrl_dev_rate_out = 0;
        ctrl_dev_trk_vld  = 1;
        return;
    }
    ctrl_dev_trk_pos += ctrl_dev_trk_rate * dt;
    err = (float)dev - ctrl_dev_trk_pos;
    ctrl_dev_trk_pos  += CTRL_DEV_TRK_A * err;
    ctrl_dev_trk_rate += CTRL_DEV_TRK_B * err / dt;
    if(ctrl_dev_trk_rate >  CTRL_DEV_RATE_MAX) { ctrl_dev_trk_rate =  CTRL_DEV_RATE_MAX; }
    if(ctrl_dev_trk_rate < -CTRL_DEV_RATE_MAX) { ctrl_dev_trk_rate = -CTRL_DEV_RATE_MAX; }
    ctrl_dev_rate_out = ctrl_round_i16(ctrl_dev_trk_rate);
}

static void ctrl_dev_rate_reset (void)
{
    ctrl_dev_trk_vld  = 0;
    ctrl_dev_trk_pos  = 0.0f;
    ctrl_dev_trk_rate = 0.0f;
    ctrl_dev_rate_out = 0;
}

static float ctrl_ratio_limited (float target, uint32 dt_ms)
{
    float delta;
    float slew = ctrl_ratio_slew * ((float)dt_ms / CTRL_FRAME_REF_MS);
    target = ctrl_clampf(target, -CTRL_TURN_RATIO_MAX, CTRL_TURN_RATIO_MAX);
    delta = ctrl_clampf(target - ctrl_turn_ratio, -slew, slew);
    ctrl_turn_ratio += delta;
    return ctrl_turn_ratio;
}

// V5.8: 曲率前馈项. 只在 d2 有效时给, 死区软过渡(|d2|<=DB 直接 0), 单项限幅.
static float ctrl_curv_ff_term (void)
{
    float mag;
    float v;

    if(ctrl_absf(ctrl_curv_ff_gain) < 0.0001f) { return 0.0f; }
    if(0 == track_debug_curv_ok)               { return 0.0f; }

    // V5.9.3: 幅值用滤波值(抗尖峰), 方向取原始 d2 的符号
    mag = ctrl_curv_abs_f;
    if(mag <= (float)CTRL_CURV_FF_DB) { return 0.0f; }
    mag -= (float)CTRL_CURV_FF_DB;

    v = ctrl_curv_ff_gain * mag;
    if(track_debug_curv_d2 < 0) { v = -v; }
    return ctrl_clampf(v, -CTRL_CURV_FF_MAX, CTRL_CURV_FF_MAX);
}

// V5.8: 目标提前量 ~1.0 s 的基准前瞻行(28 cm 机位, 距离查 ctrl_la_dist_tab[]).
//   行号大 = 近; 直线插值, base 超出 [14,32] 就夹住.
static int16 ctrl_la_speed_row (int16 base)
{
    static const int16 base_tab[10] = {14, 16, 18, 20, 22, 24, 26, 28, 30, 32};
    static const int16 row_tab[10]  = {88, 75, 67, 59, 50, 47, 43, 38, 35, 31};
    uint8 i;

    if(base <= base_tab[0]) { return row_tab[0]; }
    if(base >= base_tab[9]) { return row_tab[9]; }
    for(i = 1U; i < 10U; i ++)
    {
        if(base <= base_tab[i])
        {
            return (int16)((int16)row_tab[i - 1] +
                   ((base - base_tab[i - 1]) * (int16)(row_tab[i] - row_tab[i - 1])) /
                   (base_tab[i] - base_tab[i - 1]));
        }
    }
    return row_tab[9];
}


static void ctrl_auto_lookahead_update (uint32 now_ms)
{
    static const uint8 row_tab[3] = {CTRL_LA_ROW_S0, CTRL_LA_ROW_S1, CTRL_LA_ROW_S2};
    int8  old_band;
    int16 curv;
    int16 row;
    int16 target;

    if((0 == ctrl_auto_lookahead) && (0 == ctrl_la_speed_en) &&
       (0 == ctrl_speed_planner_enabled)) { return; }
    if((now_ms - ctrl_last_la_change_ms) < CTRL_LA_CHANGE_MIN_MS) { return; }

    row = (int16)track_lookahead_row;

    // V5.9: 曲率联动优先 —— 前瞻跟着**限速后的实际车速**走, L = v_eff·T
    if(0 != ctrl_speed_planner_enabled)
    {
        float cap   = ctrl_link_speed_cap_base();
        float v_eff = (float)ctrl_base_cmd;
        if(v_eff > cap) { v_eff = cap; }
        target = (int16)ctrl_la_row_from_mm(v_eff * CTRL_LA_SPEED_MM_PER_BASE * CTRL_LINK_T_S);
    }
    else if(0 != ctrl_la_speed_en)
    {
        target = ctrl_la_speed_row(ctrl_base_cmd);
    }
    else
    {
        // 刚打开 ! : 按当前行推断档位, 不要一上来就跳
        if(ctrl_la_band < 0)
        {
            if(row <= (int16)(CTRL_LA_ROW_S2 + 4U))      { ctrl_la_band = 2; }
            else if(row <= (int16)(CTRL_LA_ROW_S1 + 4U))  { ctrl_la_band = 1; }
            else                                           { ctrl_la_band = 0; }
        }

        // 曲率不可用(补线/白化/出画)时保持当前档, 不要跳回直道档
        if(0 == track_debug_curv_ok) { return; }

        curv = track_debug_curv_d2;
        if(curv < 0) { curv = (int16)(-curv); }

        old_band = ctrl_la_band;
        // K14(2026-12-02): 改成按"当前档"分派，补上 S1 -> S0 的回归路径。
        //   原写法 old_band<2 只判进档、old_band==2 只判退档，于是从 S1 既回不到 S0，
        //   也进不了 S2 以外的任何出口 —— 直道一直停在 56 行（实测 S0(65) 占比 0%~1%）。
        if(old_band >= 2)
        {
            // 在 S2(最远)：曲率变小逐级退回
            if(curv < (int16)(CTRL_CURV_D2_S1 - CTRL_CURV_HYST))       { ctrl_la_band = 0; }
            else if(curv < (int16)(CTRL_CURV_D2_S2 - CTRL_CURV_HYST)) { ctrl_la_band = 1; }
        }
        else if(old_band == 1)
        {
            // 在 S1：曲率变大进 S2，曲率掉到直道线以下回 S0（原来缺这一条）
            if(curv > (int16)(CTRL_CURV_D2_S2 + CTRL_CURV_HYST))       { ctrl_la_band = 2; }
            else if(curv < (int16)(CTRL_CURV_D2_S1 - CTRL_CURV_HYST))  { ctrl_la_band = 0; }
        }
        else
        {
            // 在 S0(最近)：只往上走
            if(curv > (int16)(CTRL_CURV_D2_S2 + CTRL_CURV_HYST))       { ctrl_la_band = 2; }
            else if(curv > (int16)(CTRL_CURV_D2_S1 + CTRL_CURV_HYST))  { ctrl_la_band = 1; }
        }

        // 档号变大 = 行号变小 = **看得更远**(deff 降低, 转向变缓): 现在要连续确认;
        // 档号变小 = 行号变大 = 看得更近(转向变急): 立即生效, 不必确认.
        // 注: 若按"激进的方向才需确认"的说法, 这两条该互换 —— 那会改行为, 单列一条见待修改清单 D10.
        if(ctrl_la_band > old_band)
        {
            if(++ ctrl_la_confirm < CTRL_LA_STEP_CONFIRM) { ctrl_la_band = old_band; }
            else { ctrl_la_confirm = 0; }
        }
        else
        {
            ctrl_la_confirm = 0;
        }

        target = (int16)row_tab[(uint8)ctrl_la_band];
    }

    if(target < row)
    {
        row -= (int16)CTRL_LA_STEP_ROWS;
        if(row < target) { row = target; }
    }
    else if(target > row)
    {
        row += (int16)CTRL_LA_STEP_ROWS;
        if(row > target) { row = target; }
    }

    if(row != (int16)track_lookahead_row)
    {
        track_set_lookahead((uint8)row);
        ctrl_dev_kp_bind();                         // 行变了同一帧就把 Kd 重算掉, 不留一帧空档
        ctrl_last_la_change_ms = now_ms;
    }
}

// V5.9: 曲率 -> 允许的 base(供 `9` 用). 曲率不可用/直道时返回一个很大的值(等于不限).
//   为什么不再按 ratio 判弯: 一旦开曲率前馈, ratio 里就混进了 kc·d2 的大项,
//   ratio 不再代表曲率; 而 d2 是直接观测, 不受控制输出影响.
// V5.9.3: 曲率 -> 允许的 base 的目标值(不斜坡). 直道/曲率不可用返回 1e6(不限).
static float ctrl_link_cap_target (void)
{
    float R;
    float v_cap;

    if(0 == track_debug_curv_ok)                     { return 1.0e6f; }
    if(ctrl_curv_abs_f <= (float)CTRL_CURV_FF_DB)    { return 1.0e6f; }

    R     = CTRL_CURV_D2_TO_R / ctrl_curv_abs_f;                                   // mm
    v_cap = (2.0f * CTRL_LINK_DEV_ALLOW_PX * R) / (CTRL_CAM_F_PX * CTRL_LINK_T_S);  // mm/s
    return v_cap / CTRL_LA_SPEED_MM_PER_BASE;
}

// V5.9.3: 每帧把 cap 朝目标挪一步(每帧 <= CTRL_LINK_CAP_STEP), 让限速是"收进来/放出去"
//   而不是"踩一脚刹车". 每帧只调一次, 且早于限速块和前瞻块.
static void ctrl_link_cap_update (void)
{
    float target = ctrl_link_cap_target();

    if(target < ctrl_link_cap_base_f)
    {
        ctrl_link_cap_base_f -= CTRL_LINK_CAP_STEP;
        if(ctrl_link_cap_base_f < target) { ctrl_link_cap_base_f = target; }
    }
    else if(target > ctrl_link_cap_base_f)
    {
        ctrl_link_cap_base_f += CTRL_LINK_CAP_STEP;
        if(ctrl_link_cap_base_f > target) { ctrl_link_cap_base_f = target; }
    }
}

#if CTRL_SCHED_ENABLE
/* 随速调度: 只压 base, 不碰前瞻. 返回值是这一帧允许的最大 base. */
static float ctrl_sched_cap (void)
{
    float d2;
    float k;

    if(0 != element_guidance.active)
    {
        return (float)CTRL_SCHED_BASE_ELEMENT;
    }
    if(0 == track_debug_curv_ok)
    {
        return (float)CTRL_SCHED_BASE_STRAIGHT;
    }

    d2 = ctrl_curv_abs_f;
    if(d2 <= (float)CTRL_SCHED_D2_LO) { return (float)CTRL_SCHED_BASE_STRAIGHT; }
    if(d2 >= (float)CTRL_SCHED_D2_HI) { return (float)CTRL_SCHED_BASE_MIN; }

    k = (d2 - (float)CTRL_SCHED_D2_LO) /
        ((float)CTRL_SCHED_D2_HI - (float)CTRL_SCHED_D2_LO);
    return (float)CTRL_SCHED_BASE_STRAIGHT -
           k * ((float)CTRL_SCHED_BASE_STRAIGHT - (float)CTRL_SCHED_BASE_MIN);
}
#endif

// 读当前(已斜坡)的限速值; 纯函数, 没有副作用.
static float ctrl_link_speed_cap_base (void)
{
    return ctrl_link_cap_base_f;
}

void control_vision_update (void)
{
    float target_ratio;
    float filter_alpha;
    float dev_rate_term;
    uint32 now = system_tick_ms;
    uint32 dt_ms;
    uint8 path_state = track_path_state;
    int16 dev_sample = track_dev;
    int16 trend_sample = track_trend;

    /* 2026-12-08: 贴边保护. |dev| >= CTRL_DEV_USE_MAX 时中线已经贴着图像边界(或 187 坏列),
     * 再按比例放大只是把 0.19~0.28 的比例甩出去; 按 88 px 算, 幅值封顶. */
    if(dev_sample >  (int16)CTRL_DEV_USE_MAX) { dev_sample =  (int16)CTRL_DEV_USE_MAX; }
    if(dev_sample < -(int16)CTRL_DEV_USE_MAX) { dev_sample = -(int16)CTRL_DEV_USE_MAX; }

    ctrl_ratio_raw_milli = 0;
    if(0 == ctrl_last_vision_ms) { dt_ms = 20U; }
    else { dt_ms = now - ctrl_last_vision_ms; }
    ctrl_last_vision_ms = now;
    if(0U == dt_ms) { dt_ms = 1U; }
    if(dt_ms > CTRL_FRAME_DT_MAX_MS) { dt_ms = CTRL_FRAME_DT_MAX_MS; }
    ctrl_frame_dt_ms = dt_ms;
    filter_alpha = 1.0f - powf(1.0f - CTRL_FILTER_ALPHA,
                               (float)dt_ms / CTRL_FRAME_REF_MS);
    ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
    ctrl_dev_kp_bind();          // V5.4.6: 按当前前瞻行算实际 Kd (idle 时也刷新, 方便 e 看值)
    ctrl_curv_abs_update(dt_ms);
    ctrl_link_cap_update();

    if(CTRL_RUN != ctrl_state)
    {
        ctrl_base_f = 0.0f;
        ctrl_base_out_f = 0.0f;
        ctrl_limit_reason = CTRL_LIMIT_NONE;
        ctrl_last_vision_ms = 0;
        ctrl_frame_dt_ms = 20;
        ctrl_target_l_f = 0.0f;
        ctrl_target_r_f = 0.0f;
        ctrl_turn_ratio = 0.0f;
        ctrl_dev_f = 0.0f;
        ctrl_trend_f = 0.0f;
        ctrl_dev_rate_reset();
        ctrl_element_active_last = 0;
        ctrl_element_hold_last   = 0;
        return;
    }

    /* 2026-12-08: 速率估计每帧都跑(不管 path_state), 保证 `4` 打开时速率已经收敛;
     * 转向使用只在 NORMAL/RECOVERY/WHITEOUT 分支里做. */
    ctrl_dev_rate_update(dev_sample, dt_ms);
    dev_rate_term = (0 != ctrl_dev_rate_en) ?
                    (ctrl_dev_kp * ctrl_dev_rate_t * (float)ctrl_dev_rate_out) : 0.0f;
    ctrl_dev_rate_milli = ctrl_round_i16(dev_rate_term * 1000.0f);

    if(0 == ctrl_base_cmd)
    {
        path_state = TRACK_PATH_LOST;
    }

    if((TRACK_PATH_HOLD == path_state) && (TRACK_PATH_HOLD != ctrl_last_path_state))
    {
        ctrl_hold_ratio = ctrl_turn_ratio;
    }

    switch(path_state)
    {
        case TRACK_PATH_NORMAL:
        case TRACK_PATH_RECOVERY:
        case TRACK_PATH_WHITEOUT_FOLLOW:
            ctrl_dev_f += filter_alpha * ((float)dev_sample - ctrl_dev_f);
            ctrl_trend_f += filter_alpha * ((float)trend_sample - ctrl_trend_f);
            /* 2026-12-08: + dev_rate_term = Kd*T*d(dev)/dt —— 补掉这根环上唯一的阻尼.
             * 符号与 Kd 同向: P 是负反馈(dev 正 -> 往正打), 速率项在 dev 继续变大时多打一点,
             * 相当于提前收手, 这是超前, 不是正反馈. */
            target_ratio = (ctrl_dev_kp * ctrl_dev_f + dev_rate_term +
                            ctrl_trend_kp * ctrl_trend_f +
                            ctrl_trend_ff * (float)track_trend +
                            ctrl_curv_ff_term()) * ctrl_steer_sign;
            /* V5.15: 元素层转向偏置(环岛八态). 我们的机位补线只能把 dev 拉到 -20 左右,
               按 Kd 折成 ratio 只有 0.05, 车直着冲出环岛口 -> 环岛阶段直接加偏置。 */
            if(0 != element_guidance.steer_bias)
            {
                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;
            }
            ctrl_ratio_raw_milli = ctrl_round_i16(target_ratio * 1000.0f);
            ctrl_ratio_limited(target_ratio, dt_ms);
            ctrl_base_f = (float)ctrl_base_cmd;
            if(TRACK_PATH_RECOVERY == path_state)
            {
                ctrl_base_f *= CTRL_RECOVERY_SCALE;
                ctrl_plan_limit_reason = CTRL_LIMIT_RECOVERY;
            }
            if(TRACK_PATH_WHITEOUT_FOLLOW == path_state)
            {
                ctrl_base_f *= CTRL_WHITEOUT_FOLLOW_SCALE;
                ctrl_plan_limit_reason = CTRL_LIMIT_WHITEOUT;
            }
            if(TRACK_PATH_NORMAL == path_state) { ctrl_hold_ratio = ctrl_turn_ratio; }
            break;

        case TRACK_PATH_HOLD:
        {
            float elapsed = (track_path_hold_ms > TRACK_PATH_HOLD_MAX_MS) ?
                            (float)TRACK_PATH_HOLD_MAX_MS : (float)track_path_hold_ms;
            float progress = elapsed / (float)TRACK_PATH_HOLD_MAX_MS;
            float scale = 1.0f - (1.0f - CTRL_WHITEOUT_MIN_SCALE) * progress;
            ctrl_base_f = (float)ctrl_base_cmd * scale;
            ctrl_ratio_raw_milli = ctrl_round_i16(ctrl_hold_ratio * scale * 1000.0f);
            ctrl_ratio_limited(ctrl_hold_ratio * scale
                + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);
            ctrl_plan_limit_reason = CTRL_LIMIT_WHITEOUT;
            break;
        }

        case TRACK_PATH_LOST:
        default:
            // V5.4.4: 元素窗口内的 LOST 不刹车。
            // 2026-11-29 实测: 十字 8 帧里 4 帧 control_valid=0(全白行 65~72, 前瞻带整片白),
            // 固件在这里会先 HOLD 120 ms 再落 LOST, 而 LOST 原先是 base=0 —— 车会停在路口中间。
            // 十字里本来就没有中线可用, 所以这里按 HOLD 语义继续走: 转向保持进入元素时的值,
            // 速度降到 CTRL_ELEMENT_LOST_SCALE(60%), 盲走时长由元素层 2500 ms 上限兜住。
            // 元素窗口外仍然是原来的"刹车停车", 不会变成任何情况都盲走。
            if(element_guidance.active)
            {
                if(0 == ctrl_element_active_last)
                {
                    ctrl_element_hold_ratio = ctrl_turn_ratio;
                }
                ctrl_ratio_limited(ctrl_element_hold_ratio
                    + ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign, dt_ms);
                ctrl_base_f = (float)ctrl_base_cmd;     // 不在这里缩; 下面的元素块按 LOST 系数缩
                ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT;
                break;
            }
            ctrl_base_f = 0.0f;
            ctrl_turn_ratio = 0.0f;
            ctrl_hold_ratio = 0.0f;
            ctrl_dev_f = 0.0f;
            ctrl_trend_f = 0.0f;
            break;
    }

    // V5.4.4: 元素层. 只在"宽度模型撑不住"时才生效，并且只做两件事：
    //   1) 降速 —— 几何失效时先减速比先打方向有用；
    //   2) 开口内保持进入那一刻的转向，不再追当帧被补出来的中线。
    //      环岛阶段刻意不保持：环里"实测到的单边"是真实信息，强行保留旧转向会让车转不够。
    // 不改 dev / 不改 track_* 的观测值，只在控制这一侧用掉已经失效的合成中线。
    if(element_guidance.active)
    {
        if(element_guidance.hold_valid)
        {
            if(0 == ctrl_element_hold_last)
            {
                // V5.4.4 夜3: 只在"近端也白了"的那一刻采样保持值.
                // 以前是元素一激活就采样, 而白区在离开口还有半米时就先出现在远行,
                // 结果把出弯正在回正的转向提前冻死 -> 入十字就开始拐.
                ctrl_element_hold_ratio = ctrl_turn_ratio;
            }
            ctrl_turn_ratio += (ctrl_element_hold_ratio - ctrl_turn_ratio) * CTRL_ELEMENT_HOLD_ALPHA;
        }
        if(TRACK_PATH_LOST == path_state)
        {
            // 单个系数, 不再叠 base_scale: 元素窗口内 LOST 时的速度就是 base×60%
            ctrl_base_f = (float)ctrl_base_cmd * CTRL_ELEMENT_LOST_SCALE;
        }
        else
        {
            ctrl_base_f *= ((float)element_guidance.base_scale / 100.0f);
        }
        ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT;
    }
    ctrl_element_active_last = element_guidance.active;
    ctrl_element_hold_last   = element_guidance.hold_valid;

    /* [V5.31] 环岛段速度恒为 18（环岛候选期就开始降，直到环岛窗口结束）。
       环岛所有判据 / 出环转向帧数 / 补线偏移都是在 base=18 下标定的；
       跟着用户的阶段速度走会出现: base24 时入环 16.8(+33%)、环内 18(+18%) -> 出环拐多拐少、
       左右环时好时坏(19:19 右环 EXIT2 打满、左环 15 帧不拐; 19:52 左环假锁定后跳过整段)。
       现在: 环岛候选/环岛 active 一律 18，LOST 时 10.8，与用户 base 无关。 */
    if(((0 != element_guidance.active) && (ELEMENT_TYPE_RING == element_guidance.type))
       || (0U != element_ref_ring_candidate()))
    {
        /* [V5.31] 环岛段速度**恒为 18**：不看用户 base、不乘相位缩放(70/85/95)、候选期就开始降。 */
        float ring_ref = (float)CTRL_SCHED_BASE_RING_REF;

        if(ctrl_base_f > 0.0f)
        {
            /* [V5.32] 和 13:07 那版一致：base18 × 相位缩放 = 入环 12.6 / 环内 15.3 / RECOVERY 17.1 */
            if(TRACK_PATH_LOST == path_state)
            {
                ctrl_base_f = ring_ref * CTRL_ELEMENT_LOST_SCALE;
            }
            else
            {
                ctrl_base_f = ring_ref * ((float)element_guidance.base_scale / 100.0f);
            }
            ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT;
        }
    }

    if(ctrl_speed_planner_enabled && (ctrl_base_f > 0.0f))
    {
        float curve_limit = ctrl_link_speed_cap_base();
        if(ctrl_base_f > curve_limit)                    // V5.9: 曲率联动限速
        {
            ctrl_base_f = curve_limit;
            ctrl_plan_limit_reason = CTRL_LIMIT_CURVE;
        }
    }


#if CTRL_SCHED_ENABLE
    /* 2026-12-08 随速调度: 直道 24 / 元素 18 / 弯道 24->16. 放在 planner 之后,
     * 所以元素段不会被曲率限速再往下压; 两边取 min, 不会互相乘. */
    if(ctrl_base_f > 0.0f)
    {
        float sched = ctrl_sched_cap();
        if(ctrl_base_f > sched)
        {
            ctrl_base_f = sched;
            if(0 != element_guidance.active) { ctrl_plan_limit_reason = CTRL_LIMIT_ELEMENT; }
            else                              { ctrl_plan_limit_reason = CTRL_LIMIT_CURVE; }
        }
    }
#endif

    ctrl_auto_lookahead_update(now);
    ctrl_last_path_state = path_state;
}

void control_task (void)
{
    int16 enc_l;
    int16 enc_r;
    uint32 now = system_tick_ms;
    float diff;
    float base_target;
    float ratio_abs;

    encoder_update();
    enc_l = encoder_get_delta(CTRL_LEFT_WHEEL) * ctrl_enc_dir_l;
    enc_r = encoder_get_delta(CTRL_RIGHT_WHEEL) * ctrl_enc_dir_r;
    ctrl_raw_speed_l = enc_l;
    ctrl_raw_speed_r = enc_r;

    if(CTRL_CALIB == ctrl_state)
    {
        ctrl_calib_step();
        return;
    }

    if(CTRL_FAULT == ctrl_state)
    {
        if(ctrl_fault_brake_ticks > 0U)
        {
            ctrl_fault_brake_ticks --;
            motor_brake(CTRL_LEFT_WHEEL);
            motor_brake(CTRL_RIGHT_WHEEL);
        }
        else
        {
            motor_stop(CTRL_LEFT_WHEEL);
            motor_stop(CTRL_RIGHT_WHEEL);
        }
        return;
    }

    if(CTRL_RUN != ctrl_state)
    {
        ctrl_pid_reset(&ctrl_pid_l);
        ctrl_pid_reset(&ctrl_pid_r);
        ctrl_duty_l = 0;
        ctrl_duty_r = 0;
        ctrl_base_out_f = 0.0f;
    ctrl_limit_reason = CTRL_LIMIT_NONE;
    ctrl_plan_limit_reason = CTRL_LIMIT_NONE;
    ctrl_last_vision_ms = 0;
    ctrl_frame_dt_ms = 20;
        motor_stop(CTRL_LEFT_WHEEL);
        motor_stop(CTRL_RIGHT_WHEEL);
        return;
    }

    ctrl_speed_filter_push(enc_l, enc_r);
    if((0 == ctrl_frame_seq) || ((now - ctrl_last_frame_ms) > CTRL_VISION_TIMEOUT_MS))
    {
        ctrl_enter_fault(CTRL_FAULT_VISION_TIMEOUT);
        return;
    }

    if(CTRL_RUN_TIME_MS > 0)
    {
        ctrl_run_tick += ENCODER_SAMPLE_MS;
        if(ctrl_run_tick >= CTRL_RUN_TIME_MS)
        {
            control_stop();
            ctrl_run_tick = 0;
            ctrl_run_done = 1;
            return;
        }
    }

    if(((now - ctrl_start_tick) > CTRL_STALL_MS) &&
       (ctrl_abs16(ctrl_duty_l) > CTRL_STALL_DUTY) && (ctrl_absf(enc_l) < CTRL_STALL_SPEED))
    {
        ctrl_stall_l_ms += ENCODER_SAMPLE_MS;
    }
    else { ctrl_stall_l_ms = 0; }
    if(((now - ctrl_start_tick) > CTRL_STALL_MS) &&
       (ctrl_abs16(ctrl_duty_r) > CTRL_STALL_DUTY) && (ctrl_absf(enc_r) < CTRL_STALL_SPEED))
    {
        ctrl_stall_r_ms += ENCODER_SAMPLE_MS;
    }
    else { ctrl_stall_r_ms = 0; }
    if(ctrl_stall_l_ms >= CTRL_STALL_MS)
    {
        ctrl_enter_fault(CTRL_FAULT_STALL_LEFT);
        return;
    }
    if(ctrl_stall_r_ms >= CTRL_STALL_MS)
    {
        ctrl_enter_fault(CTRL_FAULT_STALL_RIGHT);
        return;
    }

    if(((ctrl_duty_l > CTRL_REVERSE_DUTY) && (enc_l < -CTRL_REVERSE_SPEED)) ||
       ((ctrl_duty_l < -CTRL_REVERSE_DUTY) && (enc_l > CTRL_REVERSE_SPEED)))
    {
        ctrl_reverse_l_ms += ENCODER_SAMPLE_MS;
    }
    else { ctrl_reverse_l_ms = 0; }
    if(((ctrl_duty_r > CTRL_REVERSE_DUTY) && (enc_r < -CTRL_REVERSE_SPEED)) ||
       ((ctrl_duty_r < -CTRL_REVERSE_DUTY) && (enc_r > CTRL_REVERSE_SPEED)))
    {
        ctrl_reverse_r_ms += ENCODER_SAMPLE_MS;
    }
    else { ctrl_reverse_r_ms = 0; }
    if((ctrl_reverse_l_ms >= CTRL_REVERSE_MS) || (ctrl_reverse_r_ms >= CTRL_REVERSE_MS))
    {
        ctrl_enter_fault(CTRL_FAULT_ENCODER_REVERSE);
        return;
    }

    base_target = ctrl_base_f;
    ratio_abs = ctrl_absf(ctrl_turn_ratio);
    if(base_target > ((float)ctrl_speed_limit() / (1.0f + ratio_abs)))
    {
        base_target = (float)ctrl_speed_limit() / (1.0f + ratio_abs);
        ctrl_limit_reason = CTRL_LIMIT_OUTER_WHEEL;
    }
    else
    {
        ctrl_limit_reason = ctrl_plan_limit_reason;
    }

    if(ctrl_base_out_f < base_target)
    {
        ctrl_base_out_f += CTRL_RAMP;
        if(ctrl_base_out_f > base_target) { ctrl_base_out_f = base_target; }
    }
    else if(ctrl_base_out_f > base_target)
    {
        ctrl_base_out_f -= CTRL_RAMP;
        if(ctrl_base_out_f < base_target) { ctrl_base_out_f = base_target; }
    }

    diff = ctrl_base_out_f * ctrl_turn_ratio;
    ctrl_target_l_f = ctrl_clampf(ctrl_base_out_f + diff, -(float)ctrl_speed_limit(), (float)ctrl_speed_limit());
    ctrl_target_r_f = ctrl_clampf(ctrl_base_out_f - diff, -(float)ctrl_speed_limit(), (float)ctrl_speed_limit());
    ctrl_duty_l = ctrl_pid_calc(&ctrl_pid_l, ctrl_target_l_f, ctrl_speed_l_f,
                                ctrl_feedforward(CTRL_LEFT_WHEEL, ctrl_target_l_f));
    ctrl_duty_r = ctrl_pid_calc(&ctrl_pid_r, ctrl_target_r_f, ctrl_speed_r_f,
                                ctrl_feedforward(CTRL_RIGHT_WHEEL, ctrl_target_r_f));
    motor_set_duty(CTRL_LEFT_WHEEL, (int16)(ctrl_duty_l * CTRL_LEFT_MOTOR_SIGN));
    motor_set_duty(CTRL_RIGHT_WHEEL, (int16)(ctrl_duty_r * CTRL_RIGHT_MOTOR_SIGN));
    ctrl_log_write();
}

void control_set_base_cmd (int16 base)
{
    if(base < 0) { base = 0; }
    if(base > ctrl_speed_limit()) { base = ctrl_speed_limit(); }
    if(base > CTRL_BASE_MAX) { base = CTRL_BASE_MAX; }
    ctrl_base_cmd = base;
}
int16 control_get_base_cmd (void) { return ctrl_base_cmd; }

void control_toggle_extended_speed (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_extended_speed = (0 == ctrl_extended_speed) ? 1 : 0;
    if((0 == ctrl_extended_speed) && (ctrl_base_cmd > CTRL_SPEED_LIMIT))
    {
        control_set_base_cmd(CTRL_SPEED_LIMIT);
    }
}
uint8 control_get_extended_speed (void) { return ctrl_extended_speed; }
int16 control_get_speed_limit (void) { return ctrl_speed_limit(); }

void control_toggle_ff_lut (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_ff_lut_enabled = (0 == ctrl_ff_lut_enabled) ? 1 : 0;
    ctrl_pid_reset(&ctrl_pid_l);
    ctrl_pid_reset(&ctrl_pid_r);
}
uint8 control_get_ff_lut (void) { return ctrl_ff_lut_enabled; }

void control_toggle_speed_planner (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_speed_planner_enabled = (0 == ctrl_speed_planner_enabled) ? 1 : 0;
    ctrl_la_band    = -1;                                      // V5.9: 换调度源, 档位重推
    ctrl_la_confirm = 0;
    ctrl_last_la_change_ms = system_tick_ms - CTRL_LA_CHANGE_MIN_MS;
}
uint8 control_get_speed_planner (void) { return ctrl_speed_planner_enabled; }

void control_toggle_steer_sign (void) { ctrl_steer_sign = (int8)(-ctrl_steer_sign); }
int8 control_get_steer_sign (void) { return ctrl_steer_sign; }

void control_adjust_dev_kp (int16 dir)
{
    ctrl_dev_kp_ref = ctrl_clampf(ctrl_dev_kp_ref + dir * 0.0001f, 0.0f, 0.0200f);
    ctrl_dev_kp_bind();                                         // V5.4.6: g/h 改的是绑定参数, 不是裸增益
}
void control_adjust_trend_kp (int16 dir)
{
    ctrl_trend_kp = ctrl_clampf(ctrl_trend_kp + dir * 0.0001f, 0.0f, 0.0200f);
}
void control_adjust_trend_ff (int16 dir)
{
    ctrl_trend_ff = ctrl_clampf(ctrl_trend_ff + dir * 0.0001f, 0.0f, 0.0040f);
}
void control_adjust_ratio_slew (int16 dir)
{
    ctrl_ratio_slew = ctrl_clampf(ctrl_ratio_slew + dir * 0.01f, 0.01f, 0.30f);
}
int16 control_get_dev_kp_x10000 (void) { return ctrl_round_i16(ctrl_dev_kp_ref * 10000.0f); }   // V5.4.6: 返回可调的那个(REF_ROW 上的值)
int16 control_get_dev_kp_eff_x10000 (void) { return ctrl_round_i16(ctrl_dev_kp * 10000.0f); }
int16 control_get_trend_kp_x10000 (void) { return ctrl_round_i16(ctrl_trend_kp * 10000.0f); }
int16 control_get_trend_ff_x10000 (void) { return ctrl_round_i16(ctrl_trend_ff * 10000.0f); }
int16 control_get_ratio_slew_milli (void) { return ctrl_round_i16(ctrl_ratio_slew * 1000.0f); }

void control_adjust_lookahead (int16 dir)
{
    int16 row = (int16)track_lookahead_row + dir * 2;
    ctrl_auto_lookahead = 0;
    if(row < TRACK_LOOKAHEAD_MIN) { row = TRACK_LOOKAHEAD_MIN; }
    if(row > TRACK_LOOKAHEAD_MAX) { row = TRACK_LOOKAHEAD_MAX; }
    track_set_lookahead((uint8)row);
}

void control_toggle_auto_lookahead (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_auto_lookahead = (0 == ctrl_auto_lookahead) ? 1 : 0;
    ctrl_la_band    = -1;                                      // V5.4.6: 重新推断档位
    ctrl_la_confirm = 0;
    ctrl_last_la_change_ms = system_tick_ms - CTRL_LA_CHANGE_MIN_MS;
}

uint8 control_get_auto_lookahead (void) { return ctrl_auto_lookahead; }
void control_adjust_curv_ff (int16 dir)
{
    ctrl_curv_ff_gain += (float)dir * CTRL_CURV_FF_GAIN_STEP;
    ctrl_curv_ff_gain = ctrl_clampf(ctrl_curv_ff_gain, -CTRL_CURV_FF_GAIN_MAX, CTRL_CURV_FF_GAIN_MAX);
}
int16 control_get_curv_ff_x10000 (void) { return ctrl_round_i16(ctrl_curv_ff_gain * 10000.0f); }

void control_toggle_dev_rate (void)
{
    ctrl_dev_rate_en = (0 == ctrl_dev_rate_en) ? 1 : 0;
}
uint8 control_get_dev_rate_en (void) { return ctrl_dev_rate_en; }
void control_adjust_dev_rate_t (int16 dir)
{
    ctrl_dev_rate_t = ctrl_clampf(ctrl_dev_rate_t + (float)dir * CTRL_DEV_RATE_T_STEP,
                                  CTRL_DEV_RATE_T_MIN, CTRL_DEV_RATE_T_MAX);
}
int16 control_get_dev_rate_t_x1000 (void) { return ctrl_round_i16(ctrl_dev_rate_t * 1000.0f); }
int16 control_get_dev_rate (void) { return ctrl_dev_rate_out; }
int16 control_get_dev_rate_term_milli (void) { return ctrl_dev_rate_milli; }

void control_toggle_speed_lookahead (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_la_speed_en = (0 == ctrl_la_speed_en) ? 1 : 0;
    ctrl_la_band    = -1;
    ctrl_la_confirm = 0;
    ctrl_last_la_change_ms = system_tick_ms - CTRL_LA_CHANGE_MIN_MS;
}
uint8 control_get_speed_lookahead (void) { return ctrl_la_speed_en; }
uint8 control_get_limit_reason (void) { return ctrl_limit_reason; }
uint32 control_get_frame_dt_ms (void) { return ctrl_frame_dt_ms; }

void control_cycle_speed_filter (void)
{
    if(CTRL_RUN == ctrl_state) { return; }
    ctrl_speed_filter_mode = (uint8)((ctrl_speed_filter_mode + 1U) % CTRL_SPEED_FILTER_MODE_NUM);
    ctrl_speed_filter_reset();
}
uint8 control_get_speed_filter (void) { return ctrl_speed_filter_mode; }
int16 control_get_raw_speed_l (void) { return ctrl_raw_speed_l; }
int16 control_get_raw_speed_r (void) { return ctrl_raw_speed_r; }

uint8 control_get_state (void) { return ctrl_state; }
int16 control_get_base (void) { return ctrl_round_i16(ctrl_base_f); }
int16 control_get_base_out (void) { return ctrl_round_i16(ctrl_base_out_f); }
int16 control_get_steer (void) { return ctrl_round_i16(ctrl_base_out_f * ctrl_turn_ratio); }
int16 control_get_turn_milli (void) { return ctrl_round_i16(ctrl_turn_ratio * 1000.0f); }
int16 control_get_target_l_x10 (void) { return ctrl_round_i16(ctrl_target_l_f * 10.0f); }
int16 control_get_target_r_x10 (void) { return ctrl_round_i16(ctrl_target_r_f * 10.0f); }
int16 control_get_speed_l (void) { return ctrl_round_i16(ctrl_speed_l_f); }
int16 control_get_speed_r (void) { return ctrl_round_i16(ctrl_speed_r_f); }
int16 control_get_speed_l_x10 (void) { return ctrl_round_i16(ctrl_speed_l_f * 10.0f); }
int16 control_get_speed_r_x10 (void) { return ctrl_round_i16(ctrl_speed_r_f * 10.0f); }
int16 control_get_duty_l (void) { return ctrl_duty_l; }
int16 control_get_duty_r (void) { return ctrl_duty_r; }
int16 control_get_pid_out_l (void) { return ctrl_round_i16(ctrl_pid_l.out); }
int16 control_get_pid_out_r (void) { return ctrl_round_i16(ctrl_pid_r.out); }
int8 control_get_enc_dir_l (void) { return ctrl_enc_dir_l; }
int8 control_get_enc_dir_r (void) { return ctrl_enc_dir_r; }

int16 control_get_run_left_s (void)
{
    int32 left;
    if((CTRL_RUN != ctrl_state) || (CTRL_RUN_TIME_MS <= 0)) { return -1; }
    left = (int32)CTRL_RUN_TIME_MS - (int32)ctrl_run_tick;
    if(left < 0) { left = 0; }
    return (int16)((left + 999) / 1000);
}

uint8 control_take_run_done (void)
{
    uint8 event = ctrl_run_done;
    ctrl_run_done = 0;
    return event;
}

void control_set_speed_pid (float kp, float ki, float ff)
{
    ctrl_kp_cmd = kp;
    ctrl_ki_cmd = ki;
    ctrl_ff_cmd = ff;
    ctrl_pid_reset(&ctrl_pid_l);
    ctrl_pid_reset(&ctrl_pid_r);
}
int16 control_get_speed_kp_x100 (void) { return ctrl_round_i16(ctrl_kp_cmd * 100.0f); }
int16 control_get_speed_ki_x100 (void) { return ctrl_round_i16(ctrl_ki_cmd * 100.0f); }
int16 control_get_speed_ff_x100 (void) { return ctrl_round_i16(ctrl_ff_cmd * 100.0f); }

void control_log_reset (void)
{
    ctrl_log_index = 0;
    ctrl_log_total = 0;
}
uint16 control_log_count (void) { return ctrl_log_total; }

void control_log_dump (void)
{
    uint16 i;
    uint16 start = (ctrl_log_total < CTRL_LOG_SIZE) ? 0 : ctrl_log_index;

    printf("t_ms,dev,trend,turn_milli,base_out_x10,target_l_x10,target_r_x10,speed_l_x10,speed_r_x10,raw_l,raw_r,duty_l,duty_r,hold_ms,path_state,confidence,white_rows,fault,limit_reason,lookahead_row,frame_dt_ms,dev_raw,ratio_raw,w_est,la_src,w_a,w_fit,w_valid,el,open_rows,open_pct,open_run,ring_phase,ring_up,ring_exit,ring_gap,ring_open,ring_ogap,ring_oopen,cross,cross_gap_lo,cross_gap_len,cross_slope,open_near,w_resid,curv_d2\r\n");
    for(i = 0; i < ctrl_log_total; i ++)
    {
        uint16 p = (uint16)((start + i) % CTRL_LOG_SIZE);
        ctrl_log_struct *log = &ctrl_log[p];
        printf("%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%u,%d\r\n",
               (unsigned long)log->t_ms,
               (int)log->dev, (int)log->trend, (int)log->turn_milli,
               (int)log->base_out_x10, (int)log->target_l_x10, (int)log->target_r_x10,
               (int)log->speed_l_x10, (int)log->speed_r_x10,
               (int)log->raw_l, (int)log->raw_r,
               (int)log->duty_l, (int)log->duty_r,
               (unsigned)log->hold_ms, (unsigned)log->path_state,
               (unsigned)log->confidence, (unsigned)log->white_rows,
               (unsigned)log->fault, (unsigned)log->limit_reason,
               (unsigned)log->lookahead_row, (unsigned)log->frame_dt_ms,
               (int)log->dev_raw, (int)log->ratio_raw,
               (unsigned)log->w_est, (unsigned)log->la_src,
               (unsigned)log->w_a_milli, (unsigned)log->w_fit,
               (unsigned)log->w_valid,
               (unsigned)log->el, (unsigned)log->open_rows,
               (unsigned)log->open_pct, (unsigned)log->open_run,
               (unsigned)log->ring_phase, (unsigned)log->ring_up,
               (unsigned)log->ring_exit, (unsigned)log->ring_gap,
               (unsigned)log->ring_open, (unsigned)log->ring_ogap,
               (unsigned)log->ring_oopen,
               (unsigned)log->cross, (unsigned)log->cross_gap_lo,
               (unsigned)log->cross_gap_len, (int)log->cross_slope,
               (unsigned)log->open_near, (unsigned)log->w_resid,
               (int)log->curv_d2);
    }
}
