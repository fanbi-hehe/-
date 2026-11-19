/*********************************************************************************************************************
* 文件名称          control
* 功能说明          闭合控制：视觉偏差 -> 差速环 + 编码器反馈 -> 速度环 PI -> 电机占空比
* 备注信息          速度环在 10ms 的 CCU60_CH0 中断里跑，方向环/速度规划在主循环每帧跑一次
********************************************************************************************************************/

#include "code/control.h"

//====================================================内部状态========================================================
typedef struct
{
    int16 kp;
    int16 ki;
    int16 last_err;
    int32 out;
}ctrl_pid_struct;

static ctrl_pid_struct ctrl_pid_l;
static ctrl_pid_struct ctrl_pid_r;

static volatile uint8 ctrl_state     = CTRL_IDLE;
static int16  ctrl_base_cmd  = CTRL_BASE_DEFAULT;       // 目标速度上限（计数/10ms）
static int16  ctrl_base      = 0;                       // 规划后的目标基础速度
static int16  ctrl_base_out  = 0;                       // 软启动后的实际基础速度
static int16  ctrl_steer     = 0;                       // 差速量, >0 右转
static int16  ctrl_speed_l   = 0;                       // 已按校准符号修正的轮速
static int16  ctrl_speed_r   = 0;
static int16  ctrl_duty_l    = 0;
static int16  ctrl_duty_r    = 0;
static int16  ctrl_steer_prev = 0;                      // 上一帧的转向输出(变化率限制用)
static int16  ctrl_dev_f     = 0;                       // 像素偏差低通后的值
static uint16 ctrl_stall_cnt = 0;                       // 堵转计时（单位：采样周期）
static uint16 ctrl_rev_cnt   = 0;                       // 正反馈计时（单位：采样周期）
static volatile uint8 ctrl_run_done = 0;                // 定时停车完成事件
static uint16 ctrl_run_tick  = 0;                       // 发车后计时（单位：采样周期）

static int8   ctrl_enc_dir_l = CTRL_LEFT_ENC_DIR;       // 编码器符号, 由校准改写
static int8   ctrl_enc_dir_r = CTRL_RIGHT_ENC_DIR;
static int8   ctrl_steer_sign = CTRL_STEER_SIGN;
static int16  ctrl_ld_px     = PP_LOOKAHEAD_PX;         // 纯跟踪前视距离(px当量), 串口 g/h 调
static int16  ctrl_trk_px    = PP_TRACK_PX;             // 轮距(px当量), 串口 d/f 调
static int16  ctrl_slew      = CTRL_STEER_SLEW;         // 转向变化率限制

static uint16 ctrl_cal_tick  = 0;                       // 校准计时
static uint8  ctrl_cal_phase = 0;                       // 校准阶段
static int32  ctrl_cal_sum   = 0;                       // 校准期间累计的原始计数

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     增量式 PI 计算
// 参数说明     pid             控制器
// 参数说明     target          目标速度（计数/10ms）
// 参数说明     actual          实际速度（计数/10ms）
// 返回参数     int16           占空比输出（-10000~10000）
// 备注信息     out += Kp*(e - e_last) + Ki*e；输出限幅顺便起到抗积分饱和的作用
//-------------------------------------------------------------------------------------------------------------------
static int16 ctrl_pid_calc (ctrl_pid_struct *pid, int16 target, int16 actual)
{
    int16 err   = (int16)(target - actual);
    int32 delta = (int32)pid->kp * (int32)(err - pid->last_err) + (int32)pid->ki * (int32)err;
    int32 out;

    // 目标为 0 时把修正量清零, 否则残留的积分会让车慢慢爬
    if(0 == target)
    {
        pid->out      = 0;
        pid->last_err = 0;
        return 0;
    }

    pid->out += delta;                                  // pid->out 现在是"前馈之外还需要修正多少"
    if(pid->out >  CTRL_SPEED_TRIM_MAX) { pid->out =  CTRL_SPEED_TRIM_MAX; }
    if(pid->out < -CTRL_SPEED_TRIM_MAX) { pid->out = -CTRL_SPEED_TRIM_MAX; }

    pid->last_err = err;

    // 前馈: 目标速度直接换算成占空比, 目标一变立刻到位; PI 只负责修左右轮差异与负载变化
    out = (int32)target * CTRL_SPEED_FF + pid->out;

    if(out >  CTRL_DUTY_MAX) { out =  CTRL_DUTY_MAX; }
    if(out < -CTRL_DUTY_MAX) { out = -CTRL_DUTY_MAX; }

    return (int16)out;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PID 复位
//-------------------------------------------------------------------------------------------------------------------
static void ctrl_pid_reset (void)
{
    ctrl_pid_l.kp = CTRL_SPEED_KP;
    ctrl_pid_l.ki = CTRL_SPEED_KI;
    ctrl_pid_l.last_err = 0;
    ctrl_pid_l.out      = 0;

    ctrl_pid_r.kp = CTRL_SPEED_KP;
    ctrl_pid_r.ki = CTRL_SPEED_KI;
    ctrl_pid_r.last_err = 0;
    ctrl_pid_r.out      = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停机并进故障态
//-------------------------------------------------------------------------------------------------------------------
static void ctrl_enter_fault (void)
{
    ctrl_state    = CTRL_FAULT;
    ctrl_base     = 0;
    ctrl_base_out = 0;
    ctrl_steer    = 0;
    ctrl_duty_l   = 0;
    ctrl_duty_r   = 0;
    motor_stop(CTRL_LEFT_WHEEL);
    motor_stop(CTRL_RIGHT_WHEEL);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     控制初始化
// 备注信息     只初始化电机和编码器，采样定时器由 main 里 pit_ms_init(CCU60_CH0, 10) 打开。
//              【重要】这个函数要尽可能早调用：PWM 脚在没初始化之前是浮空输入，
//              驱动板若上拉就会满速转，表现为"一上电就飞快"。
//-------------------------------------------------------------------------------------------------------------------
void control_init (void)
{
    motor_encoder_init();

    ctrl_pid_reset();

    ctrl_state     = CTRL_IDLE;
    ctrl_base_cmd  = CTRL_BASE_DEFAULT;
    ctrl_base      = 0;
    ctrl_base_out  = 0;
    ctrl_steer     = 0;
    ctrl_speed_l   = 0;
    ctrl_speed_r   = 0;
    ctrl_duty_l    = 0;
    ctrl_duty_r    = 0;
    ctrl_dev_f     = 0;
    ctrl_stall_cnt = 0;
    ctrl_rev_cnt   = 0;
    ctrl_enc_dir_l = CTRL_LEFT_ENC_DIR;
    ctrl_enc_dir_r = CTRL_RIGHT_ENC_DIR;
    ctrl_cal_tick  = 0;
    ctrl_cal_phase = 0;
    ctrl_cal_sum   = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     编码器方向自动校准（分三个 300ms 阶段在 10ms 中断里推进）
// 备注信息     阶段 0: 左轮正转，累计原始计数
//              阶段 1: 右轮正转，累计原始计数
//              阶段 2: 停车，按累计值的正负决定编码器符号
//              如果"正占空比对应负计数"，说明编码器接反，速度环会正反馈飞车，必须翻符号。
//-------------------------------------------------------------------------------------------------------------------
static void ctrl_calib_step (void)
{
    ctrl_cal_tick ++;

    switch(ctrl_cal_phase)
    {
        case 0:                                             // 左轮正转
        {
            motor_set_duty(CTRL_LEFT_WHEEL, CTRL_CAL_DUTY);
            motor_stop(CTRL_RIGHT_WHEEL);
            ctrl_cal_sum += encoder_get_delta(CTRL_LEFT_WHEEL);

            if(ctrl_cal_tick >= (CTRL_CAL_MS / ENCODER_SAMPLE_MS))
            {
                ctrl_enc_dir_l = (ctrl_cal_sum < 0) ? -1 : 1;
                ctrl_cal_sum   = 0;
                ctrl_cal_tick  = 0;
                ctrl_cal_phase = 1;
            }
        }break;

        case 1:                                             // 右轮正转
        {
            motor_stop(CTRL_LEFT_WHEEL);
            motor_set_duty(CTRL_RIGHT_WHEEL, CTRL_CAL_DUTY);
            ctrl_cal_sum += encoder_get_delta(CTRL_RIGHT_WHEEL);

            if(ctrl_cal_tick >= (CTRL_CAL_MS / ENCODER_SAMPLE_MS))
            {
                ctrl_enc_dir_r = (ctrl_cal_sum < 0) ? -1 : 1;
                ctrl_cal_sum   = 0;
                ctrl_cal_tick  = 0;
                ctrl_cal_phase = 2;
            }
        }break;

        default:                                            // 结束
        {
            motor_stop(CTRL_LEFT_WHEEL);
            motor_stop(CTRL_RIGHT_WHEEL);
            ctrl_state     = CTRL_IDLE;
            ctrl_cal_phase = 0;
            ctrl_cal_tick  = 0;
        }break;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     闭环任务（10ms 中断里调用）
// 备注信息     1. 先 encoder_update() 采样一次编码器
//              2. 校准/待机/故障时走各自分支，不参与速度环
//              3. 正反馈保护：占空比很大但实测速度反向 -> 编码器方向反，直接停机报警
//              4. 堵转保护：占空比接近饱和且转速几乎为 0 -> 停机
//-------------------------------------------------------------------------------------------------------------------
void control_task (void)
{
    int16 target_l, target_r;
    int16 abs_duty, abs_speed;

    encoder_update();                                   // 读编码器，刷新 encoder_delta

    ctrl_speed_l = (int16)(encoder_get_delta(CTRL_LEFT_WHEEL)  * ctrl_enc_dir_l);
    ctrl_speed_r = (int16)(encoder_get_delta(CTRL_RIGHT_WHEEL) * ctrl_enc_dir_r);

    if(CTRL_CALIB == ctrl_state)
    {
        ctrl_calib_step();
        return;
    }

    if(CTRL_RUN != ctrl_state)
    {
        ctrl_pid_reset();
        ctrl_duty_l    = 0;
        ctrl_duty_r    = 0;
        ctrl_base_out  = 0;
        motor_stop(CTRL_LEFT_WHEEL);
        motor_stop(CTRL_RIGHT_WHEEL);
        ctrl_stall_cnt = 0;
        ctrl_rev_cnt   = 0;
        return;
    }

    // ---- 定时停车: 发车后跑满 CTRL_RUN_TIME_MS 就自动停 ----
    if(0 < CTRL_RUN_TIME_MS)
    {
        ctrl_run_tick ++;
        if(ctrl_run_tick >= (CTRL_RUN_TIME_MS / ENCODER_SAMPLE_MS))
        {
            control_stop();
            ctrl_run_tick = 0;
            ctrl_run_done = 1;                      // 交给主循环打印, 中断里不碰串口
            return;
        }
    }

    // ---- 软启动 ----
    if(ctrl_base_out < ctrl_base)
    {
        ctrl_base_out += CTRL_RAMP;
        if(ctrl_base_out > ctrl_base) { ctrl_base_out = ctrl_base; }
    }
    else if(ctrl_base_out > ctrl_base)
    {
        ctrl_base_out -= CTRL_RAMP;
        if(ctrl_base_out < ctrl_base) { ctrl_base_out = ctrl_base; }
    }

    target_l = (int16)(ctrl_base_out + ctrl_steer);
    target_r = (int16)(ctrl_base_out - ctrl_steer);

    // 单个轮子也要受总闸限制: 差速可能把内/外轮顶到限幅之外
    if(target_l >  CTRL_SPEED_LIMIT) { target_l =  CTRL_SPEED_LIMIT; }
    if(target_l < -CTRL_SPEED_LIMIT) { target_l = -CTRL_SPEED_LIMIT; }
    if(target_r >  CTRL_SPEED_LIMIT) { target_r =  CTRL_SPEED_LIMIT; }
    if(target_r < -CTRL_SPEED_LIMIT) { target_r = -CTRL_SPEED_LIMIT; }

    ctrl_duty_l = ctrl_pid_calc(&ctrl_pid_l, target_l, ctrl_speed_l);
    ctrl_duty_r = ctrl_pid_calc(&ctrl_pid_r, target_r, ctrl_speed_r);

    motor_set_duty(CTRL_LEFT_WHEEL,  (int16)(ctrl_duty_l * CTRL_LEFT_MOTOR_SIGN));
    motor_set_duty(CTRL_RIGHT_WHEEL, (int16)(ctrl_duty_r * CTRL_RIGHT_MOTOR_SIGN));

    // ---- 正反馈保护：占空比大、速度却反向 -> 编码器方向接反 ----
    if(((ctrl_duty_l >  CTRL_REVERSE_DUTY) && (ctrl_speed_l < -CTRL_REVERSE_SPEED)) ||
       ((ctrl_duty_l < -CTRL_REVERSE_DUTY) && (ctrl_speed_l >  CTRL_REVERSE_SPEED)) ||
       ((ctrl_duty_r >  CTRL_REVERSE_DUTY) && (ctrl_speed_r < -CTRL_REVERSE_SPEED)) ||
       ((ctrl_duty_r < -CTRL_REVERSE_DUTY) && (ctrl_speed_r >  CTRL_REVERSE_SPEED)))
    {
        ctrl_rev_cnt ++;
    }
    else
    {
        ctrl_rev_cnt = 0;
    }

    if(ctrl_rev_cnt > (CTRL_REVERSE_MS / ENCODER_SAMPLE_MS))
    {
        ctrl_enter_fault();                             // 编码器方向反, 先停再说
        printf("FAULT: encoder direction reversed, run 'c' to calibrate\r\n");
        return;
    }

    // ---- 堵转保护 ----
    abs_duty  = (int16)((ctrl_duty_l > 0) ? ctrl_duty_l : -ctrl_duty_l);
    abs_speed = (int16)((ctrl_speed_l > 0) ? ctrl_speed_l : -ctrl_speed_l);

    if((abs_duty > CTRL_STALL_DUTY) && (abs_speed < CTRL_STALL_SPEED))
    {
        ctrl_stall_cnt ++;
    }
    else
    {
        ctrl_stall_cnt = 0;
    }

    if(ctrl_stall_cnt > (CTRL_STALL_MS / ENCODER_SAMPLE_MS))
    {
        ctrl_enter_fault();
        printf("FAULT: motor stalled\r\n");
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     视觉 -> 控制（主循环每帧调用）
// 备注信息     1. 丢线：目标速度 0（保护，不原地打转）
//              2. 速度规划：|归一化偏差| 越大越慢；窄道/环岛再降一档（只影响快慢，不影响方向）
//              3. 十字：强制直行（规则要求十字必须沿原方向直行）
//              4. 方向环：纯跟踪(Pure Pursuit)
//                   曲率 kappa = 2x/(x^2+Ld^2)，x = 前视点横向偏移，Ld = 前视距离
//                   差速 diff = base * kappa * B / 2
//                 px->m 的比例在分子分母相消，所以 PP_LOOKAHEAD_PX / PP_TRACK_PX 直接用像素当量；
//                 峰值差速 = PP_TRACK_PX/(2*PP_LOOKAHEAD_PX)，dev 超过前视距离后自动回落，
//                 不会出现"越偏越猛"的绕圈（这正是之前拍脑袋给 60% 差速上限的病根）。
//              5. 贴边障碍：往空的一侧让行；差速硬限幅 + 变化率限制
//-------------------------------------------------------------------------------------------------------------------
void control_vision_update (void)
{
    int16 dev;
    int16 norm;
    int16 base;
    int16 steer;
    int16 limit;
    int32 scale;
    int32 num;
    int32 den;

    if(CTRL_RUN != ctrl_state)
    {
        ctrl_base       = 0;
        ctrl_steer      = 0;
        ctrl_dev_f      = 0;
        ctrl_steer_prev = 0;
        return;
    }

    // ---- 丢线保护 ----
    if(track_lost_flag)
    {
        ctrl_base       = 0;
        ctrl_steer      = 0;
        ctrl_dev_f      = 0;
        ctrl_steer_prev = 0;
        return;
    }

    dev  = track_dev;
    norm = track_dev_norm;
    if(norm < 0) { norm = (int16)(-norm); }

    // ---- 速度规划（这里继续用归一化偏差, 只影响快慢, 不影响方向）----
    scale = 100 - (int32)CTRL_CURVE_SLOW_PCT * (int32)norm / 100;
    if(scale < CTRL_CURVE_MIN_PCT) { scale = CTRL_CURVE_MIN_PCT; }
    if(track_narrow_flag)          { scale = scale * CTRL_NARROW_PCT / 100; }
    if(track_island_flag)          { scale = scale * CTRL_ISLAND_PCT / 100; }

    // base_cmd == 0 表示全停, 不要被 CTRL_BASE_MIN 抬起来
    if(0 == ctrl_base_cmd)
    {
        ctrl_base       = 0;
        ctrl_steer      = 0;
        ctrl_dev_f      = 0;
        ctrl_steer_prev = 0;
        return;
    }

    base = (int16)((int32)ctrl_base_cmd * scale / 100);
    if(base < CTRL_BASE_MIN)    { base = CTRL_BASE_MIN; }
    if(base > CTRL_SPEED_LIMIT) { base = CTRL_SPEED_LIMIT; }   // 轮速总闸

    // ---- 十字：强制直行 ----
    if(track_cross_flag)
    {
        ctrl_base       = base;
        ctrl_steer      = 0;
        ctrl_dev_f      = 0;
        ctrl_steer_prev = 0;
        return;
    }

    // ---- 偏差低通 ----
    ctrl_dev_f = (int16)((ctrl_dev_f * (CTRL_DEV_FILTER_DIV - 1) + dev) / CTRL_DEV_FILTER_DIV);

    // ---- 纯跟踪: diff = base * dev * PP_TRACK_PX / (dev^2 + PP_LOOKAHEAD_PX^2) ----
    //   dev = PP_LOOKAHEAD_PX 时差速最大 = base * PP_TRACK_PX/(2*PP_LOOKAHEAD_PX)
    //   dev 再大时差速反而回落 → 几何上自限, 不会绕圈
    num = (int32)base * (int32)ctrl_dev_f * (int32)ctrl_trk_px;
    den = (int32)ctrl_dev_f * (int32)ctrl_dev_f + (int32)ctrl_ld_px * (int32)ctrl_ld_px;
    if(num >= 0) { steer = (int16)( ( num + den / 2) / den); }        // 对称四舍五入: 正半轴
    else         { steer = (int16)(-( -num + den / 2) / den); }       // 对称四舍五入: 负半轴（消掉小偏差死区）

    // ---- 贴边障碍：障碍在左就往右让，在右就往左让（让行量 = base 的 1/4）----
    if(track_narrow_flag && (0 != track_obstacle_side))
    {
        steer = (int16)(steer - (int16)track_obstacle_side * (base / 4));
    }

    // ---- 转向方向（CTRL_STEER_SIGN = -1 时整体反向）----
    steer = (int16)(steer * ctrl_steer_sign);

    // ---- 差速硬限幅（纯保护, 正常工况纯跟踪到不了）----
    limit = (int16)(base * CTRL_STEER_MAX_PCT / 100);
    if(steer >  limit) { steer =  limit; }
    if(steer < -limit) { steer = -limit; }

    // ---- 转向变化率限制: 视觉偶发跳变时不让差速一帧内翻向 ----
    if(0 < ctrl_slew)
    {
        int16 d = (int16)(steer - ctrl_steer_prev);
        if(d >  ctrl_slew) { steer = (int16)(ctrl_steer_prev + ctrl_slew); }
        if(d < -ctrl_slew) { steer = (int16)(ctrl_steer_prev - ctrl_slew); }
    }
    ctrl_steer_prev = steer;

    ctrl_base  = base;
    ctrl_steer = steer;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     开始闭环（发车）
//-------------------------------------------------------------------------------------------------------------------
void control_start (void)
{
    ctrl_pid_reset();
    ctrl_dev_f     = 0;
    ctrl_steer_prev = 0;
    ctrl_stall_cnt = 0;
    ctrl_rev_cnt   = 0;
    ctrl_run_tick  = 0;
    ctrl_base      = 0;
    ctrl_base_out  = 0;
    ctrl_steer     = 0;
    ctrl_state     = CTRL_RUN;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     停车（回到待机，电机输出 0）
//-------------------------------------------------------------------------------------------------------------------
void control_stop (void)
{
    ctrl_state    = CTRL_IDLE;
    ctrl_base     = 0;
    ctrl_base_out = 0;
    ctrl_steer    = 0;
    ctrl_duty_l   = 0;
    ctrl_duty_r   = 0;
    ctrl_cal_phase = 0;
    ctrl_cal_tick  = 0;
    motor_stop(CTRL_LEFT_WHEEL);
    motor_stop(CTRL_RIGHT_WHEEL);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     清故障（堵转后重新发车前调用）
//-------------------------------------------------------------------------------------------------------------------
void control_clear_fault (void)
{
    if(CTRL_FAULT == ctrl_state)
    {
        ctrl_state = CTRL_IDLE;
    }
    ctrl_stall_cnt = 0;
    ctrl_rev_cnt   = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     启动编码器方向自动校准
// 备注信息     【车必须架空】约 0.6s：左轮正转 300ms、右轮正转 300ms，自动定出编码器符号
//-------------------------------------------------------------------------------------------------------------------
void control_calibrate (void)
{
    if(CTRL_RUN == ctrl_state)
    {
        return;                                         // 运行中不允许校准
    }
    ctrl_cal_sum   = 0;
    ctrl_cal_tick  = 0;
    ctrl_cal_phase = 0;
    ctrl_state     = CTRL_CALIB;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置目标速度（编码器计数 / 20ms）
// 备注信息     可以在运行中随时改，软启动会让速度平滑过渡
//-------------------------------------------------------------------------------------------------------------------
void control_set_base_cmd (int16 base)
{
    if(base < 0)                { base = 0; }
    if(base > CTRL_SPEED_LIMIT) { base = CTRL_SPEED_LIMIT; }   // 轮速总闸
    if(base > CTRL_BASE_MAX)    { base = CTRL_BASE_MAX; }
    ctrl_base_cmd = base;
}

int16 control_get_base_cmd (void) { return ctrl_base_cmd;      }
uint8 control_get_state    (void) { return ctrl_state;         }
int16 control_get_base     (void) { return ctrl_base;          }
int16 control_get_base_out (void) { return ctrl_base_out;      }
int16 control_get_steer    (void) { return ctrl_steer;         }
int16 control_get_speed_l  (void) { return ctrl_speed_l;       }
int16 control_get_speed_r  (void) { return ctrl_speed_r;       }
int16 control_get_duty_l   (void) { return ctrl_duty_l;        }
int16 control_get_duty_r   (void) { return ctrl_duty_r;        }
int8  control_get_enc_dir_l(void) { return ctrl_enc_dir_l;     }
int8  control_get_enc_dir_r(void) { return ctrl_enc_dir_r;     }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读自动停车剩余秒数
// 返回参数     int16           -1 = 未运行或未开启定时停车；否则为剩余秒数（向上取整）
//-------------------------------------------------------------------------------------------------------------------
int16 control_get_run_left_s (void)
{
    int32 left;

    if((CTRL_RUN != ctrl_state) || (0 >= CTRL_RUN_TIME_MS))
    {
        return -1;
    }
    left = (int32)CTRL_RUN_TIME_MS - (int32)ctrl_run_tick * ENCODER_SAMPLE_MS;
    if(left < 0) { left = 0; }
    return (int16)((left + 999) / 1000);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取"定时停车完成"事件（取完自动清零）
// 返回参数     uint8           1 = 刚跑满 CTRL_RUN_TIME_MS 自动停了
// 备注信息     中断里不直接打印，避免和主循环的 printf 抢串口
//-------------------------------------------------------------------------------------------------------------------
uint8 control_take_run_done (void)
{
    uint8 event = ctrl_run_done;

    ctrl_run_done = 0;
    return event;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     翻转转向方向（运行时，不用重新编译）
// 备注信息     串口发 'u' 调用。实测左右打反时直接按一下就能验证，不必改宏重新烧录。
//-------------------------------------------------------------------------------------------------------------------
void control_toggle_steer_sign (void)
{
    ctrl_steer_sign = (int8)(-ctrl_steer_sign);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读当前转向符号
// 返回参数     int8            +1 或 -1
//-------------------------------------------------------------------------------------------------------------------
int8 control_get_steer_sign (void)
{
    return ctrl_steer_sign;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在线调纯跟踪前视距离（串口 g/h 调用，不用重新编译）
// 备注信息     越大越平滑、越小越激进；单位是"像素当量", 见 control.h 的推导说明
//-------------------------------------------------------------------------------------------------------------------
void control_set_lookahead (int16 px)
{
    if(px < 40)  { px = 40; }
    if(px > 400) { px = 400; }
    ctrl_ld_px = px;
}

int16 control_get_lookahead (void) { return ctrl_ld_px; }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在线调轮距（串口 d/f 调用）
// 备注信息     单位是"像素当量"; 越大转向越强, 峰值差速 = trk / (2*ld)
//-------------------------------------------------------------------------------------------------------------------
void control_set_track_px (int16 px)
{
    if(px < 10)  { px = 10; }
    if(px > 200) { px = 200; }
    ctrl_trk_px = px;
}

int16 control_get_track_px (void) { return ctrl_trk_px; }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在线调转向变化率（每帧最多变化多少差速计数, 0 = 不限制）
//-------------------------------------------------------------------------------------------------------------------
void control_set_slew (int16 val)
{
    if(val < 0)  { val = 0; }
    if(val > 20) { val = 20; }
    ctrl_slew = val;
}

int16 control_get_slew (void) { return ctrl_slew; }