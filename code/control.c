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
static int16  ctrl_last_dev_f = 0;                      // 上一帧滤波后的偏差(像素)
static int16  ctrl_dev_f     = 0;                       // 像素偏差低通后的值
static uint16 ctrl_stall_cnt = 0;                       // 堵转计时（单位：采样周期）
static uint16 ctrl_rev_cnt   = 0;                       // 正反馈计时（单位：采样周期）
static volatile uint8 ctrl_run_done = 0;                // 定时停车完成事件
static uint16 ctrl_run_tick  = 0;                       // 发车后计时（单位：采样周期）

static int8   ctrl_enc_dir_l = CTRL_LEFT_ENC_DIR;       // 编码器符号, 由校准改写
static int8   ctrl_enc_dir_r = CTRL_RIGHT_ENC_DIR;
static int8   ctrl_steer_sign = CTRL_STEER_SIGN;
static int16  ctrl_gain_pct  = CTRL_STEER_GAIN_PCT;      // 方向环 P, 可串口 g/h 调
static int16  ctrl_kd_pct    = CTRL_STEER_KD_PCT;        // 方向环 D, 可串口 d/f 调
static int16  ctrl_ff_pct    = CTRL_STEER_FF_PCT;        // 弯道前馈, 可串口 y/z 调
static int16  ctrl_slew      = CTRL_STEER_SLEW;          // 转向变化率限制
static int32  ctrl_steer_i   = 0;                        // 方向环积分(单位 0.01 计数)
static int16  ctrl_ki_pct    = CTRL_STEER_KI_PCT;        // 方向环 I 系数, 可串口 n/t 调           // 转向符号, 串口 'u' 可运行时翻转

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
    int32 out   = pid->out + delta;

    if(out >  CTRL_DUTY_MAX) { out =  CTRL_DUTY_MAX; }
    if(out < -CTRL_DUTY_MAX) { out = -CTRL_DUTY_MAX; }

    pid->last_err = err;
    pid->out      = out;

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
    ctrl_last_dev_f = 0;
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
//              2. 速度规划：|归一化偏差| 越大越慢；窄道/环岛再降一档
//              3. 十字：强制直行（规则要求十字必须沿原方向直行）
//              4. 方向环：**用像素偏差**，不用归一化偏差
//                 —— 低机位时近处几行左右都贴边，能测到宽度的只剩远处很窄的行，
//                    半宽估成 15~20 px，nrm = dev/半宽 会被放大三四倍, 一点偏差就打成满舵,
//                    直道也会震荡。像素偏差的物理含义确定, 不会这样放大。
//              5. 贴边障碍：往空的一侧让行；差速限幅 + 变化率限制
//-------------------------------------------------------------------------------------------------------------------
void control_vision_update (void)
{
    int16 dev;
    int16 norm;
    int16 base;
    int16 steer;
    int16 limit;
    int32 scale;

    if(CTRL_RUN != ctrl_state)
    {
        ctrl_base      = 0;
        ctrl_steer     = 0;
        ctrl_dev_f     = 0;
        ctrl_last_dev_f = 0;
        ctrl_steer_prev = 0;
        ctrl_steer_i    = 0;
        return;
    }

    // ---- 丢线保护 ----
    if(track_lost_flag)
    {
        ctrl_base      = 0;
        ctrl_steer     = 0;
        ctrl_dev_f     = 0;
        ctrl_last_dev_f = 0;
        ctrl_steer_prev = 0;
        ctrl_steer_i    = 0;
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

    // base_cmd == 0 means full stop, do not apply CTRL_BASE_MIN
    if(0 == ctrl_base_cmd)
    {
        ctrl_base       = 0;
        ctrl_steer      = 0;
        ctrl_dev_f      = 0;
        ctrl_last_dev_f = 0;
        ctrl_steer_prev = 0;
        ctrl_steer_i    = 0;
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
        ctrl_last_dev_f = 0;
        ctrl_steer_prev = 0;
        ctrl_steer_i    = 0;
        return;
    }

    // ---- 偏差低通 ----
    ctrl_dev_f = (int16)((ctrl_dev_f * (CTRL_NORM_FILTER_DIV - 1) + dev) / CTRL_NORM_FILTER_DIV);

    // ---- 方向环 PD：差速 = base × 增益% × dev / DEV_FULL_PX ----
    //   dev = CTRL_DEV_FULL_PX 像素时, 差速 = base × CTRL_STEER_GAIN_PCT%
    steer = (int16)((int32)base * (int32)ctrl_gain_pct * (int32)ctrl_dev_f
                    / (100 * CTRL_DEV_FULL_PX));
    steer = (int16)(steer + (int32)base * (int32)ctrl_kd_pct * (int32)(ctrl_dev_f - ctrl_last_dev_f)
                            / (100 * CTRL_DEV_FULL_PX));
    ctrl_last_dev_f = ctrl_dev_f;

    // ---- 方向环 I: 消除稳态偏差（车稳定地偏在一边）----
    //   单位 0.001 计数: 满偏差时每帧加 base*KI/DEV_FULL/1000 ≈ 0.012 计数,
    //   约 2.5 秒才攒出 1 个计数, 不会像之前那样 0.7 秒就打满限幅
    ctrl_steer_i += (int32)base * (int32)ctrl_ki_pct * (int32)ctrl_dev_f / (int32)CTRL_DEV_FULL_PX;
    {
        int32 i_max = (int32)base * CTRL_STEER_I_MAX_PCT * 10;  // 0.001 计数单位
        if(ctrl_steer_i >  i_max) { ctrl_steer_i =  i_max; }
        if(ctrl_steer_i < -i_max) { ctrl_steer_i = -i_max; }
    }
    steer = (int16)(steer + ctrl_steer_i / 1000);

    // ---- 大偏差补偿: 离中线太远时多给一点, 加快收回; 偏差一小就自动消失 ----
    if(ctrl_dev_f >  CTRL_STEER_BOOST_DEV) { steer = (int16)(steer + base * CTRL_STEER_BOOST_PCT / 100); }
    if(ctrl_dev_f < -CTRL_STEER_BOOST_DEV) { steer = (int16)(steer - base * CTRL_STEER_BOOST_PCT / 100); }

    // ---- 弯道前馈: 远端相对近端的横向变化 -> 提前给一点转向 ----
    //   trend < 0 表示前方赛道往左拐, 于是提前往左打
    steer = (int16)(steer + (int32)base * (int32)ctrl_ff_pct * (int32)track_trend
                             / (100 * CTRL_FF_TREND_PX));

    // ---- 贴边障碍：障碍在左就往右让，在右就往左让（让行量 = base 的 1/4）----
    if(track_narrow_flag && (0 != track_obstacle_side))
    {
        steer = (int16)(steer - (int16)track_obstacle_side * (base / 4));
    }

    // ---- 转向方向（CTRL_STEER_SIGN = -1 时整体反向）----
    steer = (int16)(steer * ctrl_steer_sign);

    // ---- 差速限幅 ----
    limit = (int16)(base * CTRL_STEER_MAX_PCT / 100);
    if(steer >  limit) { steer =  limit; }
    if(steer < -limit) { steer = -limit; }

    // ---- 转向变化率限制: 出弯时偏差会突然反向, 不让 steer 一帧内翻向 ----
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
    ctrl_last_dev_f = 0;
    ctrl_dev_f     = 0;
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
// 函数简介     设置目标速度（编码器计数 / 10ms）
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
// 函数简介     在线调方向环增益（串口 g/h 调用，不用重新编译）
//-------------------------------------------------------------------------------------------------------------------
void control_set_gain (int16 pct)
{
    if(pct < 0)   { pct = 0; }
    if(pct > 300) { pct = 300; }
    ctrl_gain_pct = pct;
}

int16 control_get_gain (void) { return ctrl_gain_pct; }

void control_set_kd (int16 pct)
{
    if(pct < 0)   { pct = 0; }
    if(pct > 100) { pct = 100; }
    ctrl_kd_pct = pct;
}

int16 control_get_kd (void) { return ctrl_kd_pct; }

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在线调弯道前馈（串口 y/z 调用）
//-------------------------------------------------------------------------------------------------------------------
void control_set_ff (int16 pct)
{
    if(pct < 0)   { pct = 0; }
    if(pct > 100) { pct = 100; }
    ctrl_ff_pct = pct;
}

int16 control_get_ff (void) { return ctrl_ff_pct; }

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

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在线调方向环 I 系数（串口 n/t 调用）
//-------------------------------------------------------------------------------------------------------------------
void control_set_ki (int16 pct)
{
    if(pct < 0)  { pct = 0; }
    if(pct > 20) { pct = 20; }
    ctrl_ki_pct = pct;
}

int16 control_get_ki (void) { return ctrl_ki_pct; }