/*********************************************************************************************************************
* 文件名称          motor_encoder
* 公司名称          成都逐飞科技有限公司(TC264 主板 V2.6 用户工程)
* 功能说明          有刷电机驱动 + 增量式编码器测速
*
* 电机驱动逻辑(TB6612 / DRV8871 一类"PWM + 双方向脚"的驱动芯片通用)
*   IN1  IN2  PWM        电机状态
*    1    0   占空比      正转, 占空比越大越快
*    0    1   占空比      反转
*    1    1   x           刹车(绕组短接), 本文件由 motor_brake() 产生
*    0    0   0           自由滑行(关断), 本文件由 motor_stop() 产生
*
* 编码器测速逻辑
*   编码器2 接 GPT2 T5 (P10_3 计数 / P10_1 方向), 编码器4 接 GPT2 T6 (P20_3 计数 / P20_0 方向);
*   GPT2 的 T5/T6 只支持"计数+方向"模式, 每个计数脉冲(上升沿)计 1 个数, 即 1 倍频。
*   每 ENCODER_SAMPLE_MS 毫秒在 PIT 中断里读一次计数寄存器并求差, 差值即该周期的脉冲数。
********************************************************************************************************************/

#include "code/motor_encoder.h"

// 电机与编码器的对应关系集中在这里, 换电机/换编码器只需要改这两个表
static const pwm_channel_enum   motor_pwm_pin[MOTOR_NUM] = {MOTOR1_PWM_PIN,  MOTOR2_PWM_PIN};
static const gpio_pin_enum      motor_in1_pin[MOTOR_NUM] = {MOTOR1_IN1_PIN,  MOTOR2_IN1_PIN};
static const gpio_pin_enum      motor_in2_pin[MOTOR_NUM] = {MOTOR1_IN2_PIN,  MOTOR2_IN2_PIN};

static const encoder_index_enum motor_encoder_tim[MOTOR_NUM] = {ENCODER4_TIM, ENCODER2_TIM};
static const int8               motor_encoder_dir[MOTOR_NUM] = {MOTOR1_ENCODER_DIR, MOTOR2_ENCODER_DIR};

// 编码器数据: last 为上一次采样值, delta 为一个采样周期的脉冲数, total 为累计脉冲数
static int16 encoder_last_count[MOTOR_NUM] = {0, 0};
static int16 encoder_delta     [MOTOR_NUM] = {0, 0};
static int32 encoder_total     [MOTOR_NUM] = {0, 0};

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     有刷电机初始化
// 返回参数     void
// 使用示例     motor_init();
// 备注信息     先把方向脚拉低(PWM=0), 再启动 PWM, 避免上电瞬间电机抖动
//-------------------------------------------------------------------------------------------------------------------
void motor_init (void)
{
    uint8 i;

    for(i = 0; i < MOTOR_NUM; i ++)
    {
        gpio_init(motor_in1_pin[i], GPO, GPIO_LOW, GPO_PUSH_PULL);
        gpio_init(motor_in2_pin[i], GPO, GPIO_LOW, GPO_PUSH_PULL);
        pwm_init (motor_pwm_pin[i], MOTOR_PWM_FREQ, 0);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置电机输出
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 参数说明     duty            带符号占空比, 范围 -MOTOR_DUTY_MAX ~ +MOTOR_DUTY_MAX
//                              正数正转, 负数反转, 0 为自由滑行
// 返回参数     void
// 使用示例     motor_set_duty(MOTOR_1, 3000);      // 有刷电机1 正转 30% 占空比
//              motor_set_duty(MOTOR_2, -3000);     // 有刷电机2 反转 30% 占空比
// 备注信息     占空比满量程为 PWM_DUTY_MAX(10000), 即 3000 表示 30%
//-------------------------------------------------------------------------------------------------------------------
void motor_set_duty (motor_index_enum motor_n, int16 duty)
{
    uint16 pwm_duty;

    if(motor_n >= MOTOR_NUM)
    {
        return;                                         // 参数越界, 直接返回
    }

    if(duty > (int16)MOTOR_DUTY_MAX)
    {
        duty = (int16)MOTOR_DUTY_MAX;                   // 限幅, 先限幅再取绝对值, 防止 -32768 取反溢出
    }
    if(duty < -(int16)MOTOR_DUTY_MAX)
    {
        duty = -(int16)MOTOR_DUTY_MAX;
    }

    if(0 == duty)
    {
        gpio_low(motor_in1_pin[motor_n]);               // 两脚同为低电平 -> 自由滑行
        gpio_low(motor_in2_pin[motor_n]);
        pwm_set_duty(motor_pwm_pin[motor_n], 0);
        return;
    }

    if(duty > 0)
    {
        gpio_high(motor_in1_pin[motor_n]);              // IN1=1 IN2=0 -> 正转
        gpio_low (motor_in2_pin[motor_n]);
        pwm_duty = (uint16)duty;
    }
    else
    {
        gpio_low (motor_in1_pin[motor_n]);              // IN1=0 IN2=1 -> 反转
        gpio_high(motor_in2_pin[motor_n]);
        pwm_duty = (uint16)(-duty);
    }

    if(pwm_duty < MOTOR_DEAD_ZONE)
    {
        pwm_duty = MOTOR_DEAD_ZONE;                     // 死区补偿: 小占空比带不动电机, 抬高到能转的最小值
    }

    pwm_set_duty(motor_pwm_pin[motor_n], pwm_duty);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机自由滑行(关断输出)
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     void
// 使用示例     motor_stop(MOTOR_1);
// 备注信息     两方向脚都为低电平, 电机靠惯性滑行, 不会产生制动电流
//-------------------------------------------------------------------------------------------------------------------
void motor_stop (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return;
    }

    gpio_low(motor_in1_pin[motor_n]);
    gpio_low(motor_in2_pin[motor_n]);
    pwm_set_duty(motor_pwm_pin[motor_n], 0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机刹车(绕组短接)
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     void
// 使用示例     motor_brake(MOTOR_1);
// 备注信息     两方向脚同时为高电平, 电机两端被短接, 会产生制动力, 长时间使用注意驱动芯片温度
//-------------------------------------------------------------------------------------------------------------------
void motor_brake (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return;
    }

    pwm_set_duty(motor_pwm_pin[motor_n], 0);
    gpio_high(motor_in1_pin[motor_n]);
    gpio_high(motor_in2_pin[motor_n]);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     编码器初始化
// 返回参数     void
// 使用示例     encoder_init();
// 备注信息     编码器4(T6/P20_3/P20_0) 与 编码器2(T5/P10_3/P10_1) 使用方向计数模式, 只能 1 倍频
//-------------------------------------------------------------------------------------------------------------------
void encoder_init (void)
{
    uint8 i;

    encoder_dir_init(ENCODER4_TIM, ENCODER4_CH1_PIN, ENCODER4_CH2_PIN);     // 编码器4 <-> 有刷电机1
    encoder_dir_init(ENCODER2_TIM, ENCODER2_CH1_PIN, ENCODER2_CH2_PIN);     // 编码器2 <-> 有刷电机2

    for(i = 0; i < MOTOR_NUM; i ++)
    {
        encoder_last_count[i] = encoder_get_count(motor_encoder_tim[i]);    // 记录初值, 避免第一次采样出现大跳变
        encoder_delta     [i] = 0;
        encoder_total     [i] = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     编码器采样(在固定周期中断里调用)
// 返回参数     void
// 使用示例     encoder_update();       // 放在 ENCODER_SAMPLE_MS 周期的 PIT 中断里
// 备注信息     1. 必须在与 ENCODER_SAMPLE_MS 相同的周期中断里调用, 速度换算才成立
//              2. 计数寄存器是 int16, 溢出回绕由 16 位补码相减自动处理, 不需要手动判断
//              3. 本函数只做整数运算, 可以放心放在中断里
//-------------------------------------------------------------------------------------------------------------------
void encoder_update (void)
{
    uint8 i;
    int16 now_count;
    int16 diff_count;

    for(i = 0; i < MOTOR_NUM; i ++)
    {
        now_count  = encoder_get_count(motor_encoder_tim[i]);
        diff_count = (int16)(now_count - encoder_last_count[i]);

        encoder_last_count[i] = now_count;
        encoder_delta     [i] = (int16)(diff_count * motor_encoder_dir[i]);
        encoder_total     [i] += encoder_delta[i];
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取最近一个采样周期的脉冲数
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     int16           带符号脉冲数, 正负号代表转向
// 使用示例     int16 cnt = encoder_get_delta(MOTOR_1);
// 备注信息     该值在 encoder_update() 里刷新, 一个周期刷新一次
//-------------------------------------------------------------------------------------------------------------------
int16 encoder_get_delta (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return 0;
    }

    return encoder_delta[motor_n];
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取累计脉冲数
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     int32           上电以来(或清零以来)的累计脉冲数, 可用于计算里程
// 使用示例     int32 total = encoder_get_total(MOTOR_1);
//-------------------------------------------------------------------------------------------------------------------
int32 encoder_get_total (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return 0;
    }

    return encoder_total[motor_n];
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     累计脉冲清零
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     void
// 使用示例     encoder_clear_total(MOTOR_1);
//-------------------------------------------------------------------------------------------------------------------
void encoder_clear_total (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return;
    }

    encoder_total[motor_n] = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取转速, 单位: 脉冲数/秒
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     float           带符号脉冲频率
// 使用示例     float pps = encoder_get_speed_pulse(MOTOR_1);
//-------------------------------------------------------------------------------------------------------------------
float encoder_get_speed_pulse (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return 0.0f;
    }

    return (float)encoder_delta[motor_n] * 1000.0f / (float)ENCODER_SAMPLE_MS;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取电机轴转速, 单位: r/min
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     float           电机轴转速, 正负号代表转向
// 使用示例     float rpm = encoder_get_speed_rpm(MOTOR_1);
// 备注信息     rpm = 脉冲频率 / (线数 * 倍频) * 60
//-------------------------------------------------------------------------------------------------------------------
float encoder_get_speed_rpm (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return 0.0f;
    }

    return encoder_get_speed_pulse(motor_n) / ((float)ENCODER_LINES * (float)ENCODER_COUNT_MULT) * 60.0f;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读取车体线速度, 单位: m/s
// 参数说明     motor_n         电机编号 MOTOR_1 / MOTOR_2
// 返回参数     float           车轮线速度
// 使用示例     float v = encoder_get_speed_mps(MOTOR_1);
// 备注信息     v = 电机轴转速 / 减速比 * 轮周长 / 60, 轮周长 = π * 轮径
//-------------------------------------------------------------------------------------------------------------------
float encoder_get_speed_mps (motor_index_enum motor_n)
{
    if(motor_n >= MOTOR_NUM)
    {
        return 0.0f;
    }

    return encoder_get_speed_rpm(motor_n) / MOTOR_GEAR_RATIO * 3.1415926f * (WHEEL_DIAMETER_MM / 1000.0f) / 60.0f;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     电机 + 编码器 一次性初始化
// 返回参数     void
// 使用示例     motor_encoder_init();
// 备注信息     等价于 motor_init() + encoder_init(); 采样中断需要在调用之后再开启
//-------------------------------------------------------------------------------------------------------------------
void motor_encoder_init (void)
{
    motor_init  ();
    encoder_init();
}
