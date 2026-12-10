/*********************************************************************************************************************
* 文件名称          motor_encoder
* 公司名称          成都逐飞科技有限公司(TC264 主板 V2.6 用户工程)
* 功能说明          有刷电机驱动 + 增量式编码器测速
* 硬件平台          TC264D 逐飞主板 V2.6
*
* 硬件对应关系(已按实物接线固定, 修改接线只需改本节宏)
*   有刷电机1 : PWM=P21_3  AIN1=P21_4  AIN2=P21_2      <-> 编码器4 : 计数=P20_3  方向=P20_0  (GPT2 T6)
*   有刷电机2 : PWM=P02_5  BIN1=P02_6  BIN2=P02_4      <-> 编码器2 : 计数=P10_3  方向=P10_1  (GPT2 T5)
*
* 说明
*   1. 本文件只调用 zf_driver_pwm / zf_driver_gpio / zf_driver_encoder, 不改动开源库。
*   2. 编码器2/编码器4 使用的是 GPT2 的 T5/T6, 硬件上只支持"计数+方向"模式(1 倍频),
*      不支持 T2/T3/T4 上的 4 倍频正交计数, 因此初始化必须用 encoder_dir_init()。
*   3. 速度值在 PIT 周期中断里刷新, 主循环只做读取, 不要在中断里做浮点运算和打印。
********************************************************************************************************************/

#ifndef _motor_encoder_h_
#define _motor_encoder_h_

#include "zf_common_headfile.h"

//====================================================1. 电机引脚======================================================
// 有刷电机1  方向由 AIN1/AIN2 决定, 转速由 PWM 决定
#define MOTOR1_PWM_PIN          (ATOM0_CH1_P21_3)       // PWM  P21_3
#define MOTOR1_IN1_PIN          (P21_4)                 // AIN1 P21_4
#define MOTOR1_IN2_PIN          (P21_2)                 // AIN2 P21_2

// 有刷电机2
#define MOTOR2_PWM_PIN          (ATOM0_CH5_P02_5)       // PWM  P02_5
#define MOTOR2_IN1_PIN          (P02_6)                 // BIN1 P02_6
#define MOTOR2_IN2_PIN          (P02_4)                 // BIN2 P02_4

//====================================================2. 编码器引脚====================================================
// 编码器4, 与有刷电机1 同轴
#define ENCODER4_TIM            (TIM6_ENCODER)                  // GPT2 T6
#define ENCODER4_CH1_PIN        (TIM6_ENCODER_CH1_P20_3)        // 计数(脉冲) P20_3
#define ENCODER4_CH2_PIN        (TIM6_ENCODER_CH2_P20_0)        // 方向       P20_0

// 编码器2, 与有刷电机2 同轴
#define ENCODER2_TIM            (TIM5_ENCODER)                  // GPT2 T5
#define ENCODER2_CH1_PIN        (TIM5_ENCODER_CH1_P10_3)        // 计数(脉冲) P10_3
#define ENCODER2_CH2_PIN        (TIM5_ENCODER_CH2_P10_1)        // 方向       P10_1

//====================================================3. 参数配置======================================================
#define MOTOR_PWM_FREQ          (17000)                 // 电机 PWM 频率, 单位 Hz, 有刷电机常用 15k~20kHz
#define MOTOR_DUTY_MAX          (PWM_DUTY_MAX)          // 占空比满量程, 即 zf_driver_pwm.h 里的 10000
#define MOTOR_DEAD_ZONE         (0)                     // 死区, 占空比小于该值时抬到该值; 电机不动时再加大(300~600)

#define ENCODER_LINES           (512)                   // 编码器线数(电机轴转一圈输出的脉冲数), 按实物修改
#define ENCODER_COUNT_MULT      (1)                     // 倍频系数: T5/T6 只有 1 倍频, 不要改成 4
#define ENCODER_SAMPLE_MS       (20)                    // 速度采样周期(ms), 必须与 PIT 一致; 20ms 时计数值翻倍, 转向分辨率更细
#define MOTOR1_ENCODER_DIR      (1)                     // 编码器4 计数方向: 1 正常, -1 取反
#define MOTOR2_ENCODER_DIR      (1)                     // 编码器2 计数方向: 1 正常, -1 取反

#define MOTOR_GEAR_RATIO        (1.0f)                  // 减速比(电机轴转 GEAR_RATIO 圈 = 车轴转 1 圈)
#define WHEEL_DIAMETER_MM       (65.0f)                 // 车轮直径, 单位 mm
//====================================================3. 参数配置======================================================

typedef enum
{
    MOTOR_1 = 0,                                        // 有刷电机1, 对应编码器4
    MOTOR_2,                                            // 有刷电机2, 对应编码器2
    MOTOR_NUM,
}motor_index_enum;

//====================================================电机 基础函数====================================================
void  motor_init      (void);
void  motor_set_duty  (motor_index_enum motor_n, int16 duty);
void  motor_stop      (motor_index_enum motor_n);
void  motor_brake     (motor_index_enum motor_n);

//====================================================编码器 基础函数==================================================
void  encoder_init          (void);
void  encoder_update        (void);
int16 encoder_get_delta     (motor_index_enum motor_n);
int32 encoder_get_total     (motor_index_enum motor_n);
void  encoder_clear_total   (motor_index_enum motor_n);
float encoder_get_speed_pulse (motor_index_enum motor_n);
float encoder_get_speed_rpm   (motor_index_enum motor_n);
float encoder_get_speed_mps   (motor_index_enum motor_n);

//====================================================综合初始化======================================================
void  motor_encoder_init    (void);

#endif
