/*********************************************************************************************************************
* 文件名称          control
* 功能说明          闭合控制：视觉偏差 -> 差速环（方向） + 编码器反馈 -> 速度环（PI） -> 电机占空比
* 硬件平台          TC264D 逐飞主板 V2.6 + 双驱（无舵机，靠左右轮差速转向，符合二轮面试规则）
*
* 控制结构
*   ┌──────────┐   base/steer   ┌──────────┐   duty   ┌────────┐
*   │ 视觉 track │ ────────────> │ 速度环 PI │ ───────> │ 有刷电机 │
*   └──────────┘                └──────────┘          └────────┘
*          ↑                         ↑ 编码器反馈(20ms)      │
*          └───────── 速度规划 <──────┴──────────────────────┘
*
*   方向：纯跟踪 —— 曲率 kappa = 2x/(x^2+Ld^2)，差速 = base*kappa*B/2，左轮 = base+steer，右轮 = base-steer
*   速度：每个轮子一个增量式 PI，输出直接是占空比（-10000~10000）
*   规划：|归一化偏差| 越大越慢；窄道/环岛再降一档
*   软启动：实际基础速度按 CTRL_RAMP 逐步逼近目标
*   保护：丢线 -> 目标 0；堵转 / 编码器方向反(正反馈) -> 停机并进故障态
*   校准：control_calibrate() 自动测出每个轮子的编码器符号（串口 'c' 触发，车要架空）
********************************************************************************************************************/

#ifndef _control_h_
#define _control_h_

#include "zf_common_headfile.h"
#include "code/motor_encoder.h"
#include "code/track.h"

//====================================================1. 车轮对应关系==================================================
// 板子上：有刷1(P21_x) 配 编码器4，有刷2(P02_x) 配 编码器2
// 默认 有刷1 = 左轮、有刷2 = 右轮；装反了就把下面两行对调
#define CTRL_LEFT_WHEEL         (MOTOR_1)
#define CTRL_RIGHT_WHEEL        (MOTOR_2)

// 编码器符号默认由 control_calibrate() 在运行时测出来；也可以在这里固定死
#define CTRL_LEFT_ENC_DIR       (-1)                    // 左轮编码器符号（实测左轮反相, 已固化为 -1）
#define CTRL_RIGHT_ENC_DIR      (+1)                    // 右轮编码器符号

// 如果某个轮子正占空比却反转，先确认是电机线接反还是编码器接反：
//   编码器反 -> 用 control_calibrate() 或改上面的 *_ENC_DIR
//   电机线反 -> 改下面的 *_MOTOR_SIGN 为 -1（或者把电机两根线对调）
#define CTRL_LEFT_MOTOR_SIGN    (+1)
#define CTRL_RIGHT_MOTOR_SIGN   (+1)

//====================================================★ 最常改的参数 ==================================================
// 轮速总闸: 不管上层怎么给, 目标轮速都不会超过 CTRL_SPEED_FULL 的 CTRL_SPEED_LIMIT_PCT %
//   20  = 最高 20%（默认，先低速调车）
//   100 = 不限（等于关掉这个闸）
//   0   = 直接停住（调试/保护用）
// 单位: 编码器计数/10ms。512 线、轮径 65mm、减速比 1 时: 10 计数/10ms ≈ 0.40 m/s, 60 ≈ 2.4 m/s
#define CTRL_SPEED_FULL         (120)                   // 100% 对应的轮速（20ms 计数值, 实测满占空比大约这么多）
#define CTRL_SPEED_LIMIT_PCT    (20)                    // ★ 轮速上限百分比, 改这个数就行
#define CTRL_SPEED_LIMIT        ((int16)((int32)CTRL_SPEED_FULL * CTRL_SPEED_LIMIT_PCT / 100))
//====================================================2. 参数==========================================================
#define CTRL_SPEED_KP           (9)                     // 速度环 P（20ms 采样, 误差翻倍, 增益减半）
#define CTRL_SPEED_KI           (4)                     // 速度环 I（20ms 采样）
// 占空比前馈: 占空比 = 目标速度 × CTRL_SPEED_FF + PI 修正量
// 没有前馈时，占空比只能从 0 一点点积分上去，目标一变就要 0.5~1s 才追上 —— 这就是转向"迟滞"的主因。
// 实测: base=15 时占空比约 2400~2700，所以 1 个计数约 160 占空比
#define CTRL_SPEED_FF           (160)                   // 前馈系数: 占空比/计数（0 = 关掉前馈）
#define CTRL_SPEED_TRIM_MAX     (4000)                  // PI 修正量限幅, 防积分饱和
#define CTRL_DUTY_MAX           (PWM_DUTY_MAX)          // 占空比满量程 10000

// 转向方向: 实测左右打反了就把这里改成 -1（等价于把左右轮对调）
#define CTRL_STEER_SIGN         (+1)

//-------------------------------------------------------------------------------------------------------------------
// 方向环: 纯跟踪(Pure Pursuit) + 差速运动学
//   前视点(赛道中线在 TRACK_LOOKAHEAD_ROW 行处)相对车体的横向偏移 x, 纵向距离 Ld:
//     曲率  kappa = 2*x / (x^2 + Ld^2)
//     差速  diff  = base * kappa * B / 2 = base * dev * PP_TRACK_PX / (dev^2 + PP_LOOKAHEAD_PX^2)
//   两个常量都用"像素当量"表达(px->m 的比例在分子分母里相消), 所以不需要标定相机
//   峰值差速 = PP_TRACK_PX / (2 * PP_LOOKAHEAD_PX); dev 超过前视距离后差速反而回落, 天然不发散
//-------------------------------------------------------------------------------------------------------------------
#define PP_LOOKAHEAD_PX         (160)                   // 前视距离(px当量): 大=平滑, 小=激进（串口 g/h 每次 ±10）
#define PP_TRACK_PX             (65)                    // 轮距(px当量): 大=转向强（串口 d/f 每次 ±2）

#define CTRL_DEV_FILTER_DIV     (1)                     // 偏差一阶低通: 1=不滤波（为了少滞后，默认不滤）
#define CTRL_STEER_SLEW         (2)                     // 转向变化率限制(计数/帧, 0=不限)（串口 a/q）
#define CTRL_STEER_MAX_PCT      (30)                    // 差速硬上限(%): 纯保护, 纯跟踪峰值约 19% 到不了

#define CTRL_BASE_DEFAULT       (14)                    // 默认目标速度（计数/20ms）: 14 ≈ 0.28 m/s（实测 20 以上会画龙）
#define CTRL_BASE_MIN           (10)                    // 规划后的最低速度（计数/20ms）
#define CTRL_BASE_MAX           (120)                   // 目标速度上限（计数/20ms, 兜底用, 真正生效的是总闸）
#define CTRL_RAMP               (2)                     // 软启动：每 20ms 基础速度变化多少
#define CTRL_CURVE_SLOW_PCT     (50)                    // 满偏时相对直道降速 50%
#define CTRL_CURVE_MIN_PCT      (70)                    // 降速下限（低速时别削太狠, 否则没速度转向）
#define CTRL_NARROW_PCT         (70)                    // 窄道/贴边障碍：再乘 70%
#define CTRL_ISLAND_PCT         (70)                    // 环岛：再乘 70%

#define CTRL_STALL_DUTY         (9500)                  // 堵转判据：占空比接近饱和
#define CTRL_STALL_SPEED        (6)                     // 堵转判据：转速几乎为 0（计数/20ms）
#define CTRL_STALL_MS           (400)                   // 持续这么久判堵转

#define CTRL_REVERSE_DUTY       (8500)                  // 正反馈判据：占空比很大
#define CTRL_REVERSE_SPEED      (6)                     // 正反馈判据：实测速度反向超过这个值（计数/20ms）
#define CTRL_REVERSE_MS         (300)                   // 持续这么久判编码器方向反

#define CTRL_CAL_DUTY           (2000)                  // 校准时的占空比（车必须架空）
#define CTRL_CAL_MS             (300)                   // 每个轮子校准时间

#define CTRL_RUN_TIME_MS        (0)                     // 发车后自动停车时间(ms), 0 = 关闭（默认关闭）
#define CTRL_KEY_START_EN       (1)                     // 1 = 允许长按 S1 发车；0 = 只能用串口 'r'

//====================================================3. 状态==========================================================
typedef enum
{
    CTRL_IDLE = 0,                                      // 待机，电机输出 0（上电默认）
    CTRL_RUN,                                           // 闭环运行
    CTRL_FAULT,                                         // 故障停机（堵转 / 编码器方向反）
    CTRL_CALIB,                                         // 方向校准中（车要架空）
}control_state_enum;

//====================================================4. 接口==========================================================
void  control_init        (void);                       // 电机 + 编码器初始化（务必最早调用）
void  control_task        (void);                       // 10ms 中断里调用：编码器采样 + 速度环 + 输出
void  control_vision_update(void);                      // 主循环每帧调用：速度规划 + 方向环

void  control_start       (void);                       // 开始闭环（发车）
void  control_stop        (void);                       // 停车（待机）
void  control_clear_fault (void);                       // 清故障
void  control_toggle_steer_sign(void);                  // 运行时翻转转向方向（串口 'u'）
int8  control_get_steer_sign(void);                     // 当前转向符号 +1/-1
void  control_set_lookahead(int16 px);                  // 在线改纯跟踪前视距离(px当量)（串口 g/h）
int16 control_get_lookahead(void);
void  control_set_track_px (int16 px);                  // 在线改轮距(px当量)（串口 d/f）
int16 control_get_track_px (void);
void  control_set_slew    (int16 val);                  // 在线改转向变化率(计数/帧)
int16 control_get_slew    (void);
void  control_calibrate   (void);                       // 编码器方向自动校准（车必须架空！约 0.6s）

void  control_set_base_cmd(int16 base);                 // 设置目标速度（计数/20ms，0~400）
int16 control_get_base_cmd(void);

uint8 control_get_state   (void);
int16 control_get_base    (void);                       // 规划后的目标基础速度
int16 control_get_base_out(void);                       // 软启动后的实际基础速度
int16 control_get_steer   (void);                       // 当前差速量
int16 control_get_speed_l (void);                       // 左轮实际速度（已按校准符号修正）
int16 control_get_speed_r (void);
int16 control_get_duty_l  (void);                       // 左轮实际输出占空比
int16 control_get_duty_r  (void);
int8  control_get_enc_dir_l(void);                      // 校准出来的左轮编码器符号
int8  control_get_enc_dir_r(void);
int16 control_get_run_left_s(void);

uint8 control_take_run_done(void);                       // 1 = 刚跑满定时时间自动停车（主循环取）                       // seconds left before auto stop, -1 = not running / disabled

#endif
