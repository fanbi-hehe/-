/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "isr.h"
#include "code/track.h"
#include "code/track_view.h"
#include "code/control.h"
#pragma section all "cpu0_dsram"
// 将本语句与#pragma section all restore语句之间的全局变量都放在CPU0的RAM中

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************
// 本例程演示: 总钻风 MT9V03X 采集 -> 赛道识别(track) -> 闭合控制(control) -> IPS200 显示
//   摄像头: 数据 P00_0~P00_7, PCLK P02_1, VSYNC P02_0, 配置脚 P02_3/P02_2
//   屏幕  : SPI2  SCLK P15_3  MOSI P15_5  CS P15_2  DC P15_0  RST P15_1  BL P15_4（竖屏 240x320）
//   电机  : 有刷1 PWM P21_3 / IN1 P21_4 / IN2 P21_2，有刷2 PWM P02_5 / IN1 P02_6 / IN2 P02_4
//   编码器: 编码器4 P20_3/P20_0(配电机1)，编码器2 P10_3/P10_1(配电机2)
//
// 上电行为: 先初始化电机(PWM=0)，然后才是屏幕/摄像头；默认待机，电机不动
//
// 按键（短按 = 切显示模式，长按 ≥1s = 动作）
//   短按 S1~S4 : 模式 0/1/2/3（灰度 / 二值 / 扫线 / 参数）
//   长按 S1    : 发车（进入闭环）
//   长按 S2    : 停车
//   长按 S3    : 目标速度 +10
//   长按 S4    : 目标速度 -10
//
// 调试串口(115200)
//   'c' 编码器方向校准（车必须架空）  'b' 打印速度  'p' 完整状态
//   'r' 发车  's' 停车  'w'/'x' 目标速度 ±10  '+'/'-' ±1
//   '0'~'3' 切显示模式  'm' 循环
//
// 控制结构: 视觉偏差 -> 差速环(PD) -> 左右轮目标速度 -> 速度环(PI, 20ms) -> 占空比
//          详见 code/control.h。规则不允许舵机，这里是纯差速转向。


static uint32 vision_frame      = 0;                                // 已处理帧数
static uint32 vision_fps        = 0;                                // 实时帧率
static uint32 vision_frame_acc  = 0;                                // 半秒内累计帧数
static uint32 vision_last_tick  = 0;                                // 上次统计帧率的时刻(ms)
static uint8  control_last_state = 0xFF;                            // 上一帧的控制状态(用于提示校准完成)

int core0_main(void)
{
    uint8 ch;
    uint8 key_event;
    uint8 key_long;

    clock_init();                   // 获取时钟频率<务必保留>
    debug_init();                   // 初始化默认调试串口

    // 此处编写用户代码 例如外设初始化代码等
    control_init();                                             // 【最先】电机 PWM 拉低、方向脚拉低，防止上电乱转
    control_set_base_cmd(CTRL_BASE_DEFAULT);

    track_view_init();                                          // 屏幕初始化(竖屏 240x320) + 欢迎页

    track_view_message(180, "camera init...");
    while(mt9v03x_init())                                       // 返回 0 成功, 失败会重试
    {
        track_view_message(180, "camera init fail, retry");
        system_delay_ms(500);
    }
    track_clear();                                              // 清掉上一帧残留
    // 此处编写用户代码 例如外设初始化代码等

    key_init(1);                                                // 按键 1ms 扫描（扫描函数在 CCU60_CH1 中断里）
    pit_ms_init(CCU60_CH0, ENCODER_SAMPLE_MS);                  // 20ms: 编码器采样 + 速度环
    pit_ms_init(CCU60_CH1, 1);                                  // 1ms : 系统节拍 + 按键

    cpu_wait_event_ready();         // 等待所有核心初始化完毕
    ips200_full(RGB565_BLACK);                                  // 清掉欢迎页
    vision_last_tick = system_tick_ms;

    printf("\r\nready: IDLE, base=%d\r\n", (int)control_get_base_cmd());
    printf("uart: c=calib r=run s=stop w/x=base g/h=dev d/f=trend t/y=ff a/q=slew n=filter Z=log\r\n");

    while (TRUE)
    {
        // 此处编写需要循环执行的代码
        // ---- 校准完成提示 ----
        if(control_get_state() != control_last_state)
        {
            if(CTRL_CALIB == control_last_state)
            {
                printf("calib done: dirL=%d dirR=%d\r\n",
                       (int)control_get_enc_dir_l(), (int)control_get_enc_dir_r(), (int)control_get_steer_sign());
            }
            control_last_state = control_get_state();
        }

        if(control_take_run_done())
        {
            printf("run finished (%d ms), stopped\r\n", (int)CTRL_RUN_TIME_MS);
        }

        {
            uint8 fault_event = control_take_fault_event();
            if(CTRL_FAULT_NONE != fault_event)
            {
                const char *reason = "unknown";
                if(CTRL_FAULT_VISION_TIMEOUT == fault_event) { reason = "vision timeout"; }
                else if(CTRL_FAULT_STALL_LEFT == fault_event) { reason = "left stall"; }
                else if(CTRL_FAULT_STALL_RIGHT == fault_event) { reason = "right stall"; }
                else if(CTRL_FAULT_ENCODER_REVERSE == fault_event) { reason = "encoder reverse"; }
                else if(CTRL_FAULT_ESTOP == fault_event) { reason = "emergency stop"; }
                printf("FAULT %u: %s\r\n", (unsigned)fault_event, reason);
            }
        }

        // ---- 短按 S1~S4: 切显示模式 ----
        key_event = track_view_take_key_event();
        if(0 != key_event)
        {
            track_view_set_mode((uint8)(key_event - 1));
        }

        // ---- 长按: S1 发车 / S2 停车 / S3 加速 / S4 减速 ----
        key_long = track_view_take_long_key_event();
        if(0 != key_long)
        {
            if(1 == key_long)
            {
#if CTRL_KEY_START_EN
                control_clear_fault();
                control_start();
#endif
            }
            else if(2 == key_long)
            {
                control_stop();
            }
            else if(3 == key_long)
            {
                control_set_base_cmd((int16)(control_get_base_cmd() + 5));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
            else if(4 == key_long)
            {
                control_set_base_cmd((int16)(control_get_base_cmd() - 5));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
        }

        // ---- 调试串口指令 ----
        if(debug_read_ring_buffer(&ch, 1))
        {
            if((ch >= '0') && (ch <= '3'))
            {
                track_view_set_mode((uint8)(ch - '0'));
            }
            else if((ch == 'm') || (ch == 'M'))
            {
                track_view_next_mode(1);
            }
            else if((ch == 'c') || (ch == 'C'))
            {
                control_stop();
                control_calibrate();                        // 车必须架空
                printf("calibrating (wheels free!), 0.6s...\r\n");
            }
            else if((ch == 'r') || (ch == 'R'))
            {
                control_clear_fault();
                control_start();
                if(CTRL_RUN == control_get_state())
                {
                    printf("run\r\n");
                }
                else
                {
                    printf("run rejected: need fresh NORMAL path, path=%u conf=%u fault=%u\r\n",
                           (unsigned)track_path_state, (unsigned)track_path_confidence,
                           (unsigned)control_get_fault());
                }
            }
            else if((ch == 's') || (ch == 'S'))
            {
                control_stop();
                printf("stop\r\n");
            }
            else if((ch == 'w') || (ch == 'W'))
            {
                control_set_base_cmd((int16)(control_get_base_cmd() + 5));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
            else if((ch == 'x') || (ch == 'X'))
            {
                control_set_base_cmd((int16)(control_get_base_cmd() - 5));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
            else if(ch == '+')
            {
                control_set_base_cmd((int16)(control_get_base_cmd() + 1));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
            else if(ch == '-')
            {
                control_set_base_cmd((int16)(control_get_base_cmd() - 1));
                printf("base=%d\r\n", (int)control_get_base_cmd());
            }
            else if((ch == 'g') || (ch == 'G'))
            {
                control_adjust_dev_kp(1);
                printf("dev_kp_x10000=%d\r\n", (int)control_get_dev_kp_x10000());
            }
            else if((ch == 'h') || (ch == 'H'))
            {
                control_adjust_dev_kp(-1);
                printf("dev_kp_x10000=%d\r\n", (int)control_get_dev_kp_x10000());
            }
            else if((ch == 'd') || (ch == 'D'))
            {
                control_adjust_trend_kp(1);
                printf("trend_kp_x10000=%d\r\n", (int)control_get_trend_kp_x10000());
            }
            else if((ch == 'f') || (ch == 'F'))
            {
                control_adjust_trend_kp(-1);
                printf("trend_kp_x10000=%d\r\n", (int)control_get_trend_kp_x10000());
            }
            else if((ch == 't') || (ch == 'T'))
            {
                control_adjust_trend_ff(1);
                printf("trend_ff_x10000=%d\r\n", (int)control_get_trend_ff_x10000());
            }
            else if((ch == 'y') || (ch == 'Y'))
            {
                control_adjust_trend_ff(-1);
                printf("trend_ff_x10000=%d\r\n", (int)control_get_trend_ff_x10000());
            }
            else if((ch == 'a') || (ch == 'A'))
            {
                control_adjust_ratio_slew(1);
                printf("ratio_slew_milli=%d\r\n", (int)control_get_ratio_slew_milli());
            }
            else if((ch == 'q') || (ch == 'Q'))
            {
                control_adjust_ratio_slew(-1);
                printf("ratio_slew_milli=%d\r\n", (int)control_get_ratio_slew_milli());
            }
            else if((ch == 'e') || (ch == 'E'))
            {
                printf("dev=%d trend=%d ff=%d slew=%d sign=%d limit=%d filter=%u logs=%u\r\n",
                       (int)control_get_dev_kp_x10000(), (int)control_get_trend_kp_x10000(),
                       (int)control_get_trend_ff_x10000(),
                       (int)control_get_ratio_slew_milli(), (int)control_get_steer_sign(),
                       (int)CTRL_SPEED_LIMIT, (unsigned)control_get_speed_filter(),
                       (unsigned)control_log_count());
            }
            else if((ch == 'n') || (ch == 'N'))
            {
                control_cycle_speed_filter();
                printf("speed filter=%u (0 raw, 1 avg3, 2 avg5, 3 ema)\r\n",
                       (unsigned)control_get_speed_filter());
            }
            else if((ch == 'z') || (ch == 'Z'))
            {
                if(CTRL_IDLE != control_get_state())
                {
                    printf("enter IDLE before log export\r\n");
                }
                else
                {
                    control_log_dump();
                }
            }
            else if((ch == 'i') || (ch == 'I'))
            {
                printf("thr=%u manual=%u mean=%u dark=%u%% bins<100=%u 100-150=%u 150-190=%u 190-215=%u >215=%u\r\n",
                       (unsigned)track_threshold, (unsigned)track_thr_manual, (unsigned)track_mean,
                       (unsigned)track_dark_pct,
                       (unsigned)track_bin_pct[0], (unsigned)track_bin_pct[1], (unsigned)track_bin_pct[2],
                       (unsigned)track_bin_pct[3], (unsigned)track_bin_pct[4]);
            }
            else if((ch == 'k') || (ch == 'K'))
            {
                uint8 v = track_thr_manual;
                if(0 == v) { v = track_threshold; }
                if(v < 250) { v = (uint8)(v + 5); }
                track_set_manual_threshold(v);
                printf("thr_manual=%u\r\n", (unsigned)v);
            }
            else if((ch == 'l') || (ch == 'L'))
            {
                uint8 v = track_thr_manual;
                if(0 == v) { v = track_threshold; }
                if(v > 55) { v = (uint8)(v - 5); }
                track_set_manual_threshold(v);
                printf("thr_manual=%u\r\n", (unsigned)v);
            }
            else if((ch == 'o') || (ch == 'O'))
            {
                track_set_manual_threshold(0);
                printf("thr auto\r\n");
            }
            else if((ch == 'j') || (ch == 'J'))
            {
                uint8  rr, cc;
                uint16 y0, y1, x0, x1, cnt, xx, yy;
                uint32 sum;

                printf("--- image 16x12 (hex grey) ---\r\n");
                for(rr = 0; rr < 12; rr ++)
                {
                    printf("R%02u ", (unsigned)rr);
                    for(cc = 0; cc < 16; cc ++)
                    {
                        y0 = (uint16)((uint16)rr * TRACK_H / 12);
                        y1 = (uint16)(((uint16)rr + 1) * TRACK_H / 12);
                        x0 = (uint16)((uint16)cc * TRACK_W / 16);
                        x1 = (uint16)(((uint16)cc + 1) * TRACK_W / 16);
                        sum = 0; cnt = 0;
                        for(yy = y0; yy < y1; yy ++)
                        {
                            for(xx = x0; xx < x1; xx ++)
                            {
                                sum += mt9v03x_image[yy][xx];
                                cnt ++;
                            }
                        }
                        printf("%02X", (unsigned)((cnt > 0) ? (sum / cnt) : 0));
                    }
                    printf("\r\n");
                }
            }
            else if((ch == 'v') || (ch == 'V'))
            {
                uint8 k;
                printf("--- vision dump: y l r mid midF valid ls rs ms ---\r\n");
                for(k = 0; k < 9; k ++)
                {
                    uint8 yy = (uint8)(k * 15);
                    if(yy >= TRACK_H) { yy = TRACK_H - 1; }
                    printf("y=%3u l=%3u r=%3u mid=%4u midF=%4u v=%u ls=%u rs=%u ms=%u\r\n",
                           (unsigned)yy,
                           (unsigned)track_left[yy],  (unsigned)track_right[yy],
                           (unsigned)track_mid[yy],   (unsigned)track_mid_fixed[yy],
                           (unsigned)track_edge_valid[yy], (unsigned)track_left_src[yy],
                           (unsigned)track_right_src[yy], (unsigned)track_mid_src[yy]);
                }
            }
            else if((ch == 'u') || (ch == 'U'))
            {
                control_toggle_steer_sign();
                printf("steer sign = %d\r\n", (int)control_get_steer_sign());
            }
            else if((ch == 'b') || (ch == 'B'))
            {
                printf("base=%d out=%d dir=%d/%d sign=%d filter=%u raw=%d/%d\r\n",
                       (int)control_get_base_cmd(), (int)control_get_base_out(),
                       (int)control_get_enc_dir_l(), (int)control_get_enc_dir_r(), (int)control_get_steer_sign(),
                       (unsigned)control_get_speed_filter(),
                       (int)control_get_raw_speed_l(), (int)control_get_raw_speed_r());
            }
            else if((ch == 'p') || (ch == 'P'))
            {
                printf("st=%u path=%u hold=%lu conf=%u white=%u side=%d wrows=%u wms=%lu fault=%u\r\n",
                       (unsigned)control_get_state(), (unsigned)track_path_state,
                       (unsigned long)track_path_hold_ms, (unsigned)track_path_confidence,
                       (unsigned)track_whiteout_rows, (int)track_whiteout_follow_side,
                       (unsigned)track_whiteout_follow_rows,
                       (unsigned long)track_whiteout_follow_ms, (unsigned)control_get_fault());
                printf("base=%d/%d ratio=%d tgt=%d/%d spd=%d/%d duty=%d/%d dir=%d/%d sign=%d\r\n",
                       (int)control_get_base_cmd(), (int)control_get_base_out(), (int)control_get_turn_milli(),
                       (int)control_get_target_l_x10(), (int)control_get_target_r_x10(),
                       (int)control_get_speed_l_x10(), (int)control_get_speed_r_x10(),
                       (int)control_get_duty_l(), (int)control_get_duty_r(),
                       (int)control_get_enc_dir_l(), (int)control_get_enc_dir_r(), (int)control_get_steer_sign());
            }
        }

        if(mt9v03x_finish_flag)                                 // 一场图像采集完成
        {
            mt9v03x_finish_flag = 0;

            control_notify_frame();
            track_process();                                    // 视觉: 阈值/边线/中线/偏差/元素
            control_vision_update();                            // 控制: 速度规划 + 方向环
            vision_frame     ++;
            vision_frame_acc ++;

            track_view_frame(vision_frame, vision_fps);         // 显示(按当前模式)
        }

        if((system_tick_ms - vision_last_tick) >= 500)          // 每 500ms 统计帧率 + 打印状态
        {
            vision_last_tick = system_tick_ms;
            vision_fps       = vision_frame_acc * 2;
            vision_frame_acc = 0;

#if VISION_UART_DEBUG
            printf("m=%u st=%u thr=%u dev=%d nrm=%d cmd=%d base=%d out=%d steer=%d spd=%d/%d fps=%u t=%d\r\n",
                   (unsigned)track_view_get_mode(), (unsigned)control_get_state(),
                   (unsigned)track_threshold, (int)track_dev, (int)track_dev_norm,
                   (int)control_get_base_cmd(), (int)control_get_base(), (int)control_get_base_out(),
                   (int)control_get_steer(), (int)control_get_speed_l(), (int)control_get_speed_r(),
                   (unsigned)vision_fps, (int)control_get_run_left_s());
#endif
        }
        // 此处编写需要循环执行的代码
    }
}

#pragma section all restore
// **************************** 代码区域 ****************************
