/*********************************************************************************************************************
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* 2022-09-15       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "isr.h"
#include "code/track.h"
#include "code/track_view.h"
#include "code/control.h"
#include "code/element.h"
#include "code/element_ref.h"
#include "code/link_wifi.h"
#include "IfxStm.h"
#pragma section all "cpu0_dsram"
// Legacy comment omitted after encoding cleanup.

// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.

// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//
// Legacy comment omitted after encoding cleanup.
//
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.


static uint32 vision_frame      = 0;                                // Legacy comment omitted after encoding cleanup.
static uint32 vision_fps        = 0;                                // Legacy comment omitted after encoding cleanup.
static uint32 vision_frame_acc  = 0;                                // Legacy comment omitted after encoding cleanup.
static uint32 vision_last_tick  = 0;                                // Legacy comment omitted after encoding cleanup.
static uint8  control_last_state = 0xFF;
static uint32 vision_track_us = 0;
static uint32 vision_track_us_max = 0;
static uint32 vision_backlog_events = 0;      // V5.4.2: 处理完一帧时又已有新帧等待的次数

// V5.9.2: 实时状态流 (`#` 开/关). 每 LIVE_STREAM_DIV 帧打一行关键列, 供无线串口实时看 + 落盘.
//   2026-12-03: 压缩为 7 列(去 lookahead/curv_d2, 加 open_rows) + DIV 2->4,
//   那两列已经在示波器 50 Hz 上给了. 约 30 B/行, DIV=4 (12.5 Hz) 约 0.4 kB/s.
#define LIVE_STREAM_DIV     (4U)
static uint8 live_stream_on  = 0;
static uint8 live_stream_div = 0;

static uint32 vision_ticks_to_us(uint32 ticks)
{
    return (uint32)((float)ticks * 1000000.0f / IfxStm_getFrequency(&MODULE_STM0));
}                            // Legacy comment omitted after encoding cleanup.


// V5.9.2: 每 LIVE_STREAM_DIV 帧输出一行实时状态.
static void live_stream_tick (void)
{
    if(0 == live_stream_on) { return; }
    if(++ live_stream_div < LIVE_STREAM_DIV) { return; }
    live_stream_div = 0;
    printf("S,%lu,%d,%d,%d,%u,%u,%u,%d,%d\r\n",
           (unsigned long)system_tick_ms,
           (int)track_dev,
           (int)control_get_turn_milli(),
           (int)control_get_base_out(),
           (unsigned)control_get_limit_reason(),
           (unsigned)track_path_state,
           (unsigned)track_open_rows,
           (int)control_get_dev_rate(),          // 2026-12-08: dev 速率 px/s
           (int)control_get_dev_rate_term_milli());   // 微分项折算的 ratio 千分
}


static uint16 camera_expo = 460U;           /* 2026-12-10: 512 -> 460(-10%) */

uint16 camera_expo_get (void)
{
    return camera_expo;
}

void camera_expo_set (uint16 v)
{
    if(v < 200U) { v = 200U; }
    if(v > 620U) { v = 620U; }
    camera_expo = v;
    (void)mt9v03x_set_exposure_time(v);
    printf("expo=%u\r\n", (unsigned)v);
}

int core0_main(void)
{
    uint8 ch;
    uint8 key_event;
    uint8 key_long;

    clock_init();                   // Legacy comment omitted after encoding cleanup.
    debug_init();                   // Legacy comment omitted after encoding cleanup.

    // Legacy comment omitted after encoding cleanup.
    control_init();                                             // Legacy comment omitted after encoding cleanup.
    control_set_base_cmd(CTRL_BASE_DEFAULT);

    track_view_init();                                          // Legacy comment omitted after encoding cleanup.

    track_view_message(180, "camera init...");
    while(mt9v03x_init())                                       // Legacy comment omitted after encoding cleanup.
    {
        track_view_message(180, "camera init fail, retry");
        system_delay_ms(500);
    }
    /* 2026-12-10: 曝光压一点. 实测 mean 223/255、68% 像素 >=250, 白带边界糊成一片;
     * 512 -> 460. 串口 ';' / '\'' 各 -20 / +20, 会打印 expo=当前值. */
    camera_expo_set(camera_expo_get());
    track_clear();
    element_init();                                              // Legacy comment omitted after encoding cleanup.
    // Legacy comment omitted after encoding cleanup.

    key_init(1);                                                // Legacy comment omitted after encoding cleanup.
    pit_ms_init(CCU60_CH0, ENCODER_SAMPLE_MS);                  // Legacy comment omitted after encoding cleanup.
    pit_ms_init(CCU60_CH1, 1);                                  // Legacy comment omitted after encoding cleanup.

    ips200_full(RGB565_BLACK);                                  // Legacy comment omitted after encoding cleanup.
    cpu_wait_event_ready();         // Legacy comment omitted after encoding cleanup.
    vision_last_tick = system_tick_ms;

    printf("\r\nready: IDLE, base=%d\r\n", (int)control_get_base_cmd());
    printf("uart: c=calib r=run s=stop w/x=base [/]=LA Z=log :=cross ?=elem ==ovl /*=steer "
           "v=dump j=img b=base p=st i=thr #=live\r\n");

    while (TRUE)
    {
        // Legacy comment omitted after encoding cleanup.
        // Legacy comment omitted after encoding cleanup.
        if(control_get_state() != control_last_state)
        {
            if(CTRL_CALIB == control_last_state)
            {
                printf("calib done: dirL=%d dirR=%d sign=%d\r\n",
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

        // Legacy comment omitted after encoding cleanup.
        key_event = track_view_take_key_event();
        if(0 != key_event)
        {
            track_view_set_mode((uint8)(key_event - 1));
        }

        // Legacy comment omitted after encoding cleanup.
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

        // Legacy comment omitted after encoding cleanup.
        /* UART and WiFi commands share this chain: WiFi bytes are queued by
         * CPU1 (link_wifi.c) and popped here, one per main-loop pass. */
        if(debug_read_ring_buffer(&ch, 1) || link_wifi_cmd_pop(&ch))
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
                control_calibrate();                        // Legacy comment omitted after encoding cleanup.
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
                printf("dev_kp_x10000=%d eff=%d\r\n", (int)control_get_dev_kp_x10000(), (int)control_get_dev_kp_eff_x10000());
            }
            else if((ch == 'h') || (ch == 'H'))
            {
                control_adjust_dev_kp(-1);
                printf("dev_kp_x10000=%d eff=%d\r\n", (int)control_get_dev_kp_x10000(), (int)control_get_dev_kp_eff_x10000());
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
                printf("dev=%d deff=%d trend=%d ff=%d slew=%d sign=%d limit=%d filter=%u logs=%u\r\n",
                       (int)control_get_dev_kp_x10000(), (int)control_get_dev_kp_eff_x10000(),
                       (int)control_get_trend_kp_x10000(),
                       (int)control_get_trend_ff_x10000(),
                       (int)control_get_ratio_slew_milli(), (int)control_get_steer_sign(),
                       (int)control_get_speed_limit(), (unsigned)control_get_speed_filter(),
                       (unsigned)control_log_count());
                printf("LA=%u limit=%u dt=%lu vision_us=%lu max=%lu backlog=%lu\r\n",
                       (unsigned)track_lookahead_row,
                       (unsigned)control_get_limit_reason(),
                       (unsigned long)control_get_frame_dt_ms(),
                       (unsigned long)vision_track_us, (unsigned long)vision_track_us_max,
                       (unsigned long)vision_backlog_events);
                printf("V542 w_est=%u la_src=%u dev_step=%u wfol_decay_ms=%u\r\n",
                       (unsigned)track_debug_w_est, (unsigned)track_debug_la_src,
                       (unsigned)TRACK_DEV_STEP_MAX, (unsigned)TRACK_WFOL_TREND_DECAY_MS);
                printf("white_straight=%u (1=全白直行) white_rows=%u meas=%u\r\n",
                       (unsigned)track_white_straight, (unsigned)track_whiteout_rows,
                       (unsigned)track_measured_rows);
                printf("gap_fill=%u la_slide=%u (gap fill rows / la slide rows)\r\n",
                       (unsigned)track_debug_gap_fill, (unsigned)track_debug_la_slide);
                printf("D en=%u T=%d/1000 rate=%d px/s term=%d milli\r\n",
                       (unsigned)control_get_dev_rate_en(),
                       (int)control_get_dev_rate_t_x1000(),
                       (int)control_get_dev_rate(),
                       (int)control_get_dev_rate_term_milli());
            }
            else if(ch == '[')
            {
                control_adjust_lookahead(-1);
                printf("LA=%u manual\r\n", (unsigned)track_lookahead_row);
            }
            else if(ch == ']')
            {
                control_adjust_lookahead(1);
                printf("LA=%u manual\r\n", (unsigned)track_lookahead_row);
            }
            else if(ch == '>')
            {
                control_adjust_curv_ff(+1);
                printf("curv_ff=%d x10000\r\n", (int)control_get_curv_ff_x10000());
            }
            else if(ch == '<')
            {
                control_adjust_curv_ff(-1);
                printf("curv_ff=%d x10000\r\n", (int)control_get_curv_ff_x10000());
            }
            else if(ch == '7')
            {
                control_toggle_extended_speed();
                printf("extended=%u limit=%d base=%d (calibration required)\r\n",
                       (unsigned)control_get_extended_speed(), (int)control_get_speed_limit(),
                       (int)control_get_base_cmd());
            }
            else if(ch == '#')
            {
                live_stream_on  = (0 == live_stream_on) ? 1 : 0;
                live_stream_div = 0;
                printf("live=%u div=%u\r\n", (unsigned)live_stream_on, (unsigned)LIVE_STREAM_DIV);
            }

            else if((ch == '/') || (ch == '*'))
            {
                element_ref_steer_adjust((int16)(('/' == ch) ? -EREF_STEER_STEP : EREF_STEER_STEP));
                printf("steer C/A/E/I/X1/X2 = %d/%d/%d/%d/%d/%d\r\n",
                       (int)element_ref_steer_get(0U), (int)element_ref_steer_get(1U),
                       (int)element_ref_steer_get(2U), (int)element_ref_steer_get(3U),
                       (int)element_ref_steer_get(4U), (int)element_ref_steer_get(5U));
            }
            else if(ch == '=')
            {
                link_wifi_set_overlay((uint8)((0 == link_wifi_get_overlay()) ? 1U : 0U));
                printf("overlay=%u (1=带线 0=只有原图)\r\n", (unsigned)link_wifi_get_overlay());
            }
            else if(ch == '?')
            {
                printf("ref act=%u ph=%u dir=%d jL=%u jR=%u mL=%d mR=%d off=%d valley=%d corner=%d frames=%u rings=%d\r\n",
                       (unsigned)element_ref_ring_active(), (unsigned)element_ref_ring_phase(),
                       (int)element_ref_ring_dir(),
                       (unsigned)element_ref_left_jumps(), (unsigned)element_ref_right_jumps(),
                       (int)element_ref_miss_left(), (int)element_ref_miss_right(),
                       (int)element_ref_off_line(), (int)element_ref_ring_valley(),
                       (int)element_ref_ring_corner(), (unsigned)element_ref_ring_frames(),
                       (int)element_ref_rings());
                printf("fail L=0x%02X R=0x%02X okL=%u okR=%u | el st=%u type=%u dir=%d scale=%u hold=%u bias=%d open=%u near=%u white=%u\r\n",
                       (unsigned)element_ref_left_fail(), (unsigned)element_ref_right_fail(),
                       (unsigned)element_ref_left_ok(), (unsigned)element_ref_right_ok(),
                       (unsigned)element_guidance.state, (unsigned)element_guidance.type,
                       (int)element_guidance.dir, (unsigned)element_guidance.base_scale,
                       (unsigned)element_guidance.hold_valid, (int)element_guidance.steer_bias,
                       (unsigned)track_open_rows, (unsigned)track_open_near,
                       (unsigned)track_open_white);
                printf("steer C/A/E/I/X1/X2=%d/%d/%d/%d/%d/%d\r\n",
                       (int)element_ref_steer_get(0U), (int)element_ref_steer_get(1U),
                       (int)element_ref_steer_get(2U), (int)element_ref_steer_get(3U),
                       (int)element_ref_steer_get(4U), (int)element_ref_steer_get(5U));
            }

            else if((ch == 'n') || (ch == 'N'))
            {
                control_cycle_speed_filter();
                printf("speed filter=%u (0 raw, 1 avg3, 2 avg5, 3 ema)\r\n",
                       (unsigned)control_get_speed_filter());
            }
            else if(ch == '8')                                  // 2026-12-10: 拐弯灵敏度 +5%
            {
                control_set_steer_sens((uint16)(control_get_steer_sens() + 5U));
                printf("sens=%u\r\n", (unsigned)control_get_steer_sens());
            }
            else if(ch == '9')                                  // 2026-12-10: 拐弯灵敏度 -5%
            {
                control_set_steer_sens((uint16)(control_get_steer_sens() - 5U));
                printf("sens=%u\r\n", (unsigned)control_get_steer_sens());
            }
            else if(ch == ';')                                  // 2026-12-10: 曝光 -20
            {
                camera_expo_set((uint16)(camera_expo_get() - 20U));
            }
            else if(ch == '\'')                                 // 2026-12-10: 曝光 +20
            {
                camera_expo_set((uint16)(camera_expo_get() + 20U));
            }
            else if(ch == ':')                                  // V5.19: 十字锁线开关（'0'~'3' 被显示模式占用）
            {
                track_cross_set_enable((uint8)(0 == track_cross_get_enable()));
                printf("cross_lock=%u\r\n", (unsigned)track_cross_get_enable());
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
            else if(ch == '5')
            {
                track_ring_set_dir((int8)(-track_ring_get_dir()));
                printf("ring dir=%d\r\n", (int)track_ring_get_dir());
            }
            else if(ch == '4')                                  // 2026-12-08: dev 速率(微分)项开关
            {
                control_toggle_dev_rate();
                printf("dev_rate=%u T=%d/1000 rate=%d px/s\r\n",
                       (unsigned)control_get_dev_rate_en(),
                       (int)control_get_dev_rate_t_x1000(), (int)control_get_dev_rate());
            }
            else if(ch == '{')
            {
                control_adjust_dev_rate_t(-1);
                printf("dev_rate T=%d/1000 (zeta ~= T*5.34/2)\r\n", (int)control_get_dev_rate_t_x1000());
            }
            else if(ch == '}')
            {
                control_adjust_dev_rate_t(+1);
                printf("dev_rate T=%d/1000 (zeta ~= T*5.34/2)\r\n", (int)control_get_dev_rate_t_x1000());
            }
            else if(ch == '&')                                  // 2026-12-08: 中线拟合开关
            {
                track_fit_set_enable((uint8)(0 == track_fit_get_enable()));
                printf("fit=%u rows=%u rms=%u dev=%d trend=%d curv=%d\r\n",
                       (unsigned)track_fit_get_enable(), (unsigned)track_fit_rows,
                       (unsigned)track_fit_rms, (int)track_fit_dev,
                       (int)track_fit_trend, (int)track_fit_curv);
                printf("seg near=%d far=%d S=%u (符号相反=拐点/S 弯)\r\n",
                       (int)track_fit_curv_near, (int)track_fit_curv_far,
                       (unsigned)track_fit_s);
            }
            else if((ch == '(') || (ch == ')'))       // 2026-12-08: 单边帧降权系数
            {
                control_adjust_la2_gain((int16)((')' == ch) ? +1 : -1));
                printf("la2_gain=%d/100 (la_src!=1 时 P/D 乘这个数)\r\n",
                       (int)control_get_la2_gain_x100());
            }
            else if(ch == ',')
            {
                track_ring_adjust_row_shift(-1);
                printf("ring row_shift=%d\r\n", (int)track_ring_get_row_shift());
            }
            else if(ch == '.')
            {
                track_ring_adjust_row_shift(+1);
                printf("ring row_shift=%d\r\n", (int)track_ring_get_row_shift());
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
                printf("ring ph=%u dir=%d drow=%d upR=%u@%u upL=%u@%u midR=%u@%u midL=%u@%u lowL=%u@%u lowR=%u@%u gap L=%u/%u R=%u/%u\r\n",
                       (unsigned)track_ring_phase, (int)track_ring_dir,
                       (int)track_ring_get_row_shift(),
                       (unsigned)track_corner_up_r.row,  (unsigned)track_corner_up_r.x,
                       (unsigned)track_corner_up_l.row,  (unsigned)track_corner_up_l.x,
                       (unsigned)track_corner_mid_r.row, (unsigned)track_corner_mid_r.x,
                       (unsigned)track_corner_mid_l.row, (unsigned)track_corner_mid_l.x,
                       (unsigned)track_corner_low_l.row, (unsigned)track_corner_low_l.x,
                       (unsigned)track_corner_low_r.row, (unsigned)track_corner_low_r.x,
                       (unsigned)track_ring_gap_len_l, (unsigned)track_ring_gap_open_l,
                       (unsigned)track_ring_gap_len_r, (unsigned)track_ring_gap_open_r);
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
                printf("curv d2=%d ok=%u n=%u LA=%u"
                       " (d2>=10 = NEAR, 6..10 = MID dead zone, <2 = FAR)"
                       "\r\n",
                       (int)track_debug_curv_d2, (unsigned)track_debug_curv_ok,
                       (unsigned)track_debug_curv_n, (unsigned)track_lookahead_row);
                printf("ring ph=%u dir=%d drow=%d upR=%u@%u upL=%u@%u midR=%u@%u midL=%u@%u\r\n",
                       (unsigned)track_ring_phase, (int)track_ring_dir,
                       (int)track_ring_get_row_shift(),
                       (unsigned)track_corner_up_r.row,  (unsigned)track_corner_up_r.x,
                       (unsigned)track_corner_up_l.row,  (unsigned)track_corner_up_l.x,
                       (unsigned)track_corner_mid_r.row, (unsigned)track_corner_mid_r.x,
                       (unsigned)track_corner_mid_l.row, (unsigned)track_corner_mid_l.x);
                printf("ring gap L=%u/%u R=%u/%u (len/open)\r\n",
                       (unsigned)track_ring_gap_len_l, (unsigned)track_ring_gap_open_l,
                       (unsigned)track_ring_gap_len_r, (unsigned)track_ring_gap_open_r);
                printf("V542 dev=%d trend=%d w_est=%u la_src=%u backlog=%lu\r\n",
                       (int)track_dev, (int)track_trend,
                       (unsigned)track_debug_w_est, (unsigned)track_debug_la_src,
                       (unsigned long)vision_backlog_events);
                printf("geom lane=%u full=%u clip=%u/%u lost=%u/%u brk=%u/%u "
                       "corL=%u@%u corR=%u@%u valley=%u w=%u side=%d run=%u\r\n",
                       (unsigned)track_geom_lane_rows, (unsigned)track_geom_full_rows,
                       (unsigned)track_geom_clip_l_run, (unsigned)track_geom_clip_r_run,
                       (unsigned)track_geom_lost_l_run, (unsigned)track_geom_lost_r_run,
                       (unsigned)track_geom_break_l, (unsigned)track_geom_break_r,
                       (unsigned)track_geom_corner_l_row, (unsigned)track_geom_corner_l_col,
                       (unsigned)track_geom_corner_r_row, (unsigned)track_geom_corner_r_col,
                       (unsigned)track_geom_valley_row, (unsigned)track_geom_valley_w,
                       (int)track_geom_open_side, (unsigned)track_geom_run_max);
            }
        }

        if(mt9v03x_finish_flag)
        {
            uint32 perf_start = IfxStm_getLower(&MODULE_STM0);
            uint32 perf_ticks;

            mt9v03x_finish_flag = 0;
            vision_frame     ++;
            vision_frame_acc ++;

            control_notify_frame();
            track_set_running((uint8)((CTRL_RUN == control_get_state()) ? 1U : 0U));
            track_process();
#if ELEMENT_ENABLE                        // 2026-12-02: 元素层总开关，0 = 不调用
            element_update(vision_frame, system_tick_ms, (CTRL_RUN == control_get_state()));
#endif
            perf_ticks = IfxStm_getLower(&MODULE_STM0) - perf_start;
            vision_track_us = vision_ticks_to_us(perf_ticks);
            if(vision_track_us > vision_track_us_max)
            {
                vision_track_us_max = vision_track_us;
            }
            control_vision_update();
            live_stream_tick();

#if TRACK_VIEW_ON_CPU1
            track_view_publish_frame(vision_frame, vision_fps);
#else
            if((0 == mt9v03x_finish_flag) || (CTRL_RUN != control_get_state()))
            {
                track_view_frame(vision_frame, vision_fps);
            }
#endif

            // V5.4.2: 处理期间又到一帧, 说明处理时间已经逼近 20 ms 帧预算
            if(mt9v03x_finish_flag)
            {
                vision_backlog_events ++;
            }
        }
        if((system_tick_ms - vision_last_tick) >= 500)          // Legacy comment omitted after encoding cleanup.
        {
            vision_last_tick = system_tick_ms;
            vision_fps       = vision_frame_acc * 2;
            vision_frame_acc = 0;

#if LINK_WIFI_ENABLE
            {
                // CPU1 owns the WiFi link; CPU0 only reports its state once, after 2 s.
                static uint8 wifi_reported = 0;
                if((0 == wifi_reported) && (system_tick_ms >= 2000U))
                {
                    wifi_reported = 1;
                    printf("wifi: %s (CPU1)\r\n",
                           link_wifi_ready() ? "link up" : "link fail");
                }
            }
#endif

        }
        // Legacy comment omitted after encoding cleanup.
    }
}

#pragma section all restore
// Legacy comment omitted after encoding cleanup.
