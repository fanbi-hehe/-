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
#include "IfxStm.h"
#include <string.h>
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
IFX_ALIGN(4) static uint8 vision_image[TRACK_H][TRACK_W];
static uint32 vision_copy_us = 0;
static uint32 vision_track_us = 0;
static uint32 vision_track_us_max = 0;
static uint32 vision_element_us = 0;
static uint32 vision_control_us = 0;
static uint32 vision_total_us = 0;
static uint32 vision_total_us_max = 0;
static uint32 vision_backlog_events = 0;

static uint32 vision_ticks_to_us(uint32 ticks)
{
    return (uint32)((float)ticks * 1000000.0f / IfxStm_getFrequency(&MODULE_STM0));
}                            // Legacy comment omitted after encoding cleanup.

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
    printf("uart: c=calib r=run s=stop w/x=base [/]=LA !=autoLA 4=shadow 7=ext 8=ff 9=plan Z=log\r\n");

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
                       (int)control_get_speed_limit(), (unsigned)control_get_speed_filter(),
                       (unsigned)control_log_count());
                printf("LA=%u auto=%u limit=%u dt=%lu track_us=%lu max=%lu\r\n",
                       (unsigned)track_lookahead_row,
                       (unsigned)control_get_auto_lookahead(),
                       (unsigned)control_get_limit_reason(),
                       (unsigned long)control_get_frame_dt_ms(),
                       (unsigned long)vision_track_us, (unsigned long)vision_track_us_max);
                printf("timing copy=%lu elem=%lu ctrl=%lu total=%lu total_max=%lu backlog=%lu\r\n",
                       (unsigned long)vision_copy_us, (unsigned long)vision_element_us,
                       (unsigned long)vision_control_us, (unsigned long)vision_total_us,
                       (unsigned long)vision_total_us_max, (unsigned long)vision_backlog_events);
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
            else if(ch == '!')
            {
                control_toggle_auto_lookahead();
                printf("autoLA=%u (RUN ignored)\r\n", (unsigned)control_get_auto_lookahead());
            }
            else if(ch == '4')
            {
                printf("shadow C=%u/%u conf=%u wide=%u band=%u ratio=%u ext=%d/%d rejectW=%u rejectO=%u\r\n",
                       (unsigned)element_observation.cross_present,
                       (unsigned)element_observation.cross_state,
                       (unsigned)element_observation.cross_confidence,
                       (unsigned)element_observation.cross_rows,
                       (unsigned)element_observation.cross_band_rows,
                       (unsigned)element_observation.cross_ratio_max,
                       (int)element_observation.cross_left_extend,
                       (int)element_observation.cross_right_extend,
                       (unsigned)element_observation.cross_reject_whiteout_rows,
                       (unsigned)element_observation.cross_reject_overflow_rows);
                printf("shadow I=%u/%u conf=%u dir=%d rows=%u span=%u gap=%u outer=%u rejectO=%u\r\n",
                       (unsigned)element_observation.island_present,
                       (unsigned)element_observation.island_state,
                       (unsigned)element_observation.island_confidence,
                       (int)element_observation.island_direction,
                       (unsigned)element_observation.island_rows,
                       (unsigned)element_observation.island_span,
                       (unsigned)element_observation.island_gap_avg,
                       (unsigned)element_observation.island_outer_avg,
                       (unsigned)element_observation.island_reject_overflow_rows);
            }
            else if(ch == '7')
            {
                control_toggle_extended_speed();
                printf("extended=%u limit=%d base=%d (calibration required)\r\n",
                       (unsigned)control_get_extended_speed(), (int)control_get_speed_limit(),
                       (int)control_get_base_cmd());
            }
            else if(ch == '8')
            {
                control_toggle_ff_lut();
                printf("ff_lut=%u (default table, calibrate both wheels)\r\n",
                       (unsigned)control_get_ff_lut());
            }
            else if(ch == '9')
            {
                control_toggle_speed_planner();
                printf("speed_planner=%u\r\n", (unsigned)control_get_speed_planner());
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
                                sum += vision_image[yy][xx];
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
                printf("wfol_reject=%u far_ok=%u near_ok=%u max_runs=%u overflow_rows=%u feature_frame=%lu\r\n",
                       (unsigned)track_wfol_reject_reason,
                       (unsigned)track_far_sample_success, (unsigned)track_near_sample_success,
                       (unsigned)track_frame_features.max_run_count,
                       (unsigned)track_frame_features.overflow_rows,
                       (unsigned long)track_frame_features.frame_id);
            }
        }

        if(mt9v03x_finish_flag)
        {
            uint32 total_start = IfxStm_getLower(&MODULE_STM0);
            uint32 phase_start;
            uint32 phase_ticks;
            uint32 now_ms;

            // DMA 在下次 VSYNC 后可能重写原图；短临界区只负责取得稳定副本。
            interrupt_global_disable();
            memcpy(vision_image, mt9v03x_image, sizeof(vision_image));
            mt9v03x_finish_flag = 0;
            vision_frame++;
            vision_frame_acc++;
            interrupt_global_enable(0);
            vision_copy_us = vision_ticks_to_us(IfxStm_getLower(&MODULE_STM0) - total_start);

            control_notify_frame();
            now_ms = system_tick_ms;

            phase_start = IfxStm_getLower(&MODULE_STM0);
            track_process_frame(&vision_image[0][0], vision_frame, now_ms);
            phase_ticks = IfxStm_getLower(&MODULE_STM0) - phase_start;
            vision_track_us = vision_ticks_to_us(phase_ticks);
            if(vision_track_us > vision_track_us_max) { vision_track_us_max = vision_track_us; }

            phase_start = IfxStm_getLower(&MODULE_STM0);
            element_update(vision_frame, now_ms, (CTRL_RUN == control_get_state()));
            vision_element_us = vision_ticks_to_us(IfxStm_getLower(&MODULE_STM0) - phase_start);

            phase_start = IfxStm_getLower(&MODULE_STM0);
            control_vision_update();
            vision_control_us = vision_ticks_to_us(IfxStm_getLower(&MODULE_STM0) - phase_start);
            vision_total_us = vision_ticks_to_us(IfxStm_getLower(&MODULE_STM0) - total_start);
            if(vision_total_us > vision_total_us_max) { vision_total_us_max = vision_total_us; }
            if(mt9v03x_finish_flag) { vision_backlog_events++; }

#if TRACK_VIEW_ON_CPU1
            track_view_publish_frame(vision_frame, vision_fps);
#else
            if((0 == mt9v03x_finish_flag) || (CTRL_RUN != control_get_state()))
            {
                track_view_frame(vision_frame, vision_fps);
            }
#endif
        }
        if((system_tick_ms - vision_last_tick) >= 500)          // Legacy comment omitted after encoding cleanup.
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
        // Legacy comment omitted after encoding cleanup.
    }
}

#pragma section all restore
// Legacy comment omitted after encoding cleanup.
