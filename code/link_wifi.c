/*********************************************************************************************************************
* link_wifi.c
* Debug link: Seekfree high-speed WIFI SPI module + Seekfree Assistant (PC).
* Runs on CPU1 together with the display. See link_wifi.h for enable steps.
*
* Why CPU1: the image buffer lives in CPU0 DSPR, but CPU1 already reads it over
* SRI for every rendered frame, so the WiFi link adds no new copy and no CPU0
* stall (the old CPU0 version blocked the vision loop for 7~9 ms per image).
* Buffers below are placed in cpu1_dsram.
*
* Oscilloscope channel map:
*   0 dev          1 trend        2 turn_milli   3 base_out
*   4 limit_reason 5 lookahead    6 curv_d2      7 path_state
*   8 la_src       9 w_est       10 w_fit       11 open_rows
*  12 el_state    13 speed_l     14 speed_r     15 frame_dt_ms
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "code/link_wifi.h"
#include "code/track.h"
#include "code/control.h"
#include "code/element.h"
#include "code/track_view.h"

#if LINK_WIFI_ENABLE

#pragma section all "cpu1_dsram"
static uint8  link_ready_flag = 0;
static uint8  link_div        = 0;
static uint32 link_frames     = 0;
static uint32 link_seen_seq   = 0;
static float  link_osc[LINK_WIFI_OSC_CH];

static seekfree_assistant_camera_struct       link_cam;
static seekfree_assistant_oscilloscope_struct link_oscope;

/* Boundary overlay: left / right edge + midline split by source.
 * Points are (x, y) uint8 pairs, one point per row; buffers are 2*TRACK_H. */
static seekfree_assistant_camera_boundary_struct link_bnd_left;
static seekfree_assistant_camera_boundary_struct link_bnd_right;
static seekfree_assistant_camera_boundary_struct link_bnd_mid_meas;
static seekfree_assistant_camera_boundary_struct link_bnd_mid_est;
static seekfree_assistant_camera_boundary_struct link_bnd_mid_elem;
static uint8 link_buf_left[TRACK_H * 2];
static uint8 link_buf_right[TRACK_H * 2];
static uint8 link_buf_mid_meas[TRACK_H * 2];
static uint8 link_buf_mid_est[TRACK_H * 2];
static uint8 link_buf_mid_elem[TRACK_H * 2];
#pragma section all restore

/* Overlay colours (RGB565) */
#define LINK_COL_LEFT       (0x07E0u)   /* green  */
#define LINK_COL_RIGHT      (0x001Fu)   /* blue   */
#define LINK_COL_MID_MEAS   (0xFFFFu)   /* white  */
#define LINK_COL_MID_EST    (0xFFE0u)   /* yellow */
#define LINK_COL_MID_ELEM   (0xF800u)   /* red    */
#define LINK_COL_BAND       (0x7BEFu)   /* gray   */
#define LINK_COL_LOOKAHEAD  (0xF800u)   /* red    */

/* Pick rows by source and pack them as (x, y) pairs.
 * mode 0 = any non-invalid edge row, 1 = mid BOTH, 2 = mid estimated, 3 = mid ELEMENT. */
static uint16 link_pack_rows (uint8 *buf, const uint8 *xs, const uint8 *srcs, uint8 mode)
{
    uint16 n = 0;
    uint8  y;

    for(y = 0; y < TRACK_H; y ++)
    {
        uint8 keep = 0;

        if(0 == mode)
        {
            keep = (srcs[y] != TRACK_EDGE_INVALID);
        }
        else if(1 == mode)
        {
            keep = (srcs[y] == TRACK_MID_BOTH_MEASURED);
        }
        else if(2 == mode)
        {
            keep = (   (srcs[y] == TRACK_MID_SINGLE_ESTIMATED)
                    || (srcs[y] == TRACK_MID_EXTRAPOLATED)
                    || (srcs[y] == TRACK_MID_WHITEOUT) );
        }
        else
        {
            keep = (srcs[y] == TRACK_MID_ELEMENT);
        }

        if(0 == keep)
        {
            continue;
        }

        buf[n * 2u + 0u] = xs[y];
        buf[n * 2u + 1u] = y;
        n ++;
    }

    return n;
}

/* Length is per-frame, so re-run config() (it also recomputes the checksum). */
static void link_send_boundary (seekfree_assistant_camera_boundary_struct *obj, uint8 *buf,
                                uint16 n, uint16 color)
{
    if(0 == n)
    {
        return;
    }
    seekfree_assistant_camera_boundary_config(obj, SEEKFREE_ASSISTANT_DATA_TYPE_UINT8, color, n, buf);
    seekfree_assistant_camera_boundary_send(obj);
}

/* ---- Live parameter downlink + text commands from the Assistant ------------
 * The assistant sends one float per channel on every slider change; we poll it
 * once per vision frame (~50 Hz) on CPU1.
 *
 * Every channel is applied through the SAME clamped setters the keyboard and
 * serial path already use, so the WiFi link cannot push a gain outside the
 * range control.c allows. Nothing is persisted: a power cycle restores the
 * defaults in control.h.
 *
 * Channel units are picked so an integer assistant step maps exactly:
 *   ch0 base      0 .. CTRL_BASE_MAX        raw            step 1
 *   ch1 Kd        0 .. 200    (x10000)      0.0000..0.0200 step 1
 *   ch2 Kt        0 .. 200    (x10000)      0.0000..0.0200 step 1
 *   ch3 Kff       0 .. 40     (x10000)      0.0000..0.0040 step 1
 *   ch4 slew      10 .. 300   (x1000)       0.010..0.300   step 10
 *   ch5 lookahead 28 .. 119   (row)                         step 2
 *   ch6 curv_ff   -200 .. 200 (x10000)      -0.0200..0.0200 step 20
 *   ch7 reserved
 * The assistant-side min/max/step must match this table, otherwise a value is
 * clamped here and the slider will not track back.
 */
static int16 link_param_round (float v)
{
    return (int16)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static void link_param_apply (uint8 ch, float value)
{
    int16 v     = link_param_round(value);
    int16 cur   = 0;
    int16 delta = 0;

    switch(ch)
    {
        case 0:                                                     // base speed
            if(v < 0) { v = 0; }
            control_set_base_cmd(v);                                // clamps to speed limit
            break;

        case 1:                                                     // Kd, 1e-4
            if(v < 0) { v = 0; }
            if(v > 200) { v = 200; }
            cur   = control_get_dev_kp_x10000();
            delta = (int16)(v - cur);
            if(0 != delta) { control_adjust_dev_kp(delta); }
            break;

        case 2:                                                     // Kt, 1e-4
            if(v < 0) { v = 0; }
            if(v > 200) { v = 200; }
            cur   = control_get_trend_kp_x10000();
            delta = (int16)(v - cur);
            if(0 != delta) { control_adjust_trend_kp(delta); }
            break;

        case 3:                                                     // Kff, 1e-4
            if(v < 0) { v = 0; }
            if(v > 40) { v = 40; }
            cur   = control_get_trend_ff_x10000();
            delta = (int16)(v - cur);
            if(0 != delta) { control_adjust_trend_ff(delta); }
            break;

        case 4:                                                     // slew, 1e-3, step 10
            if(v < 10) { v = 10; }
            if(v > 300) { v = 300; }
            cur   = control_get_ratio_slew_milli();
            delta = (int16)((v - cur) / 10);
            if(0 != delta) { control_adjust_ratio_slew(delta); }
            break;

        case 5:                                                     // lookahead row, step 2
            if(v < TRACK_LOOKAHEAD_MIN) { v = TRACK_LOOKAHEAD_MIN; }
            if(v > TRACK_LOOKAHEAD_MAX) { v = TRACK_LOOKAHEAD_MAX; }
            cur   = (int16)track_lookahead_row;
            delta = (int16)((v - cur) / 2);
            if(0 != delta) { control_adjust_lookahead(delta); }
            break;

        case 6:                                                     // curv_ff gain, 1e-4, step 20
            if(v < -200) { v = -200; }
            if(v > 200)  { v = 200; }
            cur   = control_get_curv_ff_x10000();
            delta = (int16)((v - cur) / 20);
            if(0 != delta) { control_adjust_curv_ff(delta); }
            break;

        default:                                                    // ch7 reserved
            break;
    }
}

/* ---- Inbound stream: tuning frames + plain-text commands -------------------
 * The Assistant puts two kinds of bytes on the same TCP stream:
 *   1) tuning frame: 0x55 | sum | 0x20 | ch(1..8) | float(4)
 *   2) whatever you type in its send box, e.g. "r" or "s"
 * seekfree_assistant_debug_param_analysis() cannot be used any more: it owns
 * the receive FIFO and silently discards non-frame bytes, so a typed "r" would
 * never be seen. This file demuxes the stream itself instead.
 *
 * SAFETY: this makes WiFi able to START the car. Only 'r'/'R' (start) and
 * 's'/'S' (stop) are honoured, with exactly the serial semantics
 * (clear fault + start / stop). Every other byte is ignored: no other command
 * is accepted over the air, and start still goes through control_start(),
 * which rejects a stale/faulted path on its own.
 */
#define LINK_RX_HEAD        (0x55u)
#define LINK_RX_PARAM_CMD   (0x20u)
#define LINK_RX_FRAME_LEN   (8u)

static uint8 link_rx_frame[LINK_RX_FRAME_LEN];
static uint8 link_rx_len = 0;

static uint8 link_rx_sum (const uint8 *buf, uint8 len)
{
    uint8 s = 0;

    while(len --) { s += *buf ++; }

    return s;
}

static void link_text_cmd (uint8 ch)
{
    if(('r' == ch) || ('R' == ch))
    {
        control_clear_fault();
        control_start();
    }
    else if(('s' == ch) || ('S' == ch))
    {
        control_stop();
    }
}

static void link_rx_feed (uint8 b)
{
    union { uint8 b[4]; float f; } cv;
    uint8 i;
    uint8 sum;
    uint8 ok;

    if((0 == link_rx_len) && (LINK_RX_HEAD != b))
    {
        link_text_cmd(b);                       // plain text byte, not a frame
        return;
    }

    link_rx_frame[link_rx_len ++] = b;

    while(link_rx_len >= LINK_RX_FRAME_LEN)
    {
        sum = link_rx_frame[1];                 // header stores its own sum
        link_rx_frame[1] = 0;
        ok = (uint8)((LINK_RX_PARAM_CMD == link_rx_frame[2]) &&
                     (sum == link_rx_sum(link_rx_frame, LINK_RX_FRAME_LEN)));
        link_rx_frame[1] = sum;                 // restore for the resync path

        if(ok && (link_rx_frame[3] >= 1u) && (link_rx_frame[3] <= 8u))
        {
            cv.b[0] = link_rx_frame[4];
            cv.b[1] = link_rx_frame[5];
            cv.b[2] = link_rx_frame[6];
            cv.b[3] = link_rx_frame[7];
            link_param_apply((uint8)(link_rx_frame[3] - 1u), cv.f);
            link_rx_len = 0;
        }
        else
        {   // bad frame: slide the window one byte and retry, never lock up
            for(i = 1; i < LINK_RX_FRAME_LEN; i ++) { link_rx_frame[i - 1u] = link_rx_frame[i]; }
            link_rx_len --;
        }
    }
}

static void link_rx_task (void)
{
    uint8   buf[32];
    uint32  n;
    uint32  i;
    uint8   round;

    for(round = 0; round < 4; round ++)
    {
        n = wifi_spi_read_buffer(buf, (uint32)sizeof(buf));
        if(0 == n) { break; }
        for(i = 0; i < n; i ++) { link_rx_feed(buf[i]); }
    }
}

void link_wifi_cpu1_init (void)
{
    uint8 ret;

    link_ready_flag = 0;
    link_div        = 0;
    link_frames     = 0;

    // module reset + version + join wifi (blocks ~110 ms, longer on failure)
    ret = wifi_spi_init(LINK_WIFI_SSID, LINK_WIFI_PASS);
    if(0 != ret)
    {
        return;
    }

    // connect to the TCP server that Seekfree Assistant opens on the PC
    ret = wifi_spi_socket_connect("TCP", LINK_WIFI_TARGET_IP, LINK_WIFI_TARGET_PORT, LINK_WIFI_LOCAL_PORT);
    if(0 != ret)
    {
        return;
    }

    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);

    seekfree_assistant_camera_config(&link_cam,
                                     SEEKFREE_ASSISTANT_CAMERA_TYPE_MT9V03X,
                                     MT9V03X_W,
                                     MT9V03X_H,
                                     mt9v03x_image);

    seekfree_assistant_oscilloscope_config(&link_oscope, LINK_WIFI_OSC_CH, link_osc);

    link_seen_seq   = view_request.seq;     // adopt the current mailbox baseline
    link_ready_flag = 1;
}

void link_wifi_cpu1_task (void)
{
    uint32 seq;

    if(0 == link_ready_flag)
    {
        return;
    }

    seq = view_request.seq;
    if(seq == link_seen_seq)
    {
        return;                             // no new vision frame
    }
    link_seen_seq = seq;

    link_rx_task();                         // assistant tuning frames + r/s text

    link_osc[0]  = (float)track_dev;
    link_osc[1]  = (float)track_trend;
    link_osc[2]  = (float)control_get_turn_milli();
    link_osc[3]  = (float)control_get_base_out();
    link_osc[4]  = (float)control_get_limit_reason();
    link_osc[5]  = (float)track_lookahead_row;
    link_osc[6]  = (float)track_debug_curv_d2;
    link_osc[7]  = (float)track_path_state;
    link_osc[8]  = (float)track_debug_la_src;
    link_osc[9]  = (float)track_debug_w_est;
    link_osc[10] = (float)track_debug_w_fit;
    link_osc[11] = (float)track_open_rows;
    link_osc[12] = (float)element_guidance.state;
    link_osc[13] = (float)control_get_speed_l();
    link_osc[14] = (float)control_get_speed_r();
    link_osc[15] = (float)control_get_frame_dt_ms();

    // ~76 B per frame: cheap, send every vision frame
    seekfree_assistant_oscilloscope_send(&link_oscope);

    // image is 22.6 KB: send at a lower rate
    if(++ link_div >= LINK_WIFI_FRAME_DIV)
    {
        link_div = 0;

#if LINK_WIFI_OVERLAY
        {
            uint16 n;

            // edges + midline overlay, same vision frame as the image below
            n = link_pack_rows(link_buf_left, track_left, track_left_src, 0);
            link_send_boundary(&link_bnd_left, link_buf_left, n, LINK_COL_LEFT);

            n = link_pack_rows(link_buf_right, track_right, track_right_src, 0);
            link_send_boundary(&link_bnd_right, link_buf_right, n, LINK_COL_RIGHT);

            n = link_pack_rows(link_buf_mid_meas, track_mid_fixed, track_mid_src, 1);
            link_send_boundary(&link_bnd_mid_meas, link_buf_mid_meas, n, LINK_COL_MID_MEAS);

            n = link_pack_rows(link_buf_mid_est, track_mid_fixed, track_mid_src, 2);
            link_send_boundary(&link_bnd_mid_est, link_buf_mid_est, n, LINK_COL_MID_EST);

            n = link_pack_rows(link_buf_mid_elem, track_mid_fixed, track_mid_src, 3);
            link_send_boundary(&link_bnd_mid_elem, link_buf_mid_elem, n, LINK_COL_MID_ELEM);

            // open band (only when it is actually open) + lookahead row marker
            if(track_open_rows > 0)
            {
                seekfree_assistant_camera_rectangular_send(0, TRACK_OPEN_ROW_LO, TRACK_W,
                    (uint16)(TRACK_OPEN_ROW_HI - TRACK_OPEN_ROW_LO + 1), LINK_COL_BAND);
            }
            seekfree_assistant_camera_rectangular_send(0, track_lookahead_row, TRACK_W, 1, LINK_COL_LOOKAHEAD);
        }
#endif

        seekfree_assistant_camera_send(&link_cam);
        link_frames ++;
    }
}

uint8 link_wifi_ready (void)
{
    return link_ready_flag;
}

uint32 link_wifi_frames (void)
{
    return link_frames;
}

#else

void link_wifi_cpu1_init (void) { }
void link_wifi_cpu1_task (void) { }
uint8 link_wifi_ready (void)    { return 0; }
uint32 link_wifi_frames (void)  { return 0; }

#endif
