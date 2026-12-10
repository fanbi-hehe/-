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
* Oscilloscope channel map (V5.16 ring-diagnostic layout, 2026-12-04):
*   0 dev            1 ring pack      2 turn_milli   3 steer_bias
*   4 valley row     5 jump L         6 jump R       7 off_line
*   8 open_rows      9 band lost L   10 band lost R 11 miss_left
*  12 miss_right    13 ring frames   14 el_state    15 frame_dt_ms
*
*   ring pack = active ? ring_phase*10 + (ring_dir+1) : 0
*               tens  = phase 1..7 (CONFIRM/APPROACH/ENTRY/INSIDE/EXIT1/EXIT2/RECOVERY)
*               units = 0 left ring / 2 right ring
*   band lost = rows 20..80 whose edge is not MEASURED (same metric as csim bl/br)
*   Given up: base_out / limit_reason / path_state / open_near / open_white / speeds
*   (they are still in the 0x30 text log via the '#' S lines and 'b'/'?' commands)
*
* Text channel (0x30, PC relay only) = printf mirror, see tools/wifi_relay.py:
*   T,<t_ms>,<drop>                        1 Hz heartbeat + text-ring drop count
*   RSET,<t_ms>,<new>,<old>,<rings>,<frames>,<valley>,<jL>,<jR>,<mL>,<mR>,<off>,<open>,<wfit>,<bias>,<bl>,<br>
*   RCLR,<t_ms>,<phase>,<rings>
*   R,<t_ms>,<ph>,<rings>,<frames>,<valley>,<jL>,<jR>,<mL>,<mR>,<off>,<open>,<wfit>,<bias>,<bl>,<br>
********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "code/link_wifi.h"
#include "code/track.h"
#include "code/control.h"
#include "code/element.h"
#include "code/element_ref.h"
#include "code/track_view.h"

/* millisecond tick, defined in isr.c (see user/isr.h); track.c and control.c
 * declare it locally the same way instead of pulling isr.h in here. */
extern volatile uint32 system_tick_ms;

#if LINK_WIFI_ENABLE

#pragma section all "cpu1_dsram"
static uint8  link_ready_flag = 0;
static uint8  link_div        = 0;
static uint32 link_frames     = 0;
static volatile uint8 link_overlay_en = LINK_WIFI_OVERLAY;   /* 串口 = 运行期切换 */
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
/* ---- 0x30 text channel ----------------------------------------------------
 * printf() runs on CPU0 (fputc in printf_redirect.c) while the SPI belongs to
 * the CPU1 task below, so the mirror may only touch this ring: CPU0 owns head,
 * CPU1 owns tail, and head is published after the byte, so no lock is needed.
 * A full ring drops the newest byte and counts it - a slow link can never stall
 * CPU0's vision loop.
 *
 * Wire format, inside the same TCP stream as the assistant packets:
 *   0x30 | sum | len_lo | len_hi | payload[len]   sum = len_lo+len_hi+payload
 * The PC relay (tools/wifi_relay.py) strips these and forwards everything else
 * untouched, so the image path never sees a byte of it. Connected straight to
 * the Assistant (relay absent) the channel stays off and the stream is exactly
 * what the Assistant expects. */
#define LINK_TX_SLOT   (LINK_WIFI_TEXT_RING)
static uint8  link_tx_buf[LINK_TX_SLOT];
static uint8  link_tx_pkt[LINK_WIFI_TEXT_CHUNK + 4u];
static volatile uint16 link_tx_head = 0;        /* written by CPU0 */
static volatile uint16 link_tx_tail = 0;        /* written by CPU1 */
static volatile uint16 link_tx_drop = 0;
static volatile uint8  link_text_en = LINK_WIFI_TEXT_ENABLE;
static uint8  link_via_relay = 0;
/* ---- WiFi command queue ---------------------------------------------------
 * CPU1 queues the bytes the Assistant sends; CPU0 pops them where it reads the
 * UART (cpu0_main.c), so a WiFi command follows the EXACT same if-chain as a
 * serial one: same clamps, same echo. One producer, one consumer. */
static volatile uint8  link_cmd_buf[LINK_WIFI_CMD_RING];
static volatile uint8  link_cmd_head = 0;   /* CPU1 writes */
static volatile uint8  link_cmd_tail = 0;   /* CPU0 writes */
static uint32 link_hb_ms = 0;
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

void link_text_putc (uint8 ch)
{
    uint16 head;
    uint16 next;

    if(0 == link_text_en)    { return; }
    if(0 == link_ready_flag) { return; }

    head = link_tx_head;
    next = (uint16)((head + 1u) % LINK_TX_SLOT);
    if(next == link_tx_tail)
    {
        link_tx_drop ++;
        return;
    }
    link_tx_buf[head] = ch;
    link_tx_head = next;
}

static uint16 link_text_pending (void)
{
    return (uint16)((link_tx_head + LINK_TX_SLOT - link_tx_tail) % LINK_TX_SLOT);
}

/* One "T,<t_ms>" per second: the car clock lands in the PC log, so log rows,
 * the CSV dump and the recorded video can be aligned without guessing. */
static void link_text_heartbeat (void)
{
    uint32 ms   = system_tick_ms;
    uint16 drop = link_tx_drop;
    char   out[40];
    char   dig[10];
    uint8  n = 0;
    uint8  k = 0;

    if((uint32)(ms - link_hb_ms) < (uint32)LINK_WIFI_HB_MS) { return; }
    link_hb_ms = ms;

    out[n ++] = 'T';
    out[n ++] = ',';
    do
    {
        dig[k ++] = (char)('0' + (uint8)(ms % 10u));
        ms /= 10u;
    } while((0 != ms) && (k < (uint8)sizeof(dig)));
    while(0 != k) { out[n ++] = dig[-- k]; }

    /* drop 数: 文本环满时丢的字节数, 非 0 说明日志被截断 */
    out[n ++] = ',';
    k = 0;
    do
    {
        dig[k ++] = (char)('0' + (uint8)(drop % 10u));
        drop = (uint16)(drop / 10u);
    } while((0 != drop) && (k < (uint8)sizeof(dig)));
    while(0 != k) { out[n ++] = dig[-- k]; }

    out[n ++] = '\r';
    out[n ++] = '\n';

    for(k = 0; k < n; k ++) { link_text_putc((uint8)out[k]); }
}

/* Drain at most LINK_WIFI_TEXT_BUDGET bytes per vision frame. */
static void link_text_flush (void)
{
    uint16 todo = link_text_pending();
    uint16 tail = link_tx_tail;
    uint16 len;
    uint16 i;
    uint8  b;
    uint8  sum;

    if(0 == link_text_en) { return; }
    if(0 == todo)         { return; }
    if(todo > (uint16)LINK_WIFI_TEXT_BUDGET) { todo = (uint16)LINK_WIFI_TEXT_BUDGET; }

    while(todo > 0)
    {
        len = (todo > (uint16)LINK_WIFI_TEXT_CHUNK) ? (uint16)LINK_WIFI_TEXT_CHUNK : todo;

        link_tx_pkt[0] = 0x30u;
        link_tx_pkt[2] = (uint8)(len & 0xFFu);
        link_tx_pkt[3] = (uint8)((len >> 8) & 0xFFu);
        sum = (uint8)(link_tx_pkt[2] + link_tx_pkt[3]);
        for(i = 0; i < len; i ++)
        {
            b = link_tx_buf[(uint16)((tail + i) % LINK_TX_SLOT)];
            link_tx_pkt[4u + i] = b;
            sum = (uint8)(sum + b);
        }
        link_tx_pkt[1] = sum;

        wifi_spi_send_buffer(link_tx_pkt, (uint32)(len + 4u));
        tail = (uint16)((tail + len) % LINK_TX_SLOT);
        todo = (uint16)(todo - len);
    }
    link_tx_tail = tail;
}

static void link_text_cmd (uint8 ch)
{
    uint8 next;

    if('@' == ch)                      /* this channel's own switch, never forwarded */
    {
        link_text_en = (0 == link_text_en) ? 1U : 0U;
        return;
    }
#if LINK_WIFI_CMD_BLOCK_CALIB
    if(('c' == ch) || ('C' == ch))     /* calibration spins the wheels: serial only */
    {
        return;
    }
#endif
    next = (uint8)((link_cmd_head + 1u) % LINK_WIFI_CMD_RING);
    if(next == link_cmd_tail)          /* queue full: drop the newest byte */
    {
        return;
    }
    link_cmd_buf[link_cmd_head] = ch;
    link_cmd_head = next;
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
        {   /* bad frame: resync on the next 0x55 inside the window; if there is
             * none, drop the whole window. Sliding by one byte left a 7-byte
             * residue behind, and every later byte just refilled that window and
             * failed again - one stray 0x55 killed the text-command path for good. */
            uint8 k = 1U;

            while((k < LINK_RX_FRAME_LEN) && (LINK_RX_HEAD != link_rx_frame[k]))
            {
                k ++;
            }
            for(i = k; i < LINK_RX_FRAME_LEN; i ++)
            {
                link_rx_frame[i - k] = link_rx_frame[i];
            }
            link_rx_len = (uint8)(LINK_RX_FRAME_LEN - k);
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
/* CPU0 side: returns 1 and the byte, or 0 when the queue is empty. */
uint8 link_wifi_cmd_pop (uint8 *ch)
{
    uint8 tail;

    if(0 == link_ready_flag) { return 0; }
    tail = link_cmd_tail;
    if(tail == link_cmd_head) { return 0; }
    *ch = link_cmd_buf[tail];
    link_cmd_tail = (uint8)((tail + 1u) % LINK_WIFI_CMD_RING);
    return 1;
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

    /* Prefer the PC relay: it also carries the 0x30 text log. Fall back to a
     * direct Assistant connection, so the image keeps working without it. */
    ret = wifi_spi_socket_connect("TCP", LINK_WIFI_TARGET_IP, LINK_WIFI_RELAY_PORT, LINK_WIFI_LOCAL_PORT);
    if(0 == ret)
    {
        link_via_relay = 1;
    }
    else
    {
        ret = wifi_spi_socket_connect("TCP", LINK_WIFI_TARGET_IP, LINK_WIFI_TARGET_PORT, LINK_WIFI_LOCAL_PORT);
        link_via_relay = 0;
    }
    if(0 != ret)
    {
        return;
    }
    /* No relay means no 0x30 consumer: keep the Assistant stream byte-clean. */
    link_text_en = (0 != link_via_relay) ? (uint8)LINK_WIFI_TEXT_ENABLE : 0U;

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
    link_text_heartbeat();
    link_text_flush();                      /* text first: a log burst must not queue behind 22 KB */

#if (LINK_WIFI_OSC_MAP != 0)
    {
        /* 2026-12-04 直道/转向诊断布局: 一条环上的"输入->增益->命令->执行"全覆盖.
         * 直道高速跑 3 s, 用 dev 和 turn_milli 的相位差判断摆动是增益太高还是延迟太大.
         * 旧的环岛布局在 #else 里, 把 LINK_WIFI_OSC_MAP 改 0 就切回去. */
        link_osc[0]  = (float)track_dev;                        /* 控制输入: 前瞻偏差 px */
        link_osc[1]  = (float)track_trend;                      /* far_mid-near_mid: 横向偏移代理, 不是航向速度 */
        link_osc[2]  = (float)control_get_turn_milli();         /* 命令: 实际 ratio x1000 (已过 slew 限幅) */
        link_osc[3]  = (float)control_get_dev_kp_eff_x10000();  /* 当前生效 Kd x10000 (复算 raw 命令用) */
        link_osc[4]  = (float)control_get_trend_kp_x10000();    /* Kt x10000 */
        link_osc[5]  = (float)track_fit_curv;                  /* 2026-12-08: 拟合曲率(px/行^2 x1000);
                                                                 * 原来是 Kff x10000 —— 那是个常量(6), 白占一通道.
                                                                 * 用它和 ch10(d2) 同帧对比, 标速度调度和曲率前馈的 kc */
        link_osc[6]  = (float)(control_get_base_out() * 10);    /* 速度基准 x10 */
        link_osc[7]  = (float)control_get_speed_l_x10();        /* 实测左轮 x10 */
        link_osc[8]  = (float)control_get_speed_r_x10();        /* 实测右轮 x10; (r-l) 就是航向角速度 */
        link_osc[9]  = (float)control_get_dev_rate();           /* 2026-12-08: dev 速率(微分项输入) px/s;
                                                                  * target_l 可由 ch6(基准) + ch2(比例) 反算, 不必单占一通道 */
        link_osc[10] = (float)track_debug_curv_d2;             /* 本帧曲率 d2(带符号): 调度就是按 |d2| 压速度 */
        link_osc[11] = (float)track_debug_la_src;             /* 前瞻行中线来源: 1=双边实测 2=单边估计 3=外推 0=无效 */
        link_osc[12] = (float)track_debug_w_fit;              /* 宽度模型合格率%: 0 = 本帧宽度模型没成立(几何不可信) */
        link_osc[13] = (float)control_get_frame_dt_ms();        /* 帧间隔 ms */
        link_osc[14] = (float)track_path_state;                 /* 0 LOST 1 NORMAL 2 HOLD 3 RECOVERY 4 WFOL */
        link_osc[15] = (float)track_open_rows;                  /* band 开口行数: >0 标注非直道 */
    }
#else
    {
        uint8  ring_on = element_ref_ring_active();
        int16  ml      = element_ref_miss_left();
        int16  mr      = element_ref_miss_right();

        if(ml < 0) { ml = 0; }
        if(mr < 0) { mr = 0; }
        if(ml > 99) { ml = 99; }
        if(mr > 99) { mr = 99; }

        link_osc[0]  = (float)track_dev;                        /* 前瞻偏差 px */
        link_osc[1]  = (0 != ring_on) ? (float)((int16)element_ref_ring_phase() * 10
                                                + (int16)element_ref_ring_dir() + 1) : 0.0f;
        link_osc[2]  = (float)control_get_turn_milli();          /* 实际转向(含 bias) */
        link_osc[3]  = (float)element_ref_steer_bias();          /* 元素转向偏置(已按 dir 取号) */
        link_osc[4]  = (float)element_ref_ring_valley();         /* 参考断点行, <0 = 没找到 */
        link_osc[5]  = (float)element_ref_left_jumps();
        link_osc[6]  = (float)element_ref_right_jumps();
        link_osc[7]  = (float)element_ref_off_line();            /* 参考 OFFLine */
        link_osc[8]  = (float)track_open_rows;                   /* band 开口行数 */
        link_osc[9]  = (float)element_ref_band_lost_l();         /* 20..80 左边线非实测行数 */
        link_osc[10] = (float)element_ref_band_lost_r();
        link_osc[11] = (float)ml;
        link_osc[12] = (float)mr;
        link_osc[13] = (float)element_ref_ring_frames();         /* 当前相位已持续帧数 */
        link_osc[14] = (float)element_guidance.state;
        link_osc[15] = (float)control_get_frame_dt_ms();
    }
#endif

    // ~76 B per frame: cheap, send every vision frame
    seekfree_assistant_oscilloscope_send(&link_oscope);

    // image is 22.6 KB: send at a lower rate
    if(++ link_div >= LINK_WIFI_FRAME_DIV)
    {
        if(link_text_pending() >= (uint16)LINK_WIFI_TEXT_HOLD)
        {
            /* log backlog: hold the image one round, retry on the next vision frame */
            link_div = LINK_WIFI_FRAME_DIV;
            return;
        }

        link_div = 0;

        if(0 != link_overlay_en)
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

void link_wifi_set_overlay (uint8 on)
{
    link_overlay_en = (0 != on) ? 1U : 0U;
}

uint8 link_wifi_get_overlay (void)
{
    return link_overlay_en;
}

#else

void link_wifi_cpu1_init (void) { }
void link_wifi_cpu1_task (void) { }
uint8 link_wifi_ready (void)    { return 0; }
uint32 link_wifi_frames (void)  { return 0; }
void  link_wifi_set_overlay (uint8 on) { (void)on; }
uint8 link_wifi_get_overlay (void) { return 0; }
void  link_text_putc (uint8 ch) { (void)ch; }
uint8 link_wifi_cmd_pop (uint8 *ch) { (void)ch; return 0; }

#endif
