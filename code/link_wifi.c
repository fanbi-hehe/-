/*********************************************************************************************************************
* link_wifi.c
* Debug link: Seekfree high-speed WIFI SPI module + Seekfree Assistant (PC).
* See link_wifi.h for wiring / enable steps. Default OFF (LINK_WIFI_ENABLE = 0).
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

#if LINK_WIFI_ENABLE

static uint8  link_ready_flag = 0;
static uint8  link_div        = 0;
static uint32 link_frames     = 0;
static float  link_osc[LINK_WIFI_OSC_CH];

static seekfree_assistant_camera_struct       link_cam;
static seekfree_assistant_oscilloscope_struct link_oscope;

void link_wifi_init (void)
{
    uint8 ret;

    link_ready_flag = 0;
    link_div        = 0;
    link_frames     = 0;

    // module reset + version + join wifi (blocks ~110 ms, and longer on failure)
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

    link_ready_flag = 1;
}

void link_wifi_publish (void)
{
    if(0 == link_ready_flag)
    {
        return;
    }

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

    // ~64 B + header, cheap; send every frame
    seekfree_assistant_oscilloscope_send(&link_oscope);

    // image is 22.6 KB: send at a lower rate, never from the 20 ms ISR
    if(++ link_div >= LINK_WIFI_FRAME_DIV)
    {
        link_div = 0;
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

// keep the translation unit non-empty when the link is disabled
void link_wifi_init (void)    { }
void link_wifi_publish (void) { }
uint8 link_wifi_ready (void)  { return 0; }
uint32 link_wifi_frames (void) { return 0; }

#endif
