/*********************************************************************************************************************
* link_wifi.h
* Debug link: Seekfree high-speed WIFI SPI module + Seekfree Assistant (PC).
*
* Runs on CPU1, next to the display: CPU1 already reads mt9v03x_image and the
* track_* globals over SRI for rendering, so the WiFi link reuses the same
* frame snapshot and never blocks the CPU0 vision loop.
*
* Default OFF. To use:
*   1. Plug the module into the WIFI socket, set LINK_WIFI_ENABLE = 1
*   2. Fill SSID / PASS / target IP / port from the module manual
*      (default 192.168.2.37:8080, the PC running Seekfree Assistant)
*   3. Rebuild in ADS, open Seekfree Assistant, connect TCP
*
* Sends: 16-channel oscilloscope + camera image (every N vision frames).
* Never drives the car; run/stop stays on UART and keys.
********************************************************************************************************************/
#ifndef _LINK_WIFI_H_
#define _LINK_WIFI_H_

#include "zf_common_typedef.h"

#define LINK_WIFI_ENABLE            (0)             // 0 = off
#define LINK_WIFI_SSID              "seekfree"      // from the module manual
#define LINK_WIFI_PASS              "12345678"      // from the module manual
#define LINK_WIFI_TARGET_IP         "192.168.2.37"  // PC running Seekfree Assistant
#define LINK_WIFI_TARGET_PORT       "8080"
#define LINK_WIFI_LOCAL_PORT        "6666"
#define LINK_WIFI_FRAME_DIV         (4)             // send 1 image per N vision frames
#define LINK_WIFI_OSC_CH            (16)

void   link_wifi_cpu1_init (void);   // CPU1: call once before the CPU1 loop
void   link_wifi_cpu1_task (void);   // CPU1: call from the CPU1 loop
uint8  link_wifi_ready     (void);   // CPU1 owns the flag, CPU0 may read it for status
uint32 link_wifi_frames    (void);

#endif
