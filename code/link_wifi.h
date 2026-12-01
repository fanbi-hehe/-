/*********************************************************************************************************************
* link_wifi.h
* Debug link: Seekfree high-speed WIFI SPI module + Seekfree Assistant (PC).
*
* Default OFF. To use:
*   1. Plug the module into the WIFI socket, set LINK_WIFI_ENABLE = 1
*   2. Fill SSID / PASS / target IP / port from the module manual
*      (the module joins the PC's network, or the PC connects to the module AP
*       and uses the static IP the module expects, default 192.168.2.37:8080)
*   3. Rebuild in ADS, open Seekfree Assistant, connect TCP
*
* This file only sends: 16-channel oscilloscope + camera image (every N frames).
* It never drives the car; run/stop stays on UART and keys.
********************************************************************************************************************/
#ifndef _LINK_WIFI_H_
#define _LINK_WIFI_H_

#include "zf_common_typedef.h"

#define LINK_WIFI_ENABLE            (0)             // 0 = off (no code compiled in main loop)
#define LINK_WIFI_SSID              "seekfree"      // from the module manual
#define LINK_WIFI_PASS              "12345678"      // from the module manual
#define LINK_WIFI_TARGET_IP         "192.168.2.37"  // PC running Seekfree Assistant
#define LINK_WIFI_TARGET_PORT       "8080"
#define LINK_WIFI_LOCAL_PORT        "6666"
#define LINK_WIFI_FRAME_DIV         (4)             // send 1 image per N vision frames
#define LINK_WIFI_OSC_CH            (16)

void   link_wifi_init    (void);    // call once after camera init, before main loop
void   link_wifi_publish (void);    // call once per processed frame
uint8  link_wifi_ready   (void);
uint32 link_wifi_frames  (void);

#endif
