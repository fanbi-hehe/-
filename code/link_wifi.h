/*********************************************************************************************************************
* link_wifi.h
* Debug link: Seekfree high-speed WIFI SPI module + Seekfree Assistant (PC).
*
* Runs on CPU1, next to the display: CPU1 already reads mt9v03x_image and the
* track_* globals over SRI for rendering, so the WiFi link reuses the same
* frame snapshot and never blocks the CPU0 vision loop.
*
* Enabled 2026-12-03 for this laptop's own mobile hotspot:
*   SSID "haizai" / PASS "12345678" / PC 192.168.137.1:8080 (Seekfree Assistant).
*   Boot order matters: hotspot on and the Assistant TCP server listening BEFORE
*   the car powers up; socket_connect() is not retried at run time, so a late
*   server needs a car reset.
* To use:
*   1. Plug the module into the WIFI socket
*   2. Rebuild in ADS, start the Assistant TCP server on port 8080
*
* Sends: 16-channel oscilloscope + camera image (every N vision frames).
* Receives: 8-channel live tuning (base/Kd/Kt/Kff/slew/lookahead/curv_ff, ch7 free).
* Never drives the car; run/stop stays on UART and keys.
********************************************************************************************************************/
#ifndef _LINK_WIFI_H_
#define _LINK_WIFI_H_

#include "zf_common_typedef.h"

#define LINK_WIFI_ENABLE            (1)             // 1 = on (PC mobile hotspot link)
#define LINK_WIFI_SSID              "haizai"        // PC mobile hotspot (this laptop)
#define LINK_WIFI_PASS              "12345678"      // PC mobile hotspot password
#define LINK_WIFI_TARGET_IP         "192.168.137.1" // PC ip on its own hotspot (192.168.137.1)
#define LINK_WIFI_TARGET_PORT       "8080"
#define LINK_WIFI_LOCAL_PORT        "6666"
#define LINK_WIFI_FRAME_DIV         (4)             // send 1 image per N vision frames
#define LINK_WIFI_OVERLAY           (0)             // 1 = PC draws edges/mid/band/lookahead over the image
                                                    // 0 = raw grayscale image only (offline video analysis)
#define LINK_WIFI_OSC_CH            (16)

void   link_wifi_cpu1_init (void);   // CPU1: call once before the CPU1 loop
void   link_wifi_cpu1_task (void);   // CPU1: call from the CPU1 loop
uint8  link_wifi_ready     (void);   // CPU1 owns the flag, CPU0 may read it for status
uint32 link_wifi_frames    (void);

#endif
