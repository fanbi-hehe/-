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
*   1. Plug the module into the WIFI socket, rebuild in ADS
*   2. Assistant TCP server on 8080, then: python tools/wifi_relay.py
*      (relay on 8081 carries the text log; without it the car connects
*       straight to 8080 and the text channel stays off)
*
* Sends: 16-channel oscilloscope + camera image (every N vision frames),
*        plus the 0x30 text mirror of printf when the PC relay is in use.
* Receives: 8-channel live tuning (base/Kd/Kt/Kff/slew/lookahead/curv_ff, ch7 free)
*        and ANY serial command byte (see cpu0_main.c), except 'c' (calibration).
*        '@' toggles the text channel itself.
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
#define LINK_WIFI_OVERLAY           (1)             // 上电默认: 1 = 发叠加(边线/中线/开口带/前瞻行), 0 = 只发原始灰度图
                                                    // 运行期用串口 = 切换(2026-12-03): 现场看用 1, 录分析视频用 0
                                                    // 0 = raw grayscale image only (offline video analysis)
                                                    // 2026-12-03 元素上车阶段设 1: 只有开了叠加，录像里才看得到环岛补线/中线来源
#define LINK_WIFI_OSC_CH            (16)
/* 示波器通道布局:
 *   1 = 直道/转向诊断 (2026-12-04, 查高速直道摆: 输入->增益->命令->执行)
 *   0 = 环岛诊断 (V5.16 旧布局) */
#define LINK_WIFI_OSC_MAP       (1)
#define LINK_WIFI_RELAY_PORT        "8081"          // PC relay tools/wifi_relay.py; falls back to TARGET_PORT
#define LINK_WIFI_TEXT_ENABLE       (1)             // mirror printf into the 0x30 text channel (relay only)
#define LINK_WIFI_TEXT_RING         (2048)          // text ring bytes
#define LINK_WIFI_TEXT_CHUNK        (512)           // max payload per 0x30 packet
#define LINK_WIFI_TEXT_BUDGET       (1536)          // max text bytes per vision frame
#define LINK_WIFI_TEXT_HOLD         (1024)          // backlog above this holds the image one round
#define LINK_WIFI_CMD_RING          (16)           // WiFi command ring (bytes, power of 2 not required)
#define LINK_WIFI_CMD_BLOCK_CALIB   (1)            // 1 = 'c' (wheel calibration) stays serial-only
#define LINK_WIFI_HB_MS             (1000U)         // car-clock heartbeat period

void   link_wifi_cpu1_init (void);   // CPU1: call once before the CPU1 loop
void   link_wifi_cpu1_task (void);   // CPU1: call from the CPU1 loop
uint8  link_wifi_ready     (void);   // CPU1 owns the flag, CPU0 may read it for status
uint32 link_wifi_frames    (void);
void   link_wifi_set_overlay (uint8 on);   // 运行期切叠加: 1 = 带线, 0 = 原图
uint8  link_wifi_get_overlay (void);

void   link_text_putc (uint8 ch);   // printf mirror; ring only, never touches SPI
uint8  link_wifi_cmd_pop (uint8 *ch);   // CPU0: pop one queued WiFi command byte

#endif
