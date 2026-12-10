/*********************************************************************************************************************
* 文件名称          track_view
* 功能说明          把摄像头图像 + 扫线结果 + 参数显示到逐飞 2.0 寸 IPS200（240x320，SPI），竖屏
* 硬件平台          TC264D 逐飞主板 V2.6
*
* 显示模式（可随时切换，参照 tc264 工程 display_set_mode() 的思路）
*   MODE 0  灰度原图      —— 看原始画面/曝光
*   MODE 1  二值图        —— 调阈值（默认）
*   MODE 2  二值图+扫线    —— 左边界红 / 右边界蓝 / 中线绿 / 前瞻行黄 / 偏差点
*   MODE 3  参数页        —— 大字号列出阈值、偏差、路径状态、关键行中线
*
* 切换方式
*   S1 / S2 / S3 / S4     直接切到 MODE 0 / 1 / 2 / 3
*   调试串口 '0'~'3'      直接切到对应模式；'m' 循环切换
********************************************************************************************************************/

#ifndef _track_view_h_
#define _track_view_h_

#include "zf_common_headfile.h"
#include "code/track.h"

//====================================================显示布局（竖屏 240x320）===========================================
#define VIEW_IMG_X              (0)                     // 图像左上角 x
#define VIEW_IMG_Y              (24)                    // 图像左上角 y
#define VIEW_IMG_W              (240)                   // 显示宽（188 x 1.28，铺满屏宽）
#define VIEW_IMG_H              (153)                   // 显示高（120 x 1.275，等比）

#define VIEW_TEXT_Y             (185)                   // 参数面板起始行
#define VIEW_TEXT_LINE          22                      // 参数行间距

//====================================================显示模式========================================================
#define VIEW_MODE_GRAY          (0)                     // 灰度原图
#define VIEW_MODE_BINARY        (1)                     // 二值图
#define VIEW_MODE_SCAN          (2)                     // 二值图 + 扫线结果
#define VIEW_MODE_PARAM         (3)                     // 参数页
#define VIEW_MODE_NUM           (4)

#define VIEW_DEFAULT_MODE       (VIEW_MODE_BINARY)      // 上电默认模式
#define VIEW_REFRESH_DIV        (2)                     // 每 N 帧刷一次图像: 一帧刷屏约 20ms, 隔帧刷可把处理帧率从 30 提到 45+fps
#define VIEW_TEXT_DIV           (5)                     // 每 N 帧刷一次文字（文字比图像更费时）

//====================================================接口============================================================
void  track_view_init      (void);                      // 屏幕初始化 + 欢迎页
void  track_view_frame     (uint32 frame, uint32 fps);  // render one frame (called by the renderer core)
void  track_view_publish_frame (uint32 frame, uint32 fps); // CPU0: hand a frame to the renderer core
void  track_view_cpu1_init     (void);                     // CPU1: call once before the render loop
void  track_view_cpu1_task     (void);                     // CPU1: render when a new frame is pending

#ifndef TRACK_VIEW_ON_CPU1
#define TRACK_VIEW_ON_CPU1     (1)                         // 1 = render on CPU1, 0 = render on CPU0
#endif

/* CPU0 publishes, CPU1 renders. The object itself is defined in cpu1_main.c
 * so it lives in CPU1's local DSPR and the CPU1 polling loop stays local. */
typedef struct
{
    volatile uint32 seq;
    volatile uint32 frame;
    volatile uint32 fps;
} view_request_t;

extern view_request_t view_request;

void  track_view_message   (uint16 y, const char *str); // 在指定行打印一句提示

void  track_view_set_mode  (uint8 mode);                // 设置显示模式（越界回绕）
uint8 track_view_get_mode  (void);                      // 读当前模式
void  track_view_next_mode (int8 dir);                  // 循环切换：dir=+1 下一个, -1 上一个

void  track_view_key_poll     (void);                   // 1ms 中断里调用：把按键短按锁存成事件
uint8 track_view_take_key_event(void);                  // 主循环取按键事件 1~4 (S1~S4)，0 表示无
uint8 track_view_take_long_key_event(void);           // 主循环取长按事件 1~4 (S1~S4)，0 表示无

#endif
