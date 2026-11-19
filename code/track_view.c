/*********************************************************************************************************************
* 文件名称          track_view
* 功能说明          摄像头图像 + 扫线结果 + 参数，显示到逐飞 2.0 寸 IPS200（竖屏 240x320）
* 硬件平台          TC264D 逐飞主板 V2.6
*
* 显示模式（参照 tc264 工程 display_set_mode() 的思路）
*   MODE 0  灰度原图
*   MODE 1  二值图（默认）
*   MODE 2  二值图 + 扫线结果（左边界红 / 右边界蓝 / 中线绿 / 前瞻行黄 / 偏差条）
*   MODE 3  参数页（整屏文字）
*
* 切换：S1~S4 -> MODE 0~3；调试串口 '0'~'3' 直接选，'m' 循环
*
* 两条硬约束（踩过坑）
*   1. 一行文字宽度：起始 x=4、8x16 字体，最多 (240-4)/8 = 29 个字符；
*      超了就会在 zf_device_ips200.c 的 ips200_set_region() 断言（x2 < 240）处卡死。
*   2. 画点坐标必须做范围检查：x-3 在 x<3 时会下溢成 65533，同样撞断言。
********************************************************************************************************************/

#include "code/track_view.h"
#include "code/control.h"

static uint8 view_mode     = VIEW_DEFAULT_MODE;             // 当前显示模式
static uint8 view_div_cnt  = 0;                             // 图像刷新分频
//------------------------------- V3: 跨核发布（CPU0 生产, CPU1 显示）-------------------------------
volatile uint32 view_pub_seq   = 0;
volatile uint32 view_pub_frame = 0;
volatile uint32 view_pub_fps   = 0;

static uint8 view_text_cnt = 0;                             // 文字刷新分频

// 按键短按事件锁存：key_scanner() 的 KEY_SHORT_PRESS 只维持一个扫描周期（1ms），
// 主循环是 30Hz 轮询会漏掉，所以在 1ms 中断里锁存成事件，主循环再来取。
static volatile uint8 view_key_event = 0;
static volatile uint8 view_key_long_event = 0;
static uint8          view_key_armed[KEY_NUMBER];     // 每个键是否已经松开过（防上电误触发）

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按键扫描（在 1ms 中断里调用）
// 备注信息     key_scanner() 的 KEY_SHORT_PRESS / KEY_LONG_PRESS 都只维持一个扫描周期（1ms），
//              主循环 30Hz 轮询会漏掉，所以在这里锁存成事件：
//                短按 1~4 -> view_key_event      （S1~S4 切显示模式）
//                长按 1~4 -> view_key_long_event  （S1 发车 / S2 停车）
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按键扫描（在 1ms 中断里调用）
// 备注信息     key_scanner() 的 KEY_SHORT_PRESS / KEY_LONG_PRESS 都只维持一个扫描周期（1ms），
//              主循环 30Hz 轮询会漏掉，所以在这里锁存成事件：
//                短按 1~4 -> view_key_event      （S1~S4 切显示模式）
//                长按 1~4 -> view_key_long_event  （S1 发车 / S2 停车 / S3 加速 / S4 减速）
//              另外每个键必须先"松开过一次"才允许产生事件：按键脚悬空或者焊死接地时，
//              上电就一直读到按下，长按会在 1 秒后自动触发发车（车自己就跑起来了）。
//-------------------------------------------------------------------------------------------------------------------
void track_view_key_poll (void)
{
    uint8 i;

    for(i = 0; i < KEY_NUMBER; i ++)
    {
        key_state_enum state = key_get_state((key_index_enum)i);

        if(KEY_RELEASE == state)                    // 松开: 允许这个键以后产生事件
        {
            view_key_armed[i] = 1;
            continue;
        }
        if(0 == view_key_armed[i])                  // 上电到现在还没松开过, 不认这次按键
        {
            continue;
        }

        if(KEY_LONG_PRESS == state)
        {
            view_key_long_event = (uint8)(i + 1);   // 0 表示没有事件
            key_clear_state((key_index_enum)i);
        }
        else if(KEY_SHORT_PRESS == state)
        {
            view_key_event = (uint8)(i + 1);
            key_clear_state((key_index_enum)i);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取长按事件（取完自动清零）
// 返回参数     uint8           1~4 对应 S1~S4 的长按，0 表示没有事件
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_take_long_key_event (void)
{
    uint8 event = view_key_long_event;

    view_key_long_event = 0;
    return event;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     取按键事件（取完自动清零）
// 返回参数     uint8           1~4 对应 S1~S4 的短按，0 表示没有事件
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_take_key_event (void)
{
    uint8 event = view_key_event;

    view_key_event = 0;
    return event;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     屏幕初始化
// 备注信息     方向必须在 init 之前设置！ips200_init() 会按当前显示方向写面板的 MADCTL(0x36) 寄存器，
//              在 init 之后再调 set_dir 只会改库里的宽高限制，不会改面板，结果是"坐标系横了、画面还是竖的"。
//-------------------------------------------------------------------------------------------------------------------
void track_view_init (void)
{
    ips200_set_dir(IPS200_PORTAIT);                         // 竖屏 240x320
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_full(RGB565_BLACK);

    ips200_show_string(8, 90,  "TC264 + MT9V03X");
    ips200_show_string(8, 115, "track detection");
    ips200_show_string(8, 145, "waiting frame...");
    ips200_show_string(8, 230, "S1 grey  S2 bin");
    ips200_show_string(8, 252, "S3 scan  S4 param");

    view_mode     = VIEW_DEFAULT_MODE;
    view_div_cnt  = 0;
    view_text_cnt = VIEW_TEXT_DIV - 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     在指定行打印一句提示（初始化阶段的进度显示用）
// 参数说明     y               行坐标
// 参数说明     str             字符串（只能是英文/数字，库自带字库没有汉字；长度别超过 29 个字符）
//-------------------------------------------------------------------------------------------------------------------
void track_view_message (uint16 y, const char *str)
{
    ips200_show_string(8, y, str);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置显示模式
// 参数说明     mode            VIEW_MODE_xxx，越界回绕到 0
// 备注信息     切模式会整屏清一次，避免上一种模式的文字/图残留在屏上
//-------------------------------------------------------------------------------------------------------------------
void track_view_set_mode (uint8 mode)
{
    if(mode >= VIEW_MODE_NUM)
    {
        mode = 0;
    }
    view_mode     = mode;
    view_div_cnt  = 0;
    view_text_cnt = VIEW_TEXT_DIV - 1;                      // 下一帧立即重画文字
    ips200_full(RGB565_BLACK);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     读当前显示模式
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_get_mode (void)
{
    return view_mode;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     循环切换显示模式
// 参数说明     dir             +1 下一个, -1 上一个
//-------------------------------------------------------------------------------------------------------------------
void track_view_next_mode (int8 dir)
{
    int8 m = (int8)view_mode + dir;

    if(m < 0)
    {
        m = VIEW_MODE_NUM - 1;
    }
    if(m >= VIEW_MODE_NUM)
    {
        m = 0;
    }
    track_view_set_mode((uint8)m);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     图像坐标 -> 屏幕坐标
//-------------------------------------------------------------------------------------------------------------------
static uint16 view_sx (uint8 x)
{
    return (uint16)(VIEW_IMG_X + (uint16)x * VIEW_IMG_W / TRACK_W);
}

static uint16 view_sy (uint8 y)
{
    return (uint16)(VIEW_IMG_Y + (uint16)y * VIEW_IMG_H / TRACK_H);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     带范围检查的画点
// 参数说明     x, y            屏幕坐标（有符号，负数/越界直接丢弃）
// 备注信息     叠加层里有 x-3、x-16 这种运算, 边缘行会算出负数；
//              直接转 uint16 会变成 65533 之类的大数, 撞上 ips200_set_region() 的断言
//-------------------------------------------------------------------------------------------------------------------
static void view_point_safe (int16 x, int16 y, uint16 color)
{
    if((x < 0) || (y < 0))
    {
        return;
    }
    if((x >= ips200_width_max) || (y >= ips200_height_max))
    {
        return;
    }
    ips200_draw_point((uint16)x, (uint16)y, color);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     画标题行
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_title (uint32 fps)
{
    char line[64];

    sprintf(line, "M%u MT9V03X 188x120 FPS%3u ", (unsigned)view_mode, (unsigned)fps);   // 25 字符
    ips200_show_string(4, 4, line);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     参数面板（图像下方 6 行, 每行不超过 26 字符）
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     参数面板（图像下方 6 行, 每行不超过 26 字符）
// 备注信息     闭环调试主要看这几项：BASE(软启动后的基础速度) / STEER(差速) / SPD(实测轮速) / DUT(占空比)
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_params (uint32 frame, uint32 fps)
{
    uint16 y = VIEW_TEXT_Y;
    char   line[64];

    (void)frame;

    sprintf(line, "M%u THR%3u ST%u T%3d ", (unsigned)view_mode, (unsigned)track_threshold,
            (unsigned)control_get_state(), (int)control_get_run_left_s());
    ips200_show_string(4, y, line);

    y += VIEW_TEXT_LINE;
    sprintf(line, "BASE%3d STEER%4d ", (int)control_get_base_out(), (int)control_get_steer());
    ips200_show_string(4, y, line);

    y += VIEW_TEXT_LINE;
    sprintf(line, "SPD%4d/%4d ", (int)control_get_speed_l(), (int)control_get_speed_r());
    ips200_show_string(4, y, line);

    y += VIEW_TEXT_LINE;
    sprintf(line, "DUT%5d/%5d ", (int)control_get_duty_l(), (int)control_get_duty_r());
    ips200_show_string(4, y, line);

    y += VIEW_TEXT_LINE;
    sprintf(line, "DEV%4d NRM%4d TRD%3d ", (int)track_dev, (int)track_dev_norm, (int)track_trend);
    ips200_show_string(4, y, line);

    y += VIEW_TEXT_LINE;
    sprintf(line, "FL L%u C%u I%u N%u O%u  ", (unsigned)track_lost_flag, (unsigned)track_cross_flag,
            (unsigned)track_island_flag, (unsigned)track_narrow_flag, (unsigned)track_overexposed);
    ips200_show_string(4, y, line);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     扫线结果叠加层
// 备注信息     左边界红、右边界蓝、中线绿；外推行（valid=0）画灰色，便于区分"真找到的"和"补出来的"；
//              前瞻行黄色虚线 + 白色十字；图像底部画一个偏差点
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_scan (void)
{
    uint16 i;
    int16  x, y;
    int16  dev;

    for(i = TRACK_ROI_TOP; i < TRACK_H; i += 2)
    {
        uint16 color_l = (0 != track_edge_valid[i]) ? RGB565_RED  : RGB565_GRAY;
        uint16 color_r = (0 != track_edge_valid[i]) ? RGB565_BLUE : RGB565_GRAY;

        y = (int16)view_sy((uint8)i);
        view_point_safe((int16)view_sx(track_left[i]),      y, color_l);
        view_point_safe((int16)view_sx(track_right[i]),     y, color_r);
        view_point_safe((int16)view_sx(track_mid_fixed[i]), y, RGB565_GREEN);
    }

    // 前瞻行：黄色虚线
    y = (int16)view_sy(track_lookahead_row);
    for(i = 0; i < VIEW_IMG_W; i += 6)
    {
        view_point_safe((int16)(VIEW_IMG_X + i), y, RGB565_YELLOW);
    }

    // 前瞻行上的中线位置：白色十字
    x = (int16)view_sx(track_mid_fixed[track_lookahead_row]);
    view_point_safe((int16)(x - 3), (int16)(y - 3), RGB565_WHITE);
    view_point_safe((int16)(x + 3), (int16)(y - 3), RGB565_WHITE);
    view_point_safe((int16)(x - 3), (int16)(y + 3), RGB565_WHITE);
    view_point_safe((int16)(x + 3), (int16)(y + 3), RGB565_WHITE);

    // 图像底部：偏差指示点
    dev = track_dev;
    if(dev >  90) { dev =  90; }
    if(dev < -90) { dev = -90; }

    y = (int16)(VIEW_IMG_Y + VIEW_IMG_H - 2);
    x = (int16)view_sx((uint8)(TRACK_W / 2));
    view_point_safe((int16)(x + dev * VIEW_IMG_W / TRACK_W), y, RGB565_RED);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     参数页（整屏，MODE 3）
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_param_page (uint32 frame, uint32 fps)
{
    uint16 y = 8;
    char   line[64];

    sprintf(line, "MODE %u  PARAM   ", (unsigned)view_mode);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "THR %3u   MEAN %3u   ", (unsigned)track_threshold, (unsigned)track_mean);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "OVER %u    DARK %3u%%  ", (unsigned)track_overexposed, (unsigned)track_dark_pct);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "DEV %4d   NRM %4d ", (int)track_dev, (int)track_dev_norm);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "TRD %4d   LA %3u    ", (int)track_trend, (unsigned)track_lookahead_row);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "LOST %u  CROSS %u    ", (unsigned)track_lost_flag, (unsigned)track_cross_flag);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "ISLE %u  NARROW %u   ", (unsigned)track_island_flag, (unsigned)track_narrow_flag);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "FRAME %5u  FPS %3u ", (unsigned)frame, (unsigned)fps);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "MID119 %3u  MID70 %3u ", (unsigned)track_mid_fixed[TRACK_H - 1], (unsigned)track_mid_fixed[70]);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "L70 %3u  R70 %3u      ", (unsigned)track_left[70], (unsigned)track_right[70]);
    ips200_show_string(4, y, line);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     刷一帧
// 参数说明     frame           帧号
// 参数说明     fps             实时帧率
// 备注信息     图像每帧刷（MODE 3 除外），文字每 VIEW_TEXT_DIV 帧刷一次
//-------------------------------------------------------------------------------------------------------------------
void track_view_frame (uint32 frame, uint32 fps)
{
    uint8 draw_text = 0;

    view_div_cnt ++;
    if(view_div_cnt < VIEW_REFRESH_DIV)
    {
        return;
    }
    view_div_cnt = 0;

    view_text_cnt ++;
    if(view_text_cnt >= VIEW_TEXT_DIV)
    {
        view_text_cnt = 0;
        draw_text     = 1;
    }

    //-------------------------------------------------- 参数页 ----------------------------------------------------
    if(VIEW_MODE_PARAM == view_mode)
    {
        if(draw_text)
        {
            view_draw_param_page(frame, fps);
        }
        return;
    }

    //-------------------------------------------------- 图像 ------------------------------------------------------
    ips200_show_gray_image(VIEW_IMG_X, VIEW_IMG_Y, (uint8 *)mt9v03x_image,
                           TRACK_W, TRACK_H, VIEW_IMG_W, VIEW_IMG_H,
                           (VIEW_MODE_GRAY == view_mode) ? 0 : track_threshold);

    if(VIEW_MODE_SCAN == view_mode)
    {
        view_draw_scan();
    }

    //-------------------------------------------------- 标题 + 参数 ------------------------------------------------
    if(draw_text)
    {
        view_draw_title(fps);
        view_draw_params(frame, fps);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     V3: CPU0 发布最新帧号/帧率（不碰屏幕）
//-------------------------------------------------------------------------------------------------------------------
void track_view_publish (uint32 frame, uint32 fps)
{
    view_pub_frame = frame;
    view_pub_fps   = fps;
    view_pub_seq ++;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     V3: CPU1 主循环调用，有新帧才刷屏
//-------------------------------------------------------------------------------------------------------------------
void track_view_cpu1_loop (void)
{
    static uint32 last_seq = 0;

    if(view_pub_seq == last_seq)
    {
        return;
    }
    last_seq = view_pub_seq;

    track_view_frame(view_pub_frame, view_pub_fps);
}