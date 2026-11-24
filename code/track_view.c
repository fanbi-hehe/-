/*********************************************************************************************************************
* Legacy comment omitted after encoding cleanup.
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
*
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
* Legacy comment omitted after encoding cleanup.
********************************************************************************************************************/

#include "code/track_view.h"
#include "code/control.h"
#include "code/element.h"

static uint8 view_mode     = VIEW_DEFAULT_MODE;             // Legacy comment omitted after encoding cleanup.
static uint8 view_div_cnt  = 0;                             // Legacy comment omitted after encoding cleanup.
static uint8 view_text_cnt = 0;                             // Legacy comment omitted after encoding cleanup.

// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
static volatile uint8 view_key_event = 0;
static volatile uint8 view_key_long_event = 0;
static uint8          view_key_armed[KEY_NUMBER];     // Legacy comment omitted after encoding cleanup.

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
void track_view_key_poll (void)
{
    uint8 i;

    for(i = 0; i < KEY_NUMBER; i ++)
    {
        key_state_enum state = key_get_state((key_index_enum)i);

        if(KEY_RELEASE == state)                    // Legacy comment omitted after encoding cleanup.
        {
            view_key_armed[i] = 1;
            continue;
        }
        if(0 == view_key_armed[i])                  // Legacy comment omitted after encoding cleanup.
        {
            continue;
        }

        if(KEY_LONG_PRESS == state)
        {
            view_key_long_event = (uint8)(i + 1);   // Legacy comment omitted after encoding cleanup.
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
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_take_long_key_event (void)
{
    uint8 event = view_key_long_event;

    view_key_long_event = 0;
    return event;
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_take_key_event (void)
{
    uint8 event = view_key_event;

    view_key_event = 0;
    return event;
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
void track_view_init (void)
{
    ips200_set_dir(IPS200_PORTAIT);                         // Legacy comment omitted after encoding cleanup.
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
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
void track_view_message (uint16 y, const char *str)
{
    ips200_show_string(8, y, str);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
void track_view_set_mode (uint8 mode)
{
    if(mode >= VIEW_MODE_NUM)
    {
        mode = 0;
    }
    view_mode     = mode;
    view_div_cnt  = 0;
    view_text_cnt = VIEW_TEXT_DIV - 1;                      // Legacy comment omitted after encoding cleanup.
    ips200_full(RGB565_BLACK);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
uint8 track_view_get_mode (void)
{
    return view_mode;
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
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
// Legacy comment omitted after encoding cleanup.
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
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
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
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_title (uint32 fps)
{
    char line[64];

    sprintf(line, "M%u MT9V03X 188x120 FPS%3u ", (unsigned)view_mode, (unsigned)fps);   // Legacy comment omitted after encoding cleanup.
    ips200_show_string(4, 4, line);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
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
    sprintf(line, "BASE%3d RAT%5d C%u I%u ", (int)control_get_base_out(),
            (int)control_get_turn_milli(), (unsigned)element_get_cross_state(),
            (unsigned)element_get_island_state());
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
    sprintf(line, "P%u H%4lu C%3u W%2u S%d F%u ", (unsigned)track_path_state,
            (unsigned long)track_path_hold_ms, (unsigned)track_path_confidence,
            (unsigned)track_whiteout_rows, (int)track_whiteout_follow_side,
            (unsigned)control_get_fault());
    ips200_show_string(4, y, line);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
//-------------------------------------------------------------------------------------------------------------------
static void view_draw_scan (void)
{
    uint16 i;
    int16  x, y;
    int16  dev;

    for(i = TRACK_ROI_TOP; i < TRACK_H; i += 2)
    {
        uint16 color_l = (TRACK_EDGE_MEASURED == track_left_src[i]) ? RGB565_RED : RGB565_GRAY;
        uint16 color_r = (TRACK_EDGE_MEASURED == track_right_src[i]) ? RGB565_BLUE : RGB565_GRAY;
        uint16 color_m = RGB565_GRAY;

        if(TRACK_MID_BOTH_MEASURED == track_mid_src[i]) { color_m = RGB565_GREEN; }
        else if(TRACK_MID_SINGLE_ESTIMATED == track_mid_src[i]) { color_m = RGB565_YELLOW; }

        y = (int16)view_sy((uint8)i);
        view_point_safe((int16)view_sx(track_left[i]),      y, color_l);
        view_point_safe((int16)view_sx(track_right[i]),     y, color_r);
        view_point_safe((int16)view_sx(track_mid_fixed[i]), y, color_m);
    }

    if(element_guidance.active && element_guidance.path_valid &&
       (ELEMENT_ROUNDABOUT == element_guidance.type))
    {
        for(i = TRACK_LOOKAHEAD_MIN; i < TRACK_H; i += 2)
        {
            view_point_safe((int16)view_sx(element_path_mid[i]),
                            (int16)view_sy((uint8)i), RGB565_CYAN);
        }
    }

    // Legacy comment omitted after encoding cleanup.
    y = (int16)view_sy(track_lookahead_row);
    for(i = 0; i < VIEW_IMG_W; i += 6)
    {
        view_point_safe((int16)(VIEW_IMG_X + i), y, RGB565_YELLOW);
    }

    // Legacy comment omitted after encoding cleanup.
    x = (int16)view_sx((element_guidance.active && element_guidance.path_valid &&
                        (ELEMENT_ROUNDABOUT == element_guidance.type)) ?
                       element_path_mid[track_lookahead_row] : track_mid_fixed[track_lookahead_row]);
    view_point_safe((int16)(x - 3), (int16)(y - 3), RGB565_WHITE);
    view_point_safe((int16)(x + 3), (int16)(y - 3), RGB565_WHITE);
    view_point_safe((int16)(x - 3), (int16)(y + 3), RGB565_WHITE);
    view_point_safe((int16)(x + 3), (int16)(y + 3), RGB565_WHITE);

    // Legacy comment omitted after encoding cleanup.
    dev = (element_guidance.active && element_guidance.path_valid) ?
          element_guidance.dev : track_dev;
    if(dev >  90) { dev =  90; }
    if(dev < -90) { dev = -90; }

    y = (int16)(VIEW_IMG_Y + VIEW_IMG_H - 2);
    x = (int16)view_sx((uint8)(TRACK_W / 2));
    view_point_safe((int16)(x + dev * VIEW_IMG_W / TRACK_W), y, RGB565_RED);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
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

    sprintf(line, "TRD%4d LA%3u A%u L%u ", (int)track_trend,
            (unsigned)track_lookahead_row, (unsigned)control_get_auto_lookahead(),
            (unsigned)control_get_limit_reason());
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "PATH %u HOLD %lu ", (unsigned)track_path_state, (unsigned long)track_path_hold_ms);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "CONF %u WHITE %u SIDE%d ", (unsigned)track_path_confidence,
            (unsigned)track_whiteout_rows, (int)track_whiteout_follow_side);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "FRAME %5u  FPS %3u ", (unsigned)frame, (unsigned)fps);
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "C%u/%3u I%u/%3u D%d ", (unsigned)element_get_cross_state(),
            (unsigned)element_get_cross_confidence(), (unsigned)element_get_island_state(),
            (unsigned)element_get_island_confidence(), (int)element_get_island_direction());
    ips200_show_string(4, y, line);            y += 24;

    sprintf(line, "EN%u/%u F%d A%u/%u X%u ", (unsigned)element_get_cross_enabled(),
            (unsigned)element_get_island_enabled(), (int)element_get_forced_island_direction(),
            (unsigned)element_observation.active_type, (unsigned)element_observation.active_state,
            (unsigned)element_observation.exit_reason);
    ips200_show_string(4, y, line);
}

//-------------------------------------------------------------------------------------------------------------------
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
// Legacy comment omitted after encoding cleanup.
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

    // Legacy comment omitted after encoding cleanup.
    if(VIEW_MODE_PARAM == view_mode)
    {
        if(draw_text)
        {
            view_draw_param_page(frame, fps);
        }
        return;
    }

    // Legacy comment omitted after encoding cleanup.
    ips200_show_gray_image(VIEW_IMG_X, VIEW_IMG_Y, (uint8 *)mt9v03x_image,
                           TRACK_W, TRACK_H, VIEW_IMG_W, VIEW_IMG_H,
                           (VIEW_MODE_GRAY == view_mode) ? 0 : track_threshold);

    if(VIEW_MODE_SCAN == view_mode)
    {
        view_draw_scan();
    }

    // Legacy comment omitted after encoding cleanup.
    if(draw_text)
    {
        view_draw_title(fps);
        view_draw_params(frame, fps);
    }
}
