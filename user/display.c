#include "display.h"
#include "board_config.h"
#include "image.h"

static uint8 display_mode = 1;              /* default: binary picture */
static uint8 display_blank[20][320];        /* black strip, used to clear the text bars */
static uint8 display_page_drawn = 0;        /* static pages are drawn only once */

/*-------------------------------------------------------------------------------------------------------------------
 * brief   screen init + show a welcome page
 *------------------------------------------------------------------------------------------------------------------*/
void display_init(void)
{
    uint16 i, j;

    /* IMPORTANT: direction must be set BEFORE init()
     * ips200_init() writes the panel MADCTL (0x36) register from this value.
     * Setting the direction afterwards only changes the library limits, not the panel. */
    ips200_set_dir(IPS200_CROSSWISE);       /* 320 x 240 */
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_full(RGB565_BLACK);

    for(i = 0; i < 20; i ++)
    {
        for(j = 0; j < 320; j ++)
        {
            display_blank[i][j] = 0;
        }
    }

    ips200_show_string(4, 60, "CAMERA TEST");
    ips200_show_string(4, 90, "waiting for frame");
}

void display_set_mode(uint8 mode)
{
    if(mode > 4)
    {
        mode = 0;
    }
    display_mode = mode;
    display_page_drawn = 0;
    ips200_full(RGB565_BLACK);
}

uint8 display_get_mode(void)
{
    return display_mode;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   clear one text bar (y = 0 or 220)
 *------------------------------------------------------------------------------------------------------------------*/
static void display_clear_bar(uint16 y)
{
    ips200_show_gray_image(0, y, (uint8 *)display_blank, 320, 20, 320, 20, 0);
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   draw mid line dots + lookahead marker on top of the picture
 *------------------------------------------------------------------------------------------------------------------*/
static void display_draw_overlay(void)
{
    uint16 i;
    uint16 x, y;
    uint16 dev;

    /* image centre reference line */
    x = DISP_IMG_X + (uint16)(CAM_W / 2) * DISP_IMG_W / CAM_W;
    ips200_draw_line(x, DISP_IMG_Y, x, DISP_IMG_Y + DISP_IMG_H - 1, RGB565_BLUE);

    /* mid line dots */
    for(i = IMG_ROI_TOP; i < CAM_H; i += 3)
    {
        if(image_edge_valid[i])
        {
            x = DISP_IMG_X + (uint16)image_mid_line[i] * DISP_IMG_W / CAM_W;
            y = DISP_IMG_Y + i * DISP_IMG_H / CAM_H;
            ips200_draw_point(x, y, RGB565_GREEN);
            ips200_draw_point(x + 1, y, RGB565_GREEN);
        }
    }

    /* lookahead row + deviation marker */
    if(image_edge_valid[IMG_LOOKAHEAD_ROW])
    {
        x = DISP_IMG_X + (uint16)image_mid_line[IMG_LOOKAHEAD_ROW] * DISP_IMG_W / CAM_W;
        y = DISP_IMG_Y + IMG_LOOKAHEAD_ROW * DISP_IMG_H / CAM_H;
        ips200_draw_line(x - 3, y, x + 3, y, RGB565_RED);
        ips200_draw_line(x, y - 3, x, y + 3, RGB565_RED);
    }

    /* deviation bar at the bottom of the picture */
    dev = (uint16)((image_deviation < 0) ? -image_deviation : image_deviation);
    if(dev > 40)
    {
        dev = 40;
    }
    x = DISP_IMG_X + (uint16)(CAM_W / 2) * DISP_IMG_W / CAM_W;
    y = DISP_IMG_Y + DISP_IMG_H - 2;
    if(image_deviation < 0)
    {
        ips200_draw_line(x - dev, y, x, y, RGB565_RED);
    }
    else
    {
        ips200_draw_line(x, y, x + dev, y, RGB565_RED);
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   refresh the whole frame
 *------------------------------------------------------------------------------------------------------------------*/
void display_frame(uint32 frame)
{
    uint8 threshold = (0 == display_mode) ? 0 : image_threshold;

    if(4 == display_mode)
    {
        /* pure screen test page: grid + text, no camera data at all */
        if(0 == display_page_drawn)
        {
            uint16 i;
            ips200_full(RGB565_BLUE);
            for(i = 0; i < 320; i += 40)
            {
                ips200_draw_line(i, 0, i, 239, RGB565_WHITE);
            }
            for(i = 0; i < 240; i += 40)
            {
                ips200_draw_line(0, i, 319, i, RGB565_WHITE);
            }
            ips200_set_color(RGB565_WHITE, RGB565_BLUE);
            ips200_show_string(30, 60,  "CAMERA DEMO");
            ips200_set_color(RGB565_RED, RGB565_BLUE);
            ips200_show_string(30, 90,  "SCREEN TEST");
            ips200_show_string(30, 115, "GRID OK ?");
            display_page_drawn = 1;
        }
        ips200_set_color(RGB565_WHITE, RGB565_BLUE);
        ips200_show_string(30, 160, "FRAME:");
        ips200_show_uint(94, 160, frame, 8);
        return;
    }

    if(3 == display_mode)
    {
        /* parameter page */
        ips200_full(RGB565_BLACK);
        ips200_set_color(RGB565_WHITE, RGB565_BLACK);
        ips200_show_string(4, 20,  "MODE  :");
        ips200_show_int(120, 20, display_mode, 1);
        ips200_show_string(4, 45,  "THRESH:");
        ips200_show_int(120, 45, image_threshold, 3);
        ips200_show_string(4, 70,  "DEV   :");
        ips200_show_int(120, 70, image_deviation, 4);
        ips200_show_string(4, 95,  "LOST  :");
        ips200_show_int(120, 95, image_lost_flag, 1);
        ips200_show_string(4, 120, "CROSS :");
        ips200_show_int(120, 120, image_cross_flag, 1);
        ips200_show_string(4, 145, "ISLAND:");
        ips200_show_int(120, 145, image_island_flag, 1);
        ips200_show_string(4, 170, "FRAME :");
        ips200_show_uint(120, 170, frame, 6);
        return;
    }

    /* picture */
    ips200_show_gray_image(DISP_IMG_X, DISP_IMG_Y, (uint8 *)mt9v03x_image,
                           CAM_W, CAM_H, DISP_IMG_W, DISP_IMG_H, threshold);

    if(display_mode >= 2)
    {
        display_draw_overlay();
    }

    /* text bars */
    display_clear_bar(0);
    display_clear_bar(220);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);

    ips200_show_string(2, 2, "M");
    ips200_show_int(18, 2, display_mode, 1);
    ips200_show_string(34, 2, "THR");
    ips200_show_int(66, 2, image_threshold, 3);
    ips200_show_string(102, 2, "DEV");
    ips200_show_int(134, 2, image_deviation, 4);
    ips200_show_string(174, 2, "FRM");
    ips200_show_uint(206, 2, frame, 6);

    if(image_lost_flag)
    {
        ips200_show_string(256, 2, "LOST");
    }
    else if(image_island_flag)
    {
        ips200_show_string(256, 2, "ISLE");
    }
    else if(image_cross_flag)
    {
        ips200_show_string(256, 2, "CROS");
    }

    ips200_show_string(2, 222, "K0 grey  K1 bin  K2 line  K3 info");
}
