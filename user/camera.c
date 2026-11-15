#include "camera.h"
#include "board_config.h"

/*-------------------------------------------------------------------------------------------------------------------
 * brief   camera init
 * return  0 = ok, 1 = failed
 *------------------------------------------------------------------------------------------------------------------*/
uint8 cam_init(void)
{
    return mt9v03x_init();
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   in-place orientation fix (no extra frame buffer needed)
 *------------------------------------------------------------------------------------------------------------------*/
static void camera_apply_orientation(void)
{
    uint8 h, w, t;
    uint8 *img = (uint8 *)mt9v03x_image;

#if CAM_ROTATE_180
    for(h = 0; h < (CAM_H / 2); h ++)
    {
        uint8 *row_a = img + h * CAM_W;
        uint8 *row_b = img + (CAM_H - 1 - h) * CAM_W;
        for(w = 0; w < CAM_W; w ++)
        {
            t = row_a[w];
            row_a[w] = row_b[CAM_W - 1 - w];
            row_b[CAM_W - 1 - w] = t;
        }
    }
#else
  #if CAM_MIRROR_X
    for(h = 0; h < CAM_H; h ++)
    {
        uint8 *row = img + h * CAM_W;
        for(w = 0; w < (CAM_W / 2); w ++)
        {
            t = row[w];
            row[w] = row[CAM_W - 1 - w];
            row[CAM_W - 1 - w] = t;
        }
    }
  #endif
  #if CAM_MIRROR_Y
    for(h = 0; h < (CAM_H / 2); h ++)
    {
        uint8 *row_a = img + h * CAM_W;
        uint8 *row_b = img + (CAM_H - 1 - h) * CAM_W;
        for(w = 0; w < CAM_W; w ++)
        {
            t = row_a[w];
            row_a[w] = row_b[w];
            row_b[w] = t;
        }
    }
  #endif
#endif
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   wait until a new frame is captured
 * return  1 = new frame ready (image array refreshed)
 *------------------------------------------------------------------------------------------------------------------*/
uint8 cam_wait_ready(void)
{
    if(mt9v03x_finish_flag)
    {
        mt9v03x_finish_flag = 0;
        camera_apply_orientation();
        return 1;
    }
    return 0;
}
