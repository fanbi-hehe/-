#include "zf_common_headfile.h"
#include "board_config.h"
#include "camera.h"
#include "image.h"
#include "display.h"
#include "control.h"

/* Camera + recognition + control demo
 *
 * uart 115200 commands (debug uart = UART0, P14_0/P14_1) :
 *   0..4 : view  grey / binary / binary+mid line / params / screen test
 *   d    : dump 16x12 brightness map + tracked edges of the current frame
 *   r    : start closed loop (motors ON)      <- car must be on the track!
 *   s    : stop (motors off)
 *   w/x  : base speed +5 / -5
 *   p    : print control status
 */

static int16 base_cmd = 40;                 /* counts per 10 ms */

/*-------------------------------------------------------------------------------------------------------------------
 * brief   dump a 16 x 12 brightness map + tracked edges (remote debugging)
 *------------------------------------------------------------------------------------------------------------------*/
static void debug_dump_image(void)
{
    uint8  r, c;
    uint16 y, x;
    uint16 y0, y1, x0, x1;
    uint32 sum;
    uint16 cnt;

    printf("IMG 16x12  0=dark F=bright\r\n");
    for(r = 0; r < 12; r ++)
    {
        printf("R%02d ", r);
        for(c = 0; c < 16; c ++)
        {
            y0 = (uint16)r * CAM_H / 12;
            y1 = (uint16)(r + 1) * CAM_H / 12;
            x0 = (uint16)c * CAM_W / 16;
            x1 = (uint16)(c + 1) * CAM_W / 16;
            sum = 0; cnt = 0;
            for(y = y0; y < y1; y ++)
            {
                for(x = x0; x < x1; x ++)
                {
                    sum += mt9v03x_image[y][x];
                    cnt ++;
                }
            }
            printf("%X", (uint8)(sum / cnt / 16));
        }
        printf("\r\n");
    }

    printf("EDGE thr=%d\r\n", (int)image_threshold);
    {
        const uint8 probe[9] = { 40, 50, 60, 70, 80, 90, 100, 110, 119 };
        uint8 i;
        for(i = 0; i < 9; i ++)
        {
            uint8 rr = probe[i];
            printf("  y=%3d l=%3d r=%3d mid=%3d valid=%d\r\n",
                   (int)rr, (int)image_left_edge[rr], (int)image_right_edge[rr],
                   (int)image_mid_line[rr], (int)image_edge_valid[rr]);
        }
    }
}

static void debug_print_status(uint32 frame)
{
    printf("ST f=%d thr=%d dev=%d lost=%d base=%d steer=%d spdL=%d spdR=%d outL=%d outR=%d run=%d fault=%d\r\n",
           (int)frame, (int)image_threshold, (int)image_deviation, (int)image_lost_flag,
           (int)control_get_base(), (int)control_get_steer(),
           (int)control_get_speed_l(), (int)control_get_speed_r(),
           (int)control_get_out_l(), (int)control_get_out_r(),
           (int)control_get_run(), (int)control_get_fault());
}

int core0_main(void)
{
    uint32 frame = 0;
    uint8  ch;

    clock_init();
    debug_init();

    printf("\r\n========================================\r\n");
    printf(" TC264&3CX V2.6  IMAGE + CONTROL\r\n");
    printf(" cmd: 0-4 view | d dump | r run | s stop\r\n");
    printf("      w/x speed +- | p status\r\n");
    printf("========================================\r\n");

    display_init();
    system_delay_ms(100);

    if(0 != cam_init())
    {
        printf("CAMERA INIT FAILED\r\n");
        ips200_show_string(4, 120, "CAMERA INIT FAILED");
        while(TRUE) { }
    }
    printf("camera ok\r\n");

    control_init();                         /* encoder + motor + 10 ms PIT */
    control_set_base(0);
    control_set_run(0);
    printf("control ready, motors are OFF (send r to run)\r\n");

    while(TRUE)
    {
        if(cam_wait_ready())
        {
            frame ++;

            image_process();

            if(0 == (frame % DISP_REFRESH_DIV))
            {
                display_frame(frame);
            }

            /* image -> control : steer from the deviation, stop when the road is lost */
            {
                int16 n = image_dev_norm;
                int32 scale;
                if(n < 0) { n = -n; }
                scale = 100 - (80 * (int32)n) / 100;        /* straight 100%, full bend 20% */
                if(scale < 40) { scale = 40; }

                control_set_steer(image_deviation);
                control_set_base(image_lost_flag ? 0 : (int16)((int32)base_cmd * scale / 100));
            }

            if(0 == (frame % 50))
            {
                debug_print_status(frame);
            }
        }

        if(debug_read_ring_buffer(&ch, 1))
        {
            if((ch >= '0') && (ch <= '4'))
            {
                display_set_mode(ch - '0');
                printf("view mode = %d\r\n", (int)(ch - '0'));
            }
            else if('d' == ch)
            {
                debug_dump_image();
            }
            else if('r' == ch)
            {
                control_set_base(base_cmd);
                control_set_run(1);
                printf("RUN base=%d\r\n", (int)base_cmd);
            }
            else if('s' == ch)
            {
                control_set_run(0);
                printf("STOP\r\n");
            }
            else if('w' == ch)
            {
                base_cmd += 5;
                if(base_cmd > 120) { base_cmd = 120; }
                printf("base=%d\r\n", (int)base_cmd);
            }
            else if('x' == ch)
            {
                base_cmd -= 5;
                if(base_cmd < 0) { base_cmd = 0; }
                printf("base=%d\r\n", (int)base_cmd);
            }
            else if('p' == ch)
            {
                debug_print_status(frame);
            }
        }
    }
}
