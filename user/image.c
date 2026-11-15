#include "image.h"
#include "board_config.h"

uint8 image_threshold     = 0;
int16 image_deviation     = 0;
uint8 image_left_edge[CAM_H];
uint8 image_right_edge[CAM_H];
uint8 image_mid_line[CAM_H];
uint8 image_edge_valid[CAM_H];
uint8 image_lost_flag     = 0;
int16 image_dev_norm      = 0;
uint8 image_half_width[CAM_H];
uint8 image_mid_fixed[CAM_H];
uint8 image_cross_flag    = 0;
uint8 image_island_flag   = 0;

static uint16 image_hist[256];

/*-------------------------------------------------------------------------------------------------------------------
 * brief   otsu threshold over the ROI rows (float is fine, TC264 has an FPU)
 *------------------------------------------------------------------------------------------------------------------*/
static void image_otsu(void)
{
    uint16 y, x, t;
    uint32 total = 0;
    float  sum = 0.0f, sum_b = 0.0f, w_b = 0.0f, w_f = 0.0f;
    float  m_b, m_f, between, best = -1.0f;
    uint8  best_thr = 100;
    uint8 *img = (uint8 *)mt9v03x_image;

    for(t = 0; t < 256; t ++)
    {
        image_hist[t] = 0;
    }
    for(y = IMG_ROI_TOP; y < CAM_H; y ++)
    {
        for(x = 0; x < CAM_W; x ++)
        {
            image_hist[img[y * CAM_W + x]] ++;
        }
    }
    for(t = 0; t < 256; t ++)
    {
        total += image_hist[t];
        sum   += (float)t * (float)image_hist[t];
    }
    for(t = 0; t < 256; t ++)
    {
        w_b += (float)image_hist[t];
        if(w_b <= 0.0f)
        {
            continue;
        }
        w_f = (float)total - w_b;
        if(w_f <= 0.0f)
        {
            break;
        }
        sum_b += (float)t * (float)image_hist[t];
        m_b = sum_b / w_b;
        m_f = (sum - sum_b) / w_f;
        between = w_b * w_f * (m_b - m_f) * (m_b - m_f);
        if(between > best)
        {
            best = between;
            best_thr = (uint8)t;
        }
    }

    if(best_thr < 50)  { best_thr = 50;  }
    if(best_thr > 200) { best_thr = 200; }
    image_threshold = best_thr;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   split one row into white runs
 * return  number of runs (max 8)
 *------------------------------------------------------------------------------------------------------------------*/
static uint8 image_row_runs(const uint8 *row, uint8 thr, uint8 *run_st, uint8 *run_en)
{
    uint8 x = 0;
    uint8 n = 0;

    while(x < CAM_W)
    {
        while((x < CAM_W) && (row[x] < thr)) { x ++; }
        if(x >= CAM_W) { break; }
        run_st[n] = x;
        while((x < CAM_W) && (row[x] >= thr)) { x ++; }
        run_en[n] = x - 1;
        n ++;
        if(n >= 8) { break; }
    }
    return n;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   track both road boundaries from bottom to top (continuity based)
 *------------------------------------------------------------------------------------------------------------------*/
static void image_track_edges(void)
{
    int16  y;
    uint8  i;
    uint8  run_st[8], run_en[8], run_n;
    uint8  thr = image_threshold;
    uint8  prev_l = 0, prev_r = CAM_W - 1;
    uint8  have_prev = 0;
    uint8  cross_rows = 0;
    uint8 *img = (uint8 *)mt9v03x_image;

    for(y = 0; y < CAM_H; y ++)
    {
        image_edge_valid[y] = 0;
        image_left_edge[y]  = 0;
        image_right_edge[y] = CAM_W - 1;
        image_mid_line[y]   = CAM_W / 2;
    }

    for(y = CAM_H - 1; y >= IMG_ROI_TOP; y --)
    {
        const uint8 *row = img + y * CAM_W;
        uint8 pick = 0;
        uint8 found = 0;

        run_n = image_row_runs(row, thr, run_st, run_en);

        if(run_n > 0)
        {
            if(0 == have_prev)
            {
                /* first row: take the run that contains the image center */
                for(i = 0; i < run_n; i ++)
                {
                    if((run_st[i] <= (CAM_W / 2)) && (run_en[i] >= (CAM_W / 2)))
                    {
                        pick = i;
                        found = 1;
                        break;
                    }
                }
                if(0 == found)
                {
                    uint8 widest = 0, widest_w = 0;
                    for(i = 0; i < run_n; i ++)
                    {
                        if((run_en[i] - run_st[i]) > widest_w)
                        {
                            widest_w = run_en[i] - run_st[i];
                            widest   = i;
                        }
                    }
                    pick = widest;
                    found = 1;
                }
                have_prev = 1;
            }
            else
            {
                int16 best_ov = -1000;
                for(i = 0; i < run_n; i ++)
                {
                    int16 a = (int16)run_st[i];
                    int16 b = (int16)run_en[i];
                    int16 c = (int16)prev_l;
                    int16 d = (int16)prev_r;
                    int16 ov = ((b < d) ? b : d) - ((a > c) ? a : c);
                    if(ov > best_ov)
                    {
                        best_ov = ov;
                        pick = i;
                    }
                }
                if(best_ov < -30)
                {
                    /* continuity broken: extrapolate the previous edges, mark invalid */
                    image_left_edge[y]  = prev_l;
                    image_right_edge[y] = prev_r;
                    image_mid_line[y]   = (uint8)(((uint16)prev_l + prev_r) / 2);
                    image_edge_valid[y] = 0;
                    continue;
                }
                found = 1;
            }
        }

        if(found)
        {
            prev_l = run_st[pick];
            prev_r = run_en[pick];
            image_left_edge[y]  = prev_l;
            image_right_edge[y] = prev_r;
            image_mid_line[y]   = (uint8)(((uint16)prev_l + prev_r) / 2);
            image_edge_valid[y] = 1;

            if(((prev_r - prev_l) > IMG_MAX_WIDTH) && (y > 55) && (y < 105))
            {
                cross_rows ++;
            }
        }
        else
        {
            image_left_edge[y]  = prev_l;
            image_right_edge[y] = prev_r;
            image_mid_line[y]   = (uint8)(((uint16)prev_l + prev_r) / 2);
            image_edge_valid[y] = 0;
        }
    }

    image_cross_flag = (cross_rows > 20) ? 1 : 0;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   blue island detection: two wide white runs with a dark gap between them
 *------------------------------------------------------------------------------------------------------------------*/
static void image_detect_island(void)
{
    int16  y;
    uint8  i;
    uint8  run_st[8], run_en[8], run_n;
    uint8  thr = image_threshold;
    uint8 *img = (uint8 *)mt9v03x_image;

    image_island_flag = 0;
    for(y = IMG_ROI_TOP; y < 95; y ++)
    {
        const uint8 *row = img + y * CAM_W;
        run_n = image_row_runs(row, thr, run_st, run_en);
        if(run_n >= 2)
        {
            for(i = 0; (i + 1) < run_n; i ++)
            {
                uint8 w1  = run_en[i] - run_st[i];
                uint8 w2  = run_en[i + 1] - run_st[i + 1];
                uint8 gap = run_st[i + 1] - run_en[i];
                if((w1 > 18) && (w2 > 18) && (gap > 8) && (gap < 90))
                {
                    image_island_flag = 1;
                    return;
                }
            }
        }
    }
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   deviation at the lookahead row, nearest valid row as fallback
 *------------------------------------------------------------------------------------------------------------------*/
static void image_calc_deviation(void)
{
    int16 y;
    int16 row = IMG_LOOKAHEAD_ROW;

    if(image_edge_valid[row])
    {
        image_deviation = (int16)image_mid_line[row] - (int16)(CAM_W / 2);
        return;
    }
    for(y = 1; y < (CAM_H - IMG_LOOKAHEAD_ROW); y ++)
    {
        if(((row - y) >= IMG_ROI_TOP) && image_edge_valid[row - y])
        {
            image_deviation = (int16)image_mid_line[row - y] - (int16)(CAM_W / 2);
            return;
        }
        if(((row + y) < CAM_H) && image_edge_valid[row + y])
        {
            image_deviation = (int16)image_mid_line[row + y] - (int16)(CAM_W / 2);
            return;
        }
    }
    image_deviation = 0;
}


/*-------------------------------------------------------------------------------------------------------------------
 * brief   single side completion + normalised deviation
 * note    when one edge runs out of the picture (typical on curves), rebuild the mid line
 *         from the other edge plus the estimated half road width, otherwise the mid line
 *         is pulled towards the image centre and the car stops turning.
 *------------------------------------------------------------------------------------------------------------------*/
static void image_complete_and_dev(void)
{
    int16  y;
    uint8  w_est = 0;
    int16  far_dev, hw, norm;

    for(y = CAM_H - 1; y >= IMG_ROI_TOP; y --)
    {
        uint8 l = image_left_edge[y];
        uint8 r = image_right_edge[y];

        if(image_edge_valid[y])
        {
            uint8 w = (uint8)(r - l);
            if((w > 0) && (w <= IMG_MAX_WIDTH))
            {
                w_est = w;
            }
        }
        if(0 == w_est)
        {
            w_est = CAM_W / 2;
        }
        image_half_width[y] = (uint8)(w_est / 2);

        if((l <= 1) && (r < (CAM_W - 2)))
        {
            int16 m = (int16)r - (int16)image_half_width[y];
            image_mid_fixed[y] = (uint8)((m < 0) ? 0 : m);
        }
        else if((r >= (CAM_W - 2)) && (l > 0))
        {
            int16 m = (int16)l + (int16)image_half_width[y];
            image_mid_fixed[y] = (uint8)((m > (CAM_W - 1)) ? (CAM_W - 1) : m);
        }
        else
        {
            image_mid_fixed[y] = image_mid_line[y];
        }
    }

    /* control uses the FAR (lookahead) deviation, never a near-row blend:
     * a near blend kills the turn response (verified by simulation) */
    far_dev = (int16)image_mid_fixed[IMG_LOOKAHEAD_ROW] - (int16)(CAM_W / 2);
    image_deviation = far_dev;

    hw = (int16)image_half_width[IMG_LOOKAHEAD_ROW];
    if(hw < 1)
    {
        hw = 1;
    }
    norm = far_dev * 100 / hw;              /* percent of half width, -100..100 */
    if(norm > 100)   { norm = 100;  }
    if(norm < -100)  { norm = -100; }
    image_dev_norm = norm;
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   full pipeline for one frame
 *------------------------------------------------------------------------------------------------------------------*/
void image_process(void)
{
    int16 y;
    uint8 valid_rows = 0;

    image_otsu();
    image_track_edges();
    image_detect_island();
    image_calc_deviation();
    image_complete_and_dev();

    for(y = 60; y < CAM_H; y ++)
    {
        if(image_edge_valid[y])
        {
            valid_rows ++;
        }
    }
    image_lost_flag = (valid_rows < 5) ? 1 : 0;
}
