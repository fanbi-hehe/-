#include "vision_test_adapter.h"
#include "code/track.h"
#ifdef VISION_TEST_NEW
#include "code/element.h"
#endif

#define IMAGE_SIZE (TRACK_W * TRACK_H)

static uint8 image[IMAGE_SIZE];

static void fill_image(uint8 value)
{
    memset(image, value, IMAGE_SIZE);
}

static void set_pixel(int x, int y, uint8 value)
{
    if((x >= 0) && (x < TRACK_W) && (y >= 0) && (y < TRACK_H))
    {
        image[y * TRACK_W + x] = value;
    }
}

static void road_image(int center_top, int center_bottom, int half_top, int half_bottom)
{
    int y;
    fill_image(10);
    for(y = 0; y < TRACK_H; y++)
    {
        int center = center_top + (center_bottom - center_top) * y / (TRACK_H - 1);
        int half = half_top + (half_bottom - half_top) * y / (TRACK_H - 1);
        int x;
        for(x = center - half; x <= center + half; x++)
        {
            set_pixel(x, y, 240);
        }
    }
}

static void make_scenario(const char *name)
{
    int x;
    int y;
    if(!strcmp(name, "all_black")) { fill_image(0); }
    else if(!strcmp(name, "all_white")) { fill_image(255); }
    else if(!strcmp(name, "uniform_gray")) { fill_image(128); }
    else if(!strcmp(name, "straight")) { road_image(94, 94, 18, 70); }
    else if(!strcmp(name, "left_curve")) { road_image(45, 94, 16, 70); }
    else if(!strcmp(name, "right_curve")) { road_image(143, 94, 16, 70); }
    else if(!strcmp(name, "single_left"))
    {
        fill_image(10);
        for(y = 0; y < TRACK_H; y++)
        {
            int right = 35 + 115 * y / (TRACK_H - 1);
            for(x = 0; x <= right; x++) { set_pixel(x, y, 240); }
        }
    }
    else if(!strcmp(name, "single_right"))
    {
        fill_image(10);
        for(y = 0; y < TRACK_H; y++)
        {
            int left = 152 - 115 * y / (TRACK_H - 1);
            for(x = left; x < TRACK_W; x++) { set_pixel(x, y, 240); }
        }
    }
    else if(!strcmp(name, "broken_road"))
    {
        road_image(75, 104, 18, 70);
        for(y = 48; y <= 61; y++)
        {
            for(x = 0; x < TRACK_W; x++) { set_pixel(x, y, 10); }
        }
    }
    else if(!strcmp(name, "cross"))
    {
        road_image(94, 94, 18, 70);
        for(y = 30; y <= 58; y++)
        {
            int left = (y >= 43 && y <= 48) ? 0 : 10;
            int right = (y >= 43 && y <= 48) ? (TRACK_W - 1) : (TRACK_W - 11);
            for(x = left; x <= right; x++) { set_pixel(x, y, 240); }
        }
    }
    else if(!strcmp(name, "island"))
    {
        road_image(94, 94, 18, 70);
        for(y = 25; y <= 65; y++)
        {
            for(x = 0; x < TRACK_W; x++) { set_pixel(x, y, 10); }
            for(x = 20; x <= 110; x++) { set_pixel(x, y, 240); }
            for(x = 140; x <= 180; x++) { set_pixel(x, y, 240); }
        }
    }
    else if(!strcmp(name, "many_runs"))
    {
        fill_image(10);
        for(y = 0; y < TRACK_H; y++)
        {
            for(x = 0; x < 100; x += 10)
            {
                int xx;
                for(xx = x; xx < x + 5; xx++) { set_pixel(xx, y, 240); }
            }
        }
    }
    else if(!strcmp(name, "alternating"))
    {
        for(y = 0; y < TRACK_H; y++)
        {
            for(x = 0; x < TRACK_W; x++) { set_pixel(x, y, (x & 1) ? 10 : 240); }
        }
    }
    else if(!strcmp(name, "threshold_boundary"))
    {
        fill_image(99);
        for(y = 0; y < TRACK_H; y++)
        {
            for(x = 50; x < 138; x++) { set_pixel(x, y, 100); }
        }
    }
    else
    {
        fprintf(stderr, "unknown scenario: %s\n", name);
        exit(2);
    }
}

static void print_array(const char *name, const uint8 *data, int count)
{
    int i;
    printf("%s=", name);
    for(i = 0; i < count; i++) { printf("%02X", (unsigned)data[i]); }
    printf("\n");
}

static void print_result(uint32 frame_id, uint32 now_ms)
{
    printf("FRAME %lu %lu\n", (unsigned long)frame_id, (unsigned long)now_ms);
    printf("threshold=%u manual=%u mean=%u dark=%u over=%u\n",
           (unsigned)track_threshold, (unsigned)track_thr_manual,
           (unsigned)track_mean, (unsigned)track_dark_pct, (unsigned)track_overexposed);
    print_array("bins", track_bin_pct, 5);
    print_array("left", track_left, TRACK_H);
    print_array("right", track_right, TRACK_H);
    print_array("mid", track_mid, TRACK_H);
    print_array("mid_fixed", track_mid_fixed, TRACK_H);
    print_array("half_width", track_half_width, TRACK_H);
    print_array("edge_valid", track_edge_valid, TRACK_H);
    print_array("left_src", track_left_src, TRACK_H);
    print_array("right_src", track_right_src, TRACK_H);
    print_array("mid_src", track_mid_src, TRACK_H);
    print_array("mid_uniform", track_mid_uniform, TRACK_UNIFORM_NUM);
    printf("dev=%d norm=%d trend=%d lost=%u narrow=%u obstacle=%d lookahead=%u\n",
           (int)track_dev, (int)track_dev_norm, (int)track_trend,
           (unsigned)track_lost_flag, (unsigned)track_narrow_flag,
           (int)track_obstacle_side, (unsigned)track_lookahead_row);
    printf("white=%u white_max=%u measured=%u control_valid=%u far=%u near=%u\n",
           (unsigned)track_whiteout_rows, (unsigned)track_whiteout_run_max,
           (unsigned)track_measured_rows, (unsigned)track_control_valid,
           (unsigned)track_far_rows, (unsigned)track_near_rows);
    printf("path=%u confidence=%u hold=%lu stamp=%lu follow_side=%d follow_rows=%u follow_ms=%lu\n",
           (unsigned)track_path_state, (unsigned)track_path_confidence,
           (unsigned long)track_path_hold_ms, (unsigned long)track_frame_stamp_ms,
           (int)track_whiteout_follow_side, (unsigned)track_whiteout_follow_rows,
           (unsigned long)track_whiteout_follow_ms);
#ifdef VISION_TEST_NEW
    printf("NEW_FEATURES\n");
    printf("feature_frame=%lu threshold=%u max_runs=%u overflow_rows=%u valid=%u\n",
           (unsigned long)track_frame_features.frame_id,
           (unsigned)track_frame_features.threshold,
           (unsigned)track_frame_features.max_run_count,
           (unsigned)track_frame_features.overflow_rows,
           (unsigned)track_frame_features.valid);
    printf("feature_bytes=%u row_bytes=%u\n",
           (unsigned)sizeof(track_frame_features), (unsigned)sizeof(track_row_features_t));
    printf("wfol_reject=%u far_sample=%u near_sample=%u\n",
           (unsigned)track_wfol_reject_reason,
           (unsigned)track_far_sample_success, (unsigned)track_near_sample_success);
    printf("cross_present=%u cross_state=%u confidence=%u reject_white=%u reject_overflow=%u\n",
           (unsigned)element_observation.cross_present,
           (unsigned)element_observation.cross_state,
           (unsigned)element_observation.cross_confidence,
           (unsigned)element_observation.cross_reject_whiteout_rows,
           (unsigned)element_observation.cross_reject_overflow_rows);
    printf("island_present=%u island_state=%u confidence=%u direction=%d reject_overflow=%u\n",
           (unsigned)element_observation.island_present,
           (unsigned)element_observation.island_state,
           (unsigned)element_observation.island_confidence,
           (int)element_observation.island_direction,
           (unsigned)element_observation.island_reject_overflow_rows);
#endif
}

static void run_one(const char *name, uint32 frame_id, uint32 now_ms)
{
    make_scenario(name);
    test_vision_process(image, frame_id, now_ms);
    print_result(frame_id, now_ms);
}

int main(int argc, char **argv)
{
    uint32 frame_id = 1;
    test_vision_clear();
    if(argc != 2)
    {
        fprintf(stderr, "usage: track_replay <scenario>\n");
        return 2;
    }
    printf("SCENARIO %s\n", argv[1]);
    if(!strcmp(argv[1], "state_sequence"))
    {
        run_one("straight", frame_id++, 0);
        run_one("straight", frame_id++, 60);
        run_one("straight", frame_id++, 120);
        run_one("all_white", frame_id++, 140);
        run_one("all_white", frame_id++, 300);
        run_one("straight", frame_id++, 320);
        run_one("straight", frame_id++, 380);
    }
    else if(!strcmp(argv[1], "cross_sequence"))
    {
        run_one("straight", frame_id++, 0);
        run_one("straight", frame_id++, 20);
        run_one("straight", frame_id++, 40);
        run_one("cross", frame_id++, 60);
        run_one("cross", frame_id++, 80);
        run_one("cross", frame_id++, 100);
        run_one("cross", frame_id++, 120);
        run_one("cross", frame_id++, 140);
        run_one("cross", frame_id++, 160);
        run_one("cross", frame_id++, 180);
        run_one("cross", frame_id++, 200);
    }
    else if(!strcmp(argv[1], "island_sequence"))
    {
        run_one("straight", frame_id++, 0);
        run_one("straight", frame_id++, 20);
        run_one("straight", frame_id++, 40);
        run_one("island", frame_id++, 60);
        run_one("island", frame_id++, 80);
        run_one("island", frame_id++, 100);
        run_one("island", frame_id++, 120);
        run_one("island", frame_id++, 140);
    }
    else
    {
        run_one(argv[1], frame_id, 0);
    }
    return 0;
}
