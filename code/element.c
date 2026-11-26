#include "code/element.h"
#include <string.h>

typedef struct
{
    uint8 state;
    uint32 since_ms;
    uint32 last_seen_ms;
} element_candidate_t;

element_observation_t element_observation;
static element_candidate_t cross_candidate;
static element_candidate_t island_candidate;
static uint8 cross_ref_valid;
static int16 cross_ref_left;
static int16 cross_ref_right = TRACK_W - 1;
static int16 cross_ref_mid = TRACK_W / 2;
static int16 cross_ref_width = TRACK_W / 2;
static uint32 cross_ref_ms;

static uint8 clamp100(uint32 value)
{
    return (value > 100U) ? 100U : (uint8)value;
}

static uint16 elapsed16(uint32 now_ms, uint32 since_ms)
{
    uint32 elapsed = now_ms - since_ms;
    return (elapsed > 65535U) ? 65535U : (uint16)elapsed;
}

static void candidate_update(element_candidate_t *candidate, uint8 present, uint32 now_ms)
{
    if(present)
    {
        candidate->last_seen_ms = now_ms;
        if(ELEMENT_OBS_IDLE == candidate->state)
        {
            candidate->state = ELEMENT_OBS_CANDIDATE;
            candidate->since_ms = now_ms;
        }
        else if((ELEMENT_OBS_CANDIDATE == candidate->state) &&
                ((now_ms - candidate->since_ms) >= ELEMENT_CONFIRM_MS))
        {
            candidate->state = ELEMENT_OBS_CONFIRMED;
        }
    }
    else if((ELEMENT_OBS_IDLE != candidate->state) &&
            ((now_ms - candidate->last_seen_ms) > ELEMENT_CANDIDATE_LOSS_MS))
    {
        candidate->state = ELEMENT_OBS_IDLE;
        candidate->since_ms = now_ms;
        candidate->last_seen_ms = now_ms;
    }
}

static void clear_frame_observation(void)
{
    element_observation.cross_present = 0;
    element_observation.cross_rows = 0;
    element_observation.cross_span = 0;
    element_observation.cross_top = -1;
    element_observation.cross_bottom = -1;
    element_observation.cross_ratio_max = 0;
    element_observation.cross_band_rows = 0;
    element_observation.cross_left_extend = 0;
    element_observation.cross_right_extend = 0;
    element_observation.cross_reject_whiteout_rows = 0;
    element_observation.cross_reject_overflow_rows = 0;

    element_observation.island_present = 0;
    element_observation.island_rows = 0;
    element_observation.island_span = 0;
    element_observation.island_top = -1;
    element_observation.island_bottom = -1;
    element_observation.island_gap_avg = 0;
    element_observation.island_outer_avg = 0;
    element_observation.island_reject_overflow_rows = 0;
}

static void detect_cross(uint32 now_ms, uint8 was_cross)
{
    int16 y;
    uint8 wide_rows = 0;
    uint8 band_run = 0;
    uint8 band_max = 0;
    int16 cluster_top = -1;
    int16 best_top = -1;
    int16 best_bottom = -1;
    uint16 ratio_max = 0;
    int16 best_left_extend = 0;
    int16 best_right_extend = 0;
    uint8 ref_ok = 0;

    if(cross_ref_valid && ((now_ms - cross_ref_ms) <= ELEMENT_CROSS_REF_MAX_AGE) &&
       (cross_ref_width >= TRACK_MIN_WIDTH))
    {
        ref_ok = 1;
        for(y = 15; y < 95; y++)
        {
            const track_row_features_t *row = &track_frame_features.rows[y];
            uint8 run_n = row->stored_run_count;
            uint8 i;
            uint8 main_run = 0;
            int16 far_left = TRACK_W;
            int16 far_right = -1;
            int16 white_sum = 0;
            int16 span;
            int16 cover;
            int16 left_extend;
            int16 right_extend;
            uint16 ratio;
            uint8 wide;

            if(row->overflow)
            {
                element_observation.cross_reject_overflow_rows++;
                band_run = 0;
                continue;
            }
            if(row->left_touch && row->right_touch &&
               (((uint16)row->white_sum * 100U / TRACK_W) >= TRACK_WHITEOUT_ROW_PCT))
            {
                /* V5.4 documentation promised this guard, but its implementation lacked it. */
                element_observation.cross_reject_whiteout_rows++;
                band_run = 0;
                continue;
            }

            for(i = 0; i < run_n; i++)
            {
                int16 start = row->run_start[i];
                int16 end = row->run_end[i];
                int16 width = end - start + 1;
                if(width < ELEMENT_CROSS_MIN_RUN) { continue; }
                if(start < far_left) { far_left = start; }
                if(end > far_right) { far_right = end; }
                white_sum += width;
                if((start <= cross_ref_mid) && (end >= cross_ref_mid)) { main_run = 1; }
            }
            if(far_right < 0)
            {
                band_run = 0;
                continue;
            }

            span = far_right - far_left + 1;
            cover = (white_sum * 100) / span;
            left_extend = cross_ref_left - far_left;
            right_extend = far_right - cross_ref_right;
            ratio = (uint16)((span * 100) / cross_ref_width);
            wide = (uint8)((left_extend >= ELEMENT_CROSS_EXTEND) &&
                           (right_extend >= ELEMENT_CROSS_EXTEND) &&
                           (span >= (cross_ref_width + ELEMENT_CROSS_WIDE_ADD)) &&
                           (ratio >= ELEMENT_CROSS_RATIO));
            if(wide)
            {
                wide_rows++;
                if(ratio > ratio_max)
                {
                    ratio_max = ratio;
                    best_left_extend = left_extend;
                    best_right_extend = right_extend;
                }
                if(main_run && (cover >= ELEMENT_CROSS_COVER))
                {
                    if(0 == band_run) { cluster_top = y; }
                    band_run++;
                    if(band_run > band_max)
                    {
                        band_max = band_run;
                        best_top = cluster_top;
                        best_bottom = y;
                    }
                }
                else { band_run = 0; }
            }
            else { band_run = 0; }
        }
    }

    element_observation.cross_rows = wide_rows;
    element_observation.cross_band_rows = band_max;
    element_observation.cross_ratio_max = ratio_max;
    element_observation.cross_left_extend = best_left_extend;
    element_observation.cross_right_extend = best_right_extend;
    if(band_max > 0)
    {
        element_observation.cross_top = best_top;
        element_observation.cross_bottom = best_bottom;
        element_observation.cross_span = (uint8)(best_bottom - best_top + 1);
    }
    element_observation.cross_present = (uint8)(ref_ok && (wide_rows >= ELEMENT_CROSS_ROWS) &&
                                                (band_max >= ELEMENT_CROSS_BAND_ROWS));

    if((0 == was_cross) && (0 == wide_rows) &&
       (TRACK_PATH_NORMAL == track_path_state) && track_control_valid)
    {
        int32 left_sum = 0;
        int32 right_sum = 0;
        uint8 near_rows = 0;
        for(y = ELEMENT_CROSS_REF_TOP; y <= ELEMENT_CROSS_REF_BOTTOM; y++)
        {
            if(TRACK_MID_BOTH_MEASURED == track_mid_src[y])
            {
                left_sum += track_left[y];
                right_sum += track_right[y];
                near_rows++;
            }
        }
        if(near_rows >= ELEMENT_CROSS_NEAR_ROWS)
        {
            int16 near_left = (int16)(left_sum / near_rows);
            int16 near_right = (int16)(right_sum / near_rows);
            int16 near_width = near_right - near_left;
            if((near_width >= TRACK_MIN_WIDTH) && (near_width <= ELEMENT_CROSS_REF_WIDTH_MAX))
            {
                if(cross_ref_valid)
                {
                    cross_ref_left = (cross_ref_left * 3 + near_left + 2) / 4;
                    cross_ref_right = (cross_ref_right * 3 + near_right + 2) / 4;
                }
                else
                {
                    cross_ref_left = near_left;
                    cross_ref_right = near_right;
                }
                cross_ref_mid = (cross_ref_left + cross_ref_right) / 2;
                cross_ref_width = cross_ref_right - cross_ref_left;
                cross_ref_valid = 1;
                cross_ref_ms = now_ms;
            }
        }
    }
}

static void detect_island(void)
{
    int16 y;
    uint8 rows = 0;
    int16 dir_votes = 0;
    int16 gap_sum = 0;
    int16 outer_sum = 0;

    for(y = TRACK_ROI_TOP; y < 95; y++)
    {
        const track_row_features_t *row = &track_frame_features.rows[y];
        uint8 run_n = row->stored_run_count;
        int16 ref_mid = track_reference_mid[y];
        uint8 i;

        if(row->overflow)
        {
            element_observation.island_reject_overflow_rows++;
            continue;
        }
        if(run_n < 2) { continue; }

        for(i = 0; (i + 1) < run_n; i++)
        {
            uint8 w1 = row->run_end[i] - row->run_start[i] + 1U;
            uint8 w2 = row->run_end[i + 1] - row->run_start[i + 1] + 1U;
            uint8 gap = row->run_start[i + 1] - row->run_end[i] - 1U;
            int16 gap_center = ((int16)row->run_end[i] + (int16)row->run_start[i + 1]) / 2;
            uint8 left_main;
            uint8 right_main;
            int8 side = 0;

            if((w1 <= 18) || (w2 <= 18) || (gap <= 8) || (gap >= 90)) { continue; }
            left_main = (uint8)(((int16)row->run_start[i] <= ref_mid) &&
                                ((int16)row->run_end[i] >= ref_mid));
            right_main = (uint8)(((int16)row->run_start[i + 1] <= ref_mid) &&
                                 ((int16)row->run_end[i + 1] >= ref_mid));

            if(left_main && (gap_center > (ref_mid + 4))) { side = 1; }
            else if(right_main && (gap_center < (ref_mid - 4))) { side = -1; }
            else if((row->run_end[i] < ref_mid) && (row->run_start[i + 1] > ref_mid))
            {
                side = (w2 > w1) ? 1 : -1;
            }
            if(0 == side) { continue; }

            rows++;
            dir_votes += side;
            gap_sum += gap;
            outer_sum += (side > 0) ? w2 : w1;
            if(1 == rows)
            {
                element_observation.island_top = y;
                element_observation.island_bottom = y;
            }
            else
            {
                if(y < element_observation.island_top) { element_observation.island_top = y; }
                if(y > element_observation.island_bottom) { element_observation.island_bottom = y; }
            }
            break;
        }
    }

    if(rows > 0)
    {
        element_observation.island_rows = rows;
        element_observation.island_span = (uint8)(element_observation.island_bottom -
                                                  element_observation.island_top + 1);
        element_observation.island_gap_avg = (uint8)(gap_sum / rows);
        element_observation.island_outer_avg = (uint8)(outer_sum / rows);
        element_observation.island_direction = (dir_votes > 0) ? 1 : ((dir_votes < 0) ? -1 : 0);
    }
    element_observation.island_present = (uint8)((rows >= ELEMENT_ISLAND_MIN_ROWS) &&
                                                 ((dir_votes >= ELEMENT_ISLAND_DIR_VOTES) ||
                                                  (dir_votes <= -ELEMENT_ISLAND_DIR_VOTES)));
}

void element_reset(void)
{
    memset(&element_observation, 0, sizeof(element_observation));
    memset(&cross_candidate, 0, sizeof(cross_candidate));
    memset(&island_candidate, 0, sizeof(island_candidate));
    cross_ref_valid = 0;
    cross_ref_left = 0;
    cross_ref_right = TRACK_W - 1;
    cross_ref_mid = TRACK_W / 2;
    cross_ref_width = TRACK_W / 2;
    cross_ref_ms = 0;
    element_observation.shadow_only = 1;
    clear_frame_observation();
}

void element_init(void)
{
    element_reset();
}

void element_update(uint32 frame_id, uint32 now_ms, uint8 running)
{
    uint32 cross_confidence;
    uint32 island_confidence;
    uint8 was_cross = element_observation.cross_present;
    (void)running;                 // Shadow observation is recorded in IDLE/RUN, with no control action.

    if((0 != element_observation.frame_id) && (frame_id == element_observation.frame_id))
    {
        return;
    }
    clear_frame_observation();

    if(track_frame_features.valid && (track_frame_features.frame_id == frame_id))
    {
        detect_cross(now_ms, was_cross);
        detect_island();
    }
    candidate_update(&cross_candidate, element_observation.cross_present, now_ms);
    candidate_update(&island_candidate, element_observation.island_present, now_ms);

    cross_confidence = (uint32)element_observation.cross_rows * 2U +
                       (uint32)element_observation.cross_span +
                       (uint32)element_observation.cross_ratio_max / 10U;
    island_confidence = (uint32)element_observation.island_rows * 10U +
                        (uint32)element_observation.island_span * 2U +
                        (uint32)element_observation.island_gap_avg;
    if(0 != element_observation.island_direction) { island_confidence += 15U; }
    element_observation.cross_confidence = clamp100(cross_confidence);
    element_observation.island_confidence = clamp100(island_confidence);
    element_observation.cross_state = cross_candidate.state;
    element_observation.island_state = island_candidate.state;
    element_observation.cross_state_ms = elapsed16(now_ms, cross_candidate.since_ms);
    element_observation.island_state_ms = elapsed16(now_ms, island_candidate.since_ms);
    if((0 == element_observation.island_direction) &&
       (ELEMENT_OBS_IDLE == island_candidate.state))
    {
        element_observation.island_direction = 0;
    }
    element_observation.frame_id = frame_id;
    element_observation.update_ms = now_ms;
}
