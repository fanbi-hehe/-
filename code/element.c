#include "code/element.h"
#include "code/motor_encoder.h"
#include <string.h>

#define ELEMENT_ISLAND_HALF_MIN  (12)
#define ELEMENT_ISLAND_HALF_MAX  (75)
#define ELEMENT_PATH_SLEW_REF    (8.0f)

typedef struct
{
    uint8 state;
    uint32 since_ms;
    uint32 last_seen_ms;
} element_candidate_t;

typedef struct
{
    uint8 stage;
    uint32 stage_since_ms;
    uint32 traverse_since_ms;
    uint32 cooldown_until_ms;
    uint32 exit_stable_since_ms;
    int32 start_l;
    int32 start_r;
    int32 traverse_start_l;
    int32 traverse_start_r;
    int16 entry_dev;
    int16 entry_trend;
    int16 exit_dev;
    int16 exit_trend;
} element_cross_t;

typedef struct
{
    uint8 stage;
    int8 direction;
    uint32 stage_since_ms;
    uint32 total_since_ms;
    uint32 cooldown_until_ms;
    uint32 exit_stable_since_ms;
    uint32 last_evidence_ms;
    int32 last_evidence_distance;
    int32 enter_start_distance;
    int32 circle_start_distance;
    int32 start_l;
    int32 start_r;
    int16 halfwidth[TRACK_H];
    int16 entry_dev;
    int16 entry_trend;
    int16 exit_start_dev;
    int16 exit_start_trend;
    int16 exit_dev;
    int16 exit_trend;
} element_island_t;

element_observation_t element_observation;
element_guidance_t element_guidance;
uint8 element_path_mid[TRACK_H];

static element_candidate_t element_cross_candidate;
static element_candidate_t element_island_candidate;
static element_cross_t element_cross;
static element_island_t element_island;
static uint8 element_cross_enabled = ELEMENT_CROSS_ACTIVE_DEFAULT;
static uint8 element_island_enabled = ELEMENT_ISLAND_ACTIVE_DEFAULT;
static int8 element_forced_island_direction = 0;
static uint8 element_running = 0;
static int16 element_cross_ref_dev = 0;
static int16 element_cross_ref_trend = 0;
static uint32 element_cross_ref_ms = 0;
static uint8 element_cross_ref_valid = 0;

static int16 element_clamp16(int16 value, int16 low, int16 high)
{
    if(value < low) { return low; }
    if(value > high) { return high; }
    return value;
}

static float element_clampf(float value, float low, float high)
{
    if(value < low) { return low; }
    if(value > high) { return high; }
    return value;
}

static int16 element_round16(float value)
{
    return (int16)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static int32 element_abs32(int32 value)
{
    return (value < 0) ? -value : value;
}

static uint8 element_clamp100(uint32 value)
{
    return (value > 100U) ? 100U : (uint8)value;
}

static uint16 element_elapsed16(uint32 now_ms, uint32 since_ms)
{
    uint32 elapsed = now_ms - since_ms;
    return (elapsed > 65535U) ? 65535U : (uint16)elapsed;
}

static uint8 element_path_recovered(void)
{
    return (uint8)(((TRACK_PATH_NORMAL == track_path_state) ||
                    (TRACK_PATH_RECOVERY == track_path_state)) &&
                   (track_path_confidence >= 60U) &&
                   (track_measured_rows >= 8U));
}

static int32 element_distance_from(int32 start_l, int32 start_r)
{
    int32 left = element_abs32(encoder_get_total(MOTOR_1) - start_l);
    int32 right = element_abs32(encoder_get_total(MOTOR_2) - start_r);
    return (left + right) / 2;
}

static void element_candidate_reset(element_candidate_t *candidate, uint32 now_ms)
{
    candidate->state = ELEMENT_OBS_IDLE;
    candidate->since_ms = now_ms;
    candidate->last_seen_ms = now_ms;
}

static void element_candidate_update(element_candidate_t *candidate,
                                     uint8 present, uint32 now_ms,
                                     uint32 confirm_ms)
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
                ((now_ms - candidate->since_ms) >= confirm_ms))
        {
            candidate->state = ELEMENT_OBS_CONFIRMED;
        }
    }
    else if((ELEMENT_OBS_IDLE != candidate->state) &&
            ((now_ms - candidate->last_seen_ms) > ELEMENT_CANDIDATE_LOSS_MS))
    {
        candidate->state = ELEMENT_OBS_IDLE;
        candidate->since_ms = now_ms;
        /* Keep last_seen_ms: active exit logic needs the true feature-loss time. */
    }
}

static void element_guide_common(uint8 type, uint8 state, uint8 confidence,
                                 int16 base_limit, uint32 now_ms, uint32 stage_since_ms,
                                 int32 start_l, int32 start_r)
{
    element_guidance.active = 1;
    element_guidance.type = type;
    element_guidance.state = state;
    element_guidance.confidence = confidence;
    element_guidance.base_limit = base_limit;
    element_guidance.state_ms = element_elapsed16(now_ms, stage_since_ms);
    element_guidance.state_distance = element_distance_from(start_l, start_r);
}

static void element_cross_reference_update(uint32 now_ms)
{
    if((ELEMENT_OBS_IDLE == element_cross_candidate.state) &&
       (0 == track_cross_flag) && (0 == track_island_flag) &&
       (0 == track_element_features.cross_rows) &&
       (TRACK_PATH_NORMAL == track_path_state) && track_control_valid)
    {
        if(element_cross_ref_valid)
        {
            element_cross_ref_dev = (element_cross_ref_dev * 3 + track_dev) / 4;
            element_cross_ref_trend = (element_cross_ref_trend * 3 + track_trend) / 4;
        }
        else
        {
            element_cross_ref_dev = track_dev;
            element_cross_ref_trend = track_trend;
        }
        element_cross_ref_valid = 1;
        element_cross_ref_ms = now_ms;
    }
}

static void element_cross_start(uint32 now_ms)
{
    memset(&element_cross, 0, sizeof(element_cross));
    element_cross.stage = ELEMENT_CROSS_APPROACH;
    element_cross.stage_since_ms = now_ms;
    element_cross.start_l = encoder_get_total(MOTOR_1);
    element_cross.start_r = encoder_get_total(MOTOR_2);
    if(element_cross_ref_valid && ((now_ms - element_cross_ref_ms) <= 500U))
    {
        element_cross.entry_dev = element_cross_ref_dev;
        element_cross.entry_trend = element_cross_ref_trend;
    }
    else
    {
        element_cross.entry_dev = track_dev;
        element_cross.entry_trend = track_trend;
    }
    element_cross.entry_dev = element_clamp16(element_cross.entry_dev, -45, 45);
    element_cross.entry_trend = element_clamp16(element_cross.entry_trend, -35, 35);
    element_observation.exit_reason = ELEMENT_EXIT_NONE;
}

static void element_cross_update(uint32 now_ms)
{
    uint32 elapsed;
    int32 distance;
    int16 guide_dev;
    int16 guide_trend;
    float progress;

    if(ELEMENT_CROSS_IDLE == element_cross.stage) { return; }

    if(ELEMENT_CROSS_APPROACH == element_cross.stage)
    {
        elapsed = now_ms - element_cross.stage_since_ms;
        if((elapsed >= ELEMENT_CROSS_APPROACH_MS) ||
           (TRACK_PATH_HOLD == track_path_state) ||
           (TRACK_PATH_WHITEOUT_FOLLOW == track_path_state) ||
           (TRACK_PATH_LOST == track_path_state))
        {
            element_cross.stage = ELEMENT_CROSS_TRAVERSE;
            element_cross.stage_since_ms = now_ms;
            element_cross.traverse_since_ms = now_ms;
            element_cross.traverse_start_l = encoder_get_total(MOTOR_1);
            element_cross.traverse_start_r = encoder_get_total(MOTOR_2);
        }
        else
        {
            element_guide_common(ELEMENT_CROSS, ELEMENT_CROSS_APPROACH,
                                 element_observation.cross_confidence,
                                 ELEMENT_CROSS_APPROACH_LIMIT,
                                 now_ms, element_cross.stage_since_ms,
                                 element_cross.start_l, element_cross.start_r);
            element_guidance.path_valid = 1;
            element_guidance.expect_whiteout = 1;
            element_guidance.dev = element_cross.entry_dev;
            element_guidance.trend = element_cross.entry_trend;
            return;
        }
    }

    if(ELEMENT_CROSS_TRAVERSE == element_cross.stage)
    {
        elapsed = now_ms - element_cross.traverse_since_ms;
        distance = element_distance_from(element_cross.traverse_start_l,
                                         element_cross.traverse_start_r);
        if((elapsed > ELEMENT_CROSS_TRAVERSE_MAX_MS) ||
           (distance > ELEMENT_CROSS_TRAVERSE_MAX_CNT))
        {
            element_guide_common(ELEMENT_CROSS, ELEMENT_CROSS_TRAVERSE,
                                 element_observation.cross_confidence, 0,
                                 now_ms, element_cross.stage_since_ms,
                                 element_cross.start_l, element_cross.start_r);
            element_guidance.stop_request = 1;
            element_guidance.exit_reason = (elapsed > ELEMENT_CROSS_TRAVERSE_MAX_MS) ?
                                           ELEMENT_EXIT_TIME_BUDGET : ELEMENT_EXIT_DISTANCE_BUDGET;
            element_observation.exit_reason = element_guidance.exit_reason;
            element_cross.stage = ELEMENT_CROSS_IDLE;
            element_cross.cooldown_until_ms = now_ms + ELEMENT_CROSS_COOLDOWN_MS;
            return;
        }

        guide_dev = element_cross.entry_dev;
        guide_trend = element_cross.entry_trend;
        element_guide_common(ELEMENT_CROSS, ELEMENT_CROSS_TRAVERSE,
                             element_observation.cross_confidence,
                             ELEMENT_CROSS_TRAVERSE_LIMIT,
                             now_ms, element_cross.stage_since_ms,
                             element_cross.start_l, element_cross.start_r);
        element_guidance.path_valid = 1;
        element_guidance.expect_whiteout = 1;
        element_guidance.dev = guide_dev;
        element_guidance.trend = guide_trend;

        if((elapsed >= ELEMENT_CROSS_EXIT_MIN_MS) &&
           (distance >= ELEMENT_CROSS_EXIT_MIN_CNT) &&
           ((now_ms - element_cross_candidate.last_seen_ms) >= ELEMENT_CROSS_EXIT_GAP_MS) &&
           element_path_recovered() && track_control_valid)
        {
            if(0U == element_cross.exit_stable_since_ms)
            {
                element_cross.exit_stable_since_ms = now_ms;
            }
            if((now_ms - element_cross.exit_stable_since_ms) >= ELEMENT_CROSS_EXIT_STABLE_MS)
            {
                element_cross.exit_dev = guide_dev;
                element_cross.exit_trend = guide_trend;
                element_cross.exit_stable_since_ms = 0;
                element_cross.stage = ELEMENT_CROSS_EXIT;
                element_cross.stage_since_ms = now_ms;
            }
        }
        else
        {
            element_cross.exit_stable_since_ms = 0;
        }
        return;
    }

    if(ELEMENT_CROSS_EXIT == element_cross.stage)
    {
        elapsed = now_ms - element_cross.stage_since_ms;
        element_guide_common(ELEMENT_CROSS, ELEMENT_CROSS_EXIT,
                             element_observation.cross_confidence,
                             ELEMENT_CROSS_TRAVERSE_LIMIT,
                             now_ms, element_cross.stage_since_ms,
                             element_cross.start_l, element_cross.start_r);
        element_guidance.path_valid = 1;
        element_guidance.expect_whiteout = 1;
        if(element_path_recovered() && track_control_valid)
        {
            progress = element_clampf((float)elapsed /
                                      (float)ELEMENT_CROSS_EXIT_BLEND_MS, 0.0f, 1.0f);
            guide_dev = element_round16((float)element_cross.entry_dev +
                                  ((float)track_dev - element_cross.entry_dev) * progress);
            guide_trend = element_round16((float)element_cross.entry_trend +
                                    ((float)track_trend - element_cross.entry_trend) * progress);
            element_cross.exit_dev = guide_dev;
            element_cross.exit_trend = guide_trend;
            element_guidance.dev = guide_dev;
            element_guidance.trend = guide_trend;
            if(elapsed >= ELEMENT_CROSS_EXIT_BLEND_MS)
            {
                element_cross.stage = ELEMENT_CROSS_IDLE;
                element_cross.cooldown_until_ms = now_ms + ELEMENT_CROSS_COOLDOWN_MS;
                element_candidate_reset(&element_cross_candidate, now_ms);
                element_cross_ref_valid = 0;
                element_observation.exit_reason = ELEMENT_EXIT_COMPLETE;
                element_guidance.exit_reason = ELEMENT_EXIT_COMPLETE;
            }
        }
        else
        {
            /* Hold the last blend during a short dropout; never restart the crossing. */
            element_guidance.dev = element_cross.exit_dev;
            element_guidance.trend = element_cross.exit_trend;
            if(elapsed >= ELEMENT_CROSS_EXIT_ABORT_MS)
            {
                element_guidance.base_limit = 0;
                element_guidance.stop_request = 1;
                element_guidance.exit_reason = ELEMENT_EXIT_TIME_BUDGET;
                element_observation.exit_reason = ELEMENT_EXIT_TIME_BUDGET;
                element_cross.stage = ELEMENT_CROSS_IDLE;
                element_cross.cooldown_until_ms = now_ms + ELEMENT_CROSS_COOLDOWN_MS;
            }
        }
    }
}

static void element_island_start(uint32 now_ms)
{
    uint16 y;
    int8 direction = element_forced_island_direction;

    if(0 == direction) { direction = element_observation.island_direction; }
    if(0 == direction) { return; }

    memset(&element_island, 0, sizeof(element_island));
    element_island.stage = ELEMENT_ISLAND_APPROACH;
    element_island.direction = (direction > 0) ? 1 : -1;
    element_island.stage_since_ms = now_ms;
    element_island.total_since_ms = now_ms;
    element_island.last_evidence_ms = now_ms;
    element_island.start_l = encoder_get_total(MOTOR_1);
    element_island.start_r = encoder_get_total(MOTOR_2);
    element_island.entry_dev = track_dev;
    element_island.entry_trend = track_trend;
    for(y = 0; y < TRACK_H; y ++)
    {
        element_path_mid[y] = track_mid_fixed[y];
        element_island.halfwidth[y] = element_clamp16((int16)track_half_width[y],
                                      ELEMENT_ISLAND_HALF_MIN, ELEMENT_ISLAND_HALF_MAX);
    }
    element_observation.exit_reason = ELEMENT_EXIT_NONE;
}

static uint8 element_build_island_path(uint32 dt_ms)
{
    uint16 y;
    uint8 any_rows = 0;
    uint8 inner_rows = 0;
    uint8 outer_rows = 0;
    int16 target;
    int16 last;
    int16 delta;
    int16 la = element_clamp16((int16)track_lookahead_row,
                               TRACK_LOOKAHEAD_MIN, TRACK_LOOKAHEAD_MAX);
    int16 near = la + 25;
    int16 step = element_round16(ELEMENT_PATH_SLEW_REF *
                                 element_clampf((float)dt_ms / 20.0f, 0.05f, 2.0f));
    if(near > (TRACK_H - 1)) { near = TRACK_H - 1; }
    if(step < 1) { step = 1; }

    for(y = TRACK_LOOKAHEAD_MIN; y < TRACK_H; y ++)
    {
        uint8 left_measured = (TRACK_EDGE_MEASURED == track_left_src[y]);
        uint8 right_measured = (TRACK_EDGE_MEASURED == track_right_src[y]);
        uint8 inner = (element_island.direction > 0) ? left_measured : right_measured;
        uint8 outer = (element_island.direction > 0) ? right_measured : left_measured;
        last = element_path_mid[y];

        /* Watchdog evidence must be spatially near the ordinary control row. */
        if((y >= (near - 10)) && (y <= (near + 10)))
        {
            if(inner) { inner_rows ++; }
            if(outer) { outer_rows ++; }
            if(inner || outer) { any_rows ++; }
        }

        if(inner)
        {
            target = (element_island.direction > 0) ?
                     (int16)track_left[y] + element_island.halfwidth[y] :
                     (int16)track_right[y] - element_island.halfwidth[y];
        }
        else if(outer)
        {
            target = (element_island.direction > 0) ?
                     (int16)track_right[y] - element_island.halfwidth[y] :
                     (int16)track_left[y] + element_island.halfwidth[y];
        }
        else
        {
            target = last;  /* Prediction only; the caller enforces the evidence budget. */
        }

        target = element_clamp16(target, 0, TRACK_W - 1);
        delta = element_clamp16(target - last, -step, step);
        element_path_mid[y] = (uint8)element_clamp16(last + delta, 0, TRACK_W - 1);
    }
    element_observation.island_inner_rows = inner_rows;
    element_observation.island_outer_rows = outer_rows;
    return any_rows;
}

static void element_island_path_deviation(int16 *dev, int16 *trend)
{
    int16 la = element_clamp16((int16)track_lookahead_row,
                               TRACK_LOOKAHEAD_MIN, TRACK_LOOKAHEAD_MAX);
    int16 near = la + 25;
    int16 far_mid;
    int16 near_mid;
    if(near > (TRACK_H - 1)) { near = TRACK_H - 1; }
    far_mid = element_path_mid[la];
    near_mid = element_path_mid[near];
    *dev = element_clamp16(far_mid - TRACK_W / 2, -94, 93);
    *trend = element_clamp16(far_mid - near_mid, -80, 80);
}

static void element_island_update(uint32 now_ms, uint32 dt_ms)
{
    uint32 elapsed;
    int32 total_distance;
    uint8 evidence_rows;
    int16 guide_dev;
    int16 guide_trend;
    float blend;

    if(ELEMENT_ISLAND_IDLE == element_island.stage) { return; }
    total_distance = element_distance_from(element_island.start_l, element_island.start_r);

    if(ELEMENT_ISLAND_APPROACH == element_island.stage)
    {
        elapsed = now_ms - element_island.stage_since_ms;
        if((elapsed >= ELEMENT_ISLAND_APPROACH_MS) ||
           (TRACK_PATH_WHITEOUT_FOLLOW == track_path_state) ||
           (TRACK_PATH_LOST == track_path_state))
        {
            element_island.stage = ELEMENT_ISLAND_ENTER;
            element_island.stage_since_ms = now_ms;
            element_island.last_evidence_ms = now_ms;
            element_island.last_evidence_distance = total_distance;
            element_island.enter_start_distance = total_distance;
        }
        else if(elapsed > ELEMENT_ISLAND_APPROACH_MAX_MS)
        {
            element_island.stage = ELEMENT_ISLAND_IDLE;
            element_island.cooldown_until_ms = now_ms + ELEMENT_COOLDOWN_MS;
            return;
        }
        else
        {
            element_guide_common(ELEMENT_ROUNDABOUT, ELEMENT_ISLAND_APPROACH,
                                 element_observation.island_confidence,
                                 ELEMENT_ISLAND_APPROACH_LIMIT,
                                 now_ms, element_island.stage_since_ms,
                                 element_island.start_l, element_island.start_r);
            element_guidance.direction = element_island.direction;
            return;
        }
    }

    if((ELEMENT_ISLAND_ENTER == element_island.stage) ||
       (ELEMENT_ISLAND_CIRCLE == element_island.stage))
    {
        elapsed = now_ms - element_island.total_since_ms;
        if((elapsed > ELEMENT_ISLAND_MAX_MS) || (total_distance > ELEMENT_ISLAND_MAX_CNT))
        {
            element_guide_common(ELEMENT_ROUNDABOUT, element_island.stage,
                                 element_observation.island_confidence, 0,
                                 now_ms, element_island.stage_since_ms,
                                 element_island.start_l, element_island.start_r);
            element_guidance.direction = element_island.direction;
            element_guidance.stop_request = 1;
            element_guidance.exit_reason = (elapsed > ELEMENT_ISLAND_MAX_MS) ?
                                           ELEMENT_EXIT_TIME_BUDGET : ELEMENT_EXIT_DISTANCE_BUDGET;
            element_observation.exit_reason = element_guidance.exit_reason;
            element_island.stage = ELEMENT_ISLAND_IDLE;
            element_island.cooldown_until_ms = now_ms + ELEMENT_COOLDOWN_MS;
            return;
        }

        evidence_rows = element_build_island_path(dt_ms);
        if(evidence_rows >= 2U)
        {
            element_island.last_evidence_ms = now_ms;
            element_island.last_evidence_distance = total_distance;
        }
        if(((now_ms - element_island.last_evidence_ms) > ELEMENT_ISLAND_INNER_LOSS_MS) ||
           ((total_distance - element_island.last_evidence_distance) > ELEMENT_ISLAND_INNER_LOSS_CNT))
        {
            element_guide_common(ELEMENT_ROUNDABOUT, element_island.stage,
                                 element_observation.island_confidence, 0,
                                 now_ms, element_island.stage_since_ms,
                                 element_island.start_l, element_island.start_r);
            element_guidance.direction = element_island.direction;
            element_guidance.stop_request = 1;
            element_guidance.exit_reason = ELEMENT_EXIT_INNER_LOST;
            element_observation.exit_reason = ELEMENT_EXIT_INNER_LOST;
            element_island.stage = ELEMENT_ISLAND_IDLE;
            element_island.cooldown_until_ms = now_ms + ELEMENT_COOLDOWN_MS;
            return;
        }

        element_island_path_deviation(&guide_dev, &guide_trend);
        element_guide_common(ELEMENT_ROUNDABOUT, element_island.stage,
                             element_observation.island_confidence,
                             (element_observation.island_inner_rows < 2U) ?
                             ELEMENT_ISLAND_OUTER_LIMIT :
                             ((ELEMENT_ISLAND_ENTER == element_island.stage) ?
                              ELEMENT_ISLAND_ENTER_LIMIT : ELEMENT_ISLAND_CIRCLE_LIMIT),
                             now_ms, element_island.stage_since_ms,
                             element_island.start_l, element_island.start_r);
        element_guidance.direction = element_island.direction;
        element_guidance.path_valid = 1;
        element_guidance.expect_whiteout = 1;
        element_guidance.dev = guide_dev;
        element_guidance.trend = guide_trend;

        if(ELEMENT_ISLAND_ENTER == element_island.stage)
        {
            if(((now_ms - element_island.stage_since_ms) >= ELEMENT_ISLAND_ENTER_MIN_MS) &&
               ((total_distance - element_island.enter_start_distance) >= ELEMENT_ISLAND_ENTER_MIN_CNT))
            {
                element_island.stage = ELEMENT_ISLAND_CIRCLE;
                element_island.stage_since_ms = now_ms;
                element_island.circle_start_distance = total_distance;
                element_island.exit_stable_since_ms = 0;
            }
            return;
        }

        if(((now_ms - element_island.stage_since_ms) >= ELEMENT_ISLAND_CIRCLE_MIN_MS) &&
           ((total_distance - element_island.circle_start_distance) >= ELEMENT_ISLAND_CIRCLE_MIN_CNT) &&
           ((now_ms - element_island_candidate.last_seen_ms) >= ELEMENT_ISLAND_EXIT_GAP_MS) &&
           element_path_recovered() && track_control_valid &&
           (track_trend <= 30) && (track_trend >= -30) &&
           (element_abs32(track_dev - guide_dev) <= 40))
        {
            if(0U == element_island.exit_stable_since_ms)
            {
                element_island.exit_stable_since_ms = now_ms;
            }
            if((now_ms - element_island.exit_stable_since_ms) >= ELEMENT_ISLAND_EXIT_STABLE_MS)
            {
                element_island.exit_start_dev = guide_dev;
                element_island.exit_start_trend = guide_trend;
                element_island.exit_dev = guide_dev;
                element_island.exit_trend = guide_trend;
                element_island.exit_stable_since_ms = 0;
                element_island.stage = ELEMENT_ISLAND_EXIT;
                element_island.stage_since_ms = now_ms;
            }
        }
        else
        {
            element_island.exit_stable_since_ms = 0;
        }
        return;
    }

    if(ELEMENT_ISLAND_EXIT == element_island.stage)
    {
        elapsed = now_ms - element_island.stage_since_ms;
        element_guide_common(ELEMENT_ROUNDABOUT, ELEMENT_ISLAND_EXIT,
                             element_observation.island_confidence,
                             ELEMENT_ISLAND_CIRCLE_LIMIT,
                             now_ms, element_island.stage_since_ms,
                             element_island.start_l, element_island.start_r);
        element_guidance.direction = element_island.direction;
        element_guidance.path_valid = 1;
        element_guidance.expect_whiteout = 1;

        if(element_path_recovered() && track_control_valid)
        {
            if(0U == element_island.exit_stable_since_ms)
            {
                element_island.exit_stable_since_ms = now_ms;
            }
            blend = element_clampf((float)elapsed /
                                   (float)ELEMENT_ISLAND_EXIT_BLEND_MS, 0.0f, 1.0f);
            element_island.exit_dev = element_round16((float)element_island.exit_start_dev +
                                  ((float)track_dev - element_island.exit_start_dev) * blend);
            element_island.exit_trend = element_round16((float)element_island.exit_start_trend +
                                    ((float)track_trend - element_island.exit_start_trend) * blend);
            element_guidance.dev = element_island.exit_dev;
            element_guidance.trend = element_island.exit_trend;
            if((elapsed >= ELEMENT_ISLAND_EXIT_BLEND_MS) &&
               ((now_ms - element_island.exit_stable_since_ms) >= ELEMENT_ISLAND_EXIT_STABLE_MS))
            {
                element_island.stage = ELEMENT_ISLAND_IDLE;
                element_island.cooldown_until_ms = now_ms + ELEMENT_COOLDOWN_MS;
                element_candidate_reset(&element_island_candidate, now_ms);
                element_observation.exit_reason = ELEMENT_EXIT_COMPLETE;
                element_guidance.exit_reason = ELEMENT_EXIT_COMPLETE;
            }
        }
        else
        {
            /* Hold the last blend during a short dropout; never re-enter CIRCLE from EXIT. */
            element_island.exit_stable_since_ms = 0;
            element_guidance.dev = element_island.exit_dev;
            element_guidance.trend = element_island.exit_trend;
            if(elapsed >= ELEMENT_ISLAND_EXIT_ABORT_MS)
            {
                element_guidance.base_limit = 0;
                element_guidance.stop_request = 1;
                element_guidance.exit_reason = ELEMENT_EXIT_TIME_BUDGET;
                element_observation.exit_reason = ELEMENT_EXIT_TIME_BUDGET;
                element_island.stage = ELEMENT_ISLAND_IDLE;
                element_island.cooldown_until_ms = now_ms + ELEMENT_COOLDOWN_MS;
            }
        }
    }
}

static void element_publish_observation(uint32 now_ms)
{
    if((ELEMENT_CROSS == element_guidance.type) && element_guidance.active)
    {
        element_observation.cross_state = element_guidance.state;
        element_observation.cross_state_ms = element_guidance.state_ms;
    }
    else
    {
        element_observation.cross_state = element_cross_candidate.state;
        element_observation.cross_state_ms = element_elapsed16(now_ms,
                                             element_cross_candidate.since_ms);
    }

    if((ELEMENT_ROUNDABOUT == element_guidance.type) && element_guidance.active)
    {
        element_observation.island_state = element_guidance.state;
        element_observation.island_state_ms = element_guidance.state_ms;
        element_observation.island_direction = element_island.direction;
    }
    else
    {
        element_observation.island_state = element_island_candidate.state;
        element_observation.island_state_ms = element_elapsed16(now_ms,
                                              element_island_candidate.since_ms);
        if(0 != track_element_features.island_direction)
        {
            element_observation.island_direction = track_element_features.island_direction;
        }
        else if(ELEMENT_OBS_IDLE == element_island_candidate.state)
        {
            element_observation.island_direction = 0;
        }
    }

    element_observation.active_type = element_guidance.type;
    element_observation.active_state = element_guidance.state;
    element_observation.active_distance = element_guidance.state_distance;
    element_observation.shadow_only = (uint8)((0 == element_cross_enabled) &&
                                              (0 == element_island_enabled));
}

void element_reset(void)
{
    uint16 y;
    memset(&element_observation, 0, sizeof(element_observation));
    memset(&element_guidance, 0, sizeof(element_guidance));
    memset(&element_cross_candidate, 0, sizeof(element_cross_candidate));
    memset(&element_island_candidate, 0, sizeof(element_island_candidate));
    memset(&element_cross, 0, sizeof(element_cross));
    memset(&element_island, 0, sizeof(element_island));
    element_cross_enabled = ELEMENT_CROSS_ACTIVE_DEFAULT;
    element_island_enabled = ELEMENT_ISLAND_ACTIVE_DEFAULT;
    element_forced_island_direction = 0;
    element_running = 0;
    element_cross_ref_dev = 0;
    element_cross_ref_trend = 0;
    element_cross_ref_ms = 0;
    element_cross_ref_valid = 0;
    element_guidance.base_limit = ELEMENT_BASE_UNLIMITED;
    element_observation.shadow_only = 1;
    for(y = 0; y < TRACK_H; y ++)
    {
        element_path_mid[y] = track_mid_fixed[y];
    }
}

void element_init(void)
{
    element_reset();
}

void element_update(uint32 frame_id, uint32 now_ms, uint8 running)
{
    uint32 dt_ms;
    uint32 cross_confidence;
    uint32 island_confidence;

    if((0 != element_observation.frame_id) &&
       (frame_id == element_observation.frame_id))
    {
        return;
    }

    dt_ms = now_ms - element_observation.update_ms;
    if((0U == element_observation.update_ms) || (0U == dt_ms)) { dt_ms = 20U; }
    if(dt_ms > 40U) { dt_ms = 40U; }
    memset(&element_guidance, 0, sizeof(element_guidance));
    element_guidance.base_limit = ELEMENT_BASE_UNLIMITED;
    element_observation.island_inner_rows = 0;
    element_observation.island_outer_rows = 0;
    element_running = running;

    element_cross_reference_update(now_ms);
    element_candidate_update(&element_cross_candidate, track_cross_flag, now_ms,
                             ELEMENT_CROSS_CONFIRM_MS);
    element_candidate_update(&element_island_candidate, track_island_flag, now_ms,
                             ELEMENT_ISLAND_CONFIRM_MS);

    cross_confidence = (uint32)track_element_features.cross_rows * 2U +
                       (uint32)track_element_features.cross_span +
                       (uint32)track_element_features.cross_ratio_max / 10U;
    island_confidence = (uint32)track_element_features.island_rows * 10U +
                        (uint32)track_element_features.island_span * 2U +
                        (uint32)track_element_features.island_gap_avg;
    if(0 != track_element_features.island_direction) { island_confidence += 15U; }
    element_observation.cross_confidence = element_clamp100(cross_confidence);
    element_observation.island_confidence = element_clamp100(island_confidence);
    if((0 != track_element_features.island_direction) &&
       (ELEMENT_ISLAND_IDLE == element_island.stage))
    {
        element_observation.island_direction = track_element_features.island_direction;
    }

    if(0 == running)
    {
        if((ELEMENT_CROSS_IDLE != element_cross.stage) ||
           (ELEMENT_ISLAND_IDLE != element_island.stage))
        {
            element_observation.exit_reason = ELEMENT_EXIT_DISABLED;
        }
        element_cross.stage = ELEMENT_CROSS_IDLE;
        element_island.stage = ELEMENT_ISLAND_IDLE;
    }
    else
    {
        if((ELEMENT_CROSS_IDLE == element_cross.stage) &&
           (ELEMENT_ISLAND_IDLE == element_island.stage))
        {
            uint8 cross_ready = (uint8)(element_cross_enabled &&
                                (ELEMENT_OBS_CONFIRMED == element_cross_candidate.state) &&
                                ((int32)(now_ms - element_cross.cooldown_until_ms) >= 0));
            uint8 island_ready = (uint8)(element_island_enabled &&
                                 (ELEMENT_OBS_CONFIRMED == element_island_candidate.state) &&
                                 (0 != element_observation.island_direction) &&
                                 ((int32)(now_ms - element_island.cooldown_until_ms) >= 0));
            if(island_ready)
            {
                /* Island geometry is more specific than a generic whiteout cross. */
                element_island_start(now_ms);
            }
            else if(cross_ready)
            {
                element_cross_start(now_ms);
            }
        }

        if(ELEMENT_ISLAND_IDLE != element_island.stage)
        {
            element_island_update(now_ms, dt_ms);
        }
        else if(ELEMENT_CROSS_IDLE != element_cross.stage)
        {
            element_cross_update(now_ms);
        }
    }

    element_observation.frame_id = frame_id;
    element_observation.update_ms = now_ms;
    element_publish_observation(now_ms);
}

void element_toggle_cross(void)
{
    if(element_running) { return; }
    element_cross_enabled = (0 == element_cross_enabled) ? 1 : 0;
    element_cross.stage = ELEMENT_CROSS_IDLE;
    element_observation.shadow_only = (uint8)((0 == element_cross_enabled) &&
                                              (0 == element_island_enabled));
}

void element_toggle_island(void)
{
    if(element_running) { return; }
    element_island_enabled = (0 == element_island_enabled) ? 1 : 0;
    element_island.stage = ELEMENT_ISLAND_IDLE;
    element_observation.shadow_only = (uint8)((0 == element_cross_enabled) &&
                                              (0 == element_island_enabled));
}

void element_cycle_island_direction(void)
{
    if(element_running) { return; }
    if(0 == element_forced_island_direction) { element_forced_island_direction = 1; }
    else if(element_forced_island_direction > 0) { element_forced_island_direction = -1; }
    else { element_forced_island_direction = 0; }
}

uint8 element_get_cross_enabled(void) { return element_cross_enabled; }
uint8 element_get_island_enabled(void) { return element_island_enabled; }
int8 element_get_forced_island_direction(void) { return element_forced_island_direction; }
uint8 element_get_cross_state(void) { return element_observation.cross_state; }
uint8 element_get_island_state(void) { return element_observation.island_state; }
int8 element_get_island_direction(void) { return element_observation.island_direction; }
uint8 element_get_cross_confidence(void) { return element_observation.cross_confidence; }
uint8 element_get_island_confidence(void) { return element_observation.island_confidence; }
