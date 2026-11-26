#ifndef _ELEMENT_H_
#define _ELEMENT_H_

#include "code/track.h"

/* V5.6 is observation-only. There is deliberately no guidance or motor API. */
#define ELEMENT_CONFIRM_MS             (80U)
#define ELEMENT_CANDIDATE_LOSS_MS      (120U)
#define ELEMENT_CROSS_REF_MAX_AGE      (500U)
#define ELEMENT_CROSS_REF_TOP          (60)
#define ELEMENT_CROSS_REF_BOTTOM       (80)
#define ELEMENT_CROSS_REF_WIDTH_MAX    (180)
#define ELEMENT_CROSS_RATIO            (115)
#define ELEMENT_CROSS_ROWS             (6)
#define ELEMENT_CROSS_BAND_ROWS        (3)
#define ELEMENT_CROSS_EXTEND           (8)
#define ELEMENT_CROSS_WIDE_ADD         (10)
#define ELEMENT_CROSS_COVER            (70)
#define ELEMENT_CROSS_MIN_RUN          (5)
#define ELEMENT_CROSS_NEAR_ROWS        (3)
#define ELEMENT_ISLAND_MIN_ROWS        (3)
#define ELEMENT_ISLAND_DIR_VOTES       (2)

typedef enum
{
    ELEMENT_OBS_IDLE = 0,
    ELEMENT_OBS_CANDIDATE,
    ELEMENT_OBS_CONFIRMED
} element_obs_state_enum;

typedef struct
{
    uint32 frame_id;
    uint32 update_ms;
    uint8  shadow_only;

    uint8  cross_present;
    uint8  cross_state;
    uint8  cross_confidence;
    uint16 cross_state_ms;
    uint8  cross_rows;
    uint8  cross_span;
    int16  cross_top;
    int16  cross_bottom;
    uint16 cross_ratio_max;
    uint8  cross_band_rows;
    int16  cross_left_extend;
    int16  cross_right_extend;
    uint8  cross_reject_whiteout_rows;
    uint8  cross_reject_overflow_rows;

    uint8  island_present;
    uint8  island_state;
    uint8  island_confidence;
    uint16 island_state_ms;
    int8   island_direction;
    uint8  island_rows;
    uint8  island_span;
    int16  island_top;
    int16  island_bottom;
    uint8  island_gap_avg;
    uint8  island_outer_avg;
    uint8  island_reject_overflow_rows;
} element_observation_t;

extern element_observation_t element_observation;

void element_init(void);
void element_reset(void);
void element_update(uint32 frame_id, uint32 now_ms, uint8 running);

#endif
