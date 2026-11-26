#ifndef _ELEMENT_H_
#define _ELEMENT_H_

#include "code/track.h"

/* Active guidance is compiled in but disabled until real shadow frames are checked. */
#define ELEMENT_CROSS_ACTIVE_DEFAULT   (0)
#define ELEMENT_ISLAND_ACTIVE_DEFAULT  (0)
#define ELEMENT_CROSS_CONFIRM_MS        (80U)
#define ELEMENT_ISLAND_CONFIRM_MS       (80U)
#define ELEMENT_CANDIDATE_LOSS_MS       (120U)
#define ELEMENT_COOLDOWN_MS             (1500U)

#define ELEMENT_CROSS_APPROACH_MS       (160U)
#define ELEMENT_CROSS_TRAVERSE_MAX_MS   (1800U)
#define ELEMENT_CROSS_TRAVERSE_MAX_CNT  (2200)
#define ELEMENT_CROSS_EXIT_MIN_MS       (600U)
#define ELEMENT_CROSS_EXIT_MIN_CNT      (1000)
#define ELEMENT_CROSS_EXIT_GAP_MS       (100U)
#define ELEMENT_CROSS_EXIT_STABLE_MS    (150U)
#define ELEMENT_CROSS_EXIT_BLEND_MS     (200U)
#define ELEMENT_CROSS_EXIT_ABORT_MS     (500U)
#define ELEMENT_CROSS_COOLDOWN_MS       (2500U)
#define ELEMENT_CROSS_APPROACH_LIMIT    (12)
#define ELEMENT_CROSS_TRAVERSE_LIMIT    (12)

#define ELEMENT_ISLAND_APPROACH_MS      (100U)
#define ELEMENT_ISLAND_APPROACH_MAX_MS  (1200U)
#define ELEMENT_ISLAND_ENTER_MIN_MS     (180U)
#define ELEMENT_ISLAND_ENTER_MIN_CNT    (80)
#define ELEMENT_ISLAND_CIRCLE_MIN_MS    (2500U)
#define ELEMENT_ISLAND_CIRCLE_MIN_CNT   (1800)
#define ELEMENT_ISLAND_MAX_MS           (12000U)
#define ELEMENT_ISLAND_MAX_CNT          (6000)
#define ELEMENT_ISLAND_INNER_LOSS_MS    (350U)  /* no usable edge on either side */
#define ELEMENT_ISLAND_INNER_LOSS_CNT   (300)
#define ELEMENT_ISLAND_OUTER_LIMIT      (8)     /* degraded outer-only/blind speed */
#define ELEMENT_ISLAND_EXIT_GAP_MS      (200U)
#define ELEMENT_ISLAND_EXIT_STABLE_MS   (120U)
#define ELEMENT_ISLAND_EXIT_BLEND_MS    (240U)
#define ELEMENT_ISLAND_EXIT_ABORT_MS    (500U)  /* no recovered path: hold, then stop; never re-circle */
#define ELEMENT_ISLAND_APPROACH_LIMIT   (12)
#define ELEMENT_ISLAND_ENTER_LIMIT      (10)
#define ELEMENT_ISLAND_CIRCLE_LIMIT     (12)
#define ELEMENT_BASE_UNLIMITED          (120)

typedef enum
{
    ELEMENT_OBS_IDLE = 0,
    ELEMENT_OBS_CANDIDATE,
    ELEMENT_OBS_CONFIRMED
} element_obs_state_enum;

typedef enum
{
    ELEMENT_CROSS_IDLE = 0,
    ELEMENT_CROSS_CANDIDATE,
    ELEMENT_CROSS_CONFIRMED,
    ELEMENT_CROSS_APPROACH,
    ELEMENT_CROSS_TRAVERSE,
    ELEMENT_CROSS_EXIT
} element_cross_state_enum;

typedef enum
{
    ELEMENT_ISLAND_IDLE = 0,
    ELEMENT_ISLAND_CANDIDATE,
    ELEMENT_ISLAND_CONFIRMED,
    ELEMENT_ISLAND_APPROACH,
    ELEMENT_ISLAND_ENTER,
    ELEMENT_ISLAND_CIRCLE,
    ELEMENT_ISLAND_EXIT
} element_island_state_enum;

typedef enum
{
    ELEMENT_NONE = 0,
    ELEMENT_CROSS,
    ELEMENT_ROUNDABOUT
} element_type_enum;

typedef enum
{
    ELEMENT_EXIT_NONE = 0,
    ELEMENT_EXIT_COMPLETE,
    ELEMENT_EXIT_TIME_BUDGET,
    ELEMENT_EXIT_DISTANCE_BUDGET,
    ELEMENT_EXIT_INNER_LOST,
    ELEMENT_EXIT_DISABLED
} element_exit_reason_enum;

typedef struct
{
    uint8 active;
    uint8 path_valid;
    uint8 expect_whiteout;
    uint8 stop_request;
    uint8 type;
    uint8 state;
    int8 direction;
    uint8 confidence;
    uint16 state_ms;
    int32 state_distance;
    int16 dev;
    int16 trend;
    int16 base_limit;
    uint8 exit_reason;
} element_guidance_t;

typedef struct
{
    uint32 frame_id;
    uint32 update_ms;
    uint8 shadow_only;

    uint8 cross_state;
    uint8 cross_confidence;
    uint16 cross_state_ms;

    uint8 island_state;
    uint8 island_confidence;
    uint16 island_state_ms;
    int8 island_direction;

    uint8 active_type;
    uint8 active_state;
    int32 active_distance;
    uint8 exit_reason;
    uint8 island_inner_rows;
    uint8 island_outer_rows;
} element_observation_t;

extern element_observation_t element_observation;
extern element_guidance_t element_guidance;
extern uint8 element_path_mid[TRACK_H];

void element_init(void);
void element_reset(void);
void element_update(uint32 frame_id, uint32 now_ms, uint8 running);
void element_toggle_cross(void);
void element_toggle_island(void);
void element_cycle_island_direction(void);
uint8 element_get_cross_enabled(void);
uint8 element_get_island_enabled(void);
int8 element_get_forced_island_direction(void);
uint8 element_get_cross_state(void);
uint8 element_get_island_state(void);
int8 element_get_island_direction(void);
uint8 element_get_cross_confidence(void);
uint8 element_get_island_confidence(void);

#endif
