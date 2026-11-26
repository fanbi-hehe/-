#include "vision_test_adapter.h"
#include "code/track.h"
#include "code/element.h"

uint8 mt9v03x_image[TRACK_H][TRACK_W];
volatile uint32 system_tick_ms;

void test_vision_clear(void)
{
    track_clear();
    element_reset();
}

void test_vision_process(const uint8 *image, uint32 frame_id, uint32 now_ms)
{
    memcpy(mt9v03x_image, image, TRACK_W * TRACK_H);
    system_tick_ms = now_ms;
    track_process_frame(image, frame_id, now_ms);
    element_update(frame_id, now_ms, 1);
}
