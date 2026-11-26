#include "code/element.h"

/*
 * Interface-only module: cross and roundabout handling was removed.
 * No state is kept and no guidance is produced.
 */

void element_reset (void)
{
}

void element_init (void)
{
    element_reset();
}

void element_update (uint32 frame_id, uint32 now_ms, uint8 running)
{
    (void)frame_id;
    (void)now_ms;
    (void)running;
}
