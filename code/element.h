#ifndef _ELEMENT_H_
#define _ELEMENT_H_

#include "zf_common_headfile.h"

/*
 * Cross / roundabout support is intentionally NOT implemented.
 *
 * The element state machines, virtual mid lines, speed/turn limits and the
 * control arbitration that consumed them were removed because the element
 * behaviour could not be validated.  The controller therefore runs on the
 * original track deviation + trend law again.
 *
 * Only this interface is kept: the lifecycle hooks stay in place so callers
 * (main loop) do not change, and a future implementation can be added inside
 * element_update() without touching track.c or control.c.
 */

void element_init(void);
void element_reset(void);
void element_update(uint32 frame_id, uint32 now_ms, uint8 running);

#endif
