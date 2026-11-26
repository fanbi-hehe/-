#ifndef VISION_TEST_ADAPTER_H
#define VISION_TEST_ADAPTER_H

#include "zf_common_headfile.h"

void test_vision_clear(void);
void test_vision_process(const uint8 *image, uint32 frame_id, uint32 now_ms);

#endif
