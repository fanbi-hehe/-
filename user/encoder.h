#ifndef _encoder_h_
#define _encoder_h_

#include "zf_common_headfile.h"

void  encoder_init(void);
int16 encoder_get_left_raw(void);
int16 encoder_get_right_raw(void);
void  encoder_clear_all(void);

#endif
