#ifndef _motor_h_
#define _motor_h_

#include "zf_common_headfile.h"

void motor_init(void);
void motor_set(int16 duty_l, int16 duty_r);
void motor_stop(void);

#endif
