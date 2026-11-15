#ifndef _control_h_
#define _control_h_

#include "zf_common_headfile.h"

/* control layer: encoder speed loop (PID) + differential steering
 *
 * unit of speed : encoder counts per 10 ms control period
 *   (TIM5/TIM6 pulse+direction mode counts rising edges, so the number
 *    depends on the encoder resolution, calibrate on the real car)
 */

void  control_init(void);                   /* encoder + motor + 10 ms PIT */
void  control_set_base(int16 speed);        /* base speed  (counts/10 ms)      */
void  control_set_steer(int16 steer);       /* steer       (counts/10 ms)      */
void  control_set_run(uint8 run);           /* 1 = closed loop, 0 = motors off */
void  control_tick(void);                   /* called from the 10 ms PIT ISR   */

int16 control_get_base(void);
int16 control_get_steer(void);
int16 control_get_speed_l(void);
int16 control_get_speed_r(void);
int16 control_get_out_l(void);
int16 control_get_out_r(void);
uint8 control_get_run(void);
uint8 control_get_fault(void);

#endif
