#ifndef _motor_encoder_h_
#define _motor_encoder_h_

#include "zf_common_headfile.h"

#define ENCODER_SAMPLE_MS (20)
#define PWM_DUTY_MAX (10000)
#define MOTOR_1 (0)
#define MOTOR_2 (1)

void motor_encoder_init(void);
void motor_set_duty(int motor, int16 duty);
void motor_stop(int motor);
void motor_brake(int motor);
void encoder_update(void);
int16 encoder_get_delta(int motor);
int32 encoder_get_total(int motor);

#endif
