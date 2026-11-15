#include "motor.h"
#include "board_config.h"

typedef struct
{
    pwm_channel_enum pwm;
    gpio_pin_enum    dir;
    uint8            reverse;
}motor_pin_struct;

static motor_pin_struct motor_pin[2] =
{
    { MOTOR_L_PWM, MOTOR_L_DIR, MOTOR_L_REVERSE },
    { MOTOR_R_PWM, MOTOR_R_DIR, MOTOR_R_REVERSE },
};

/*-------------------------------------------------------------------------------------------------------------------
 * brief   single motor output
 * param   index  0 = left, 1 = right
 * param   duty   -10000 ~ 10000, sign = direction
 *------------------------------------------------------------------------------------------------------------------*/
static void motor_output(uint8 index, int16 duty)
{
    uint8  dir_level = 0;
    uint32 pwm_duty  = 0;

    if(duty >= 0)
    {
        dir_level = motor_pin[index].reverse ? 1 : 0;
        pwm_duty  = (uint32)duty;
    }
    else
    {
        dir_level = motor_pin[index].reverse ? 0 : 1;
        pwm_duty  = (uint32)(-duty);
    }

    if(pwm_duty > MOTOR_DUTY_MAX)
    {
        pwm_duty = MOTOR_DUTY_MAX;
    }

    gpio_set_level(motor_pin[index].dir, dir_level ? GPIO_HIGH : GPIO_LOW);
    pwm_set_duty(motor_pin[index].pwm, pwm_duty);
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   motor init, output 0 at power on
 *------------------------------------------------------------------------------------------------------------------*/
void motor_init(void)
{
    uint8 i;
    for(i = 0; i < 2; i ++)
    {
        pwm_init(motor_pin[i].pwm, MOTOR_PWM_FREQ, 0);
        gpio_init(motor_pin[i].dir, GPO, 0, GPO_PUSH_PULL);
    }
    motor_stop();
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   set both wheels
 * param   duty_l  left  -10000 ~ 10000
 * param   duty_r  right -10000 ~ 10000
 *------------------------------------------------------------------------------------------------------------------*/
void motor_set(int16 duty_l, int16 duty_r)
{
    motor_output(0, duty_l);
    motor_output(1, duty_r);
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   stop both wheels
 *------------------------------------------------------------------------------------------------------------------*/
void motor_stop(void)
{
    motor_output(0, 0);
    motor_output(1, 0);
}
