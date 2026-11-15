#include "selftest.h"
#include "board_config.h"
#include "motor.h"
#include "encoder.h"

/* 8 candidate pins: brushed motor connector P5 (4 pins) + P6 (4 pins) */
static pwm_channel_enum test_ch[8] =
{
    ATOM0_CH0_P21_2, ATOM0_CH1_P21_3, ATOM0_CH2_P21_4, ATOM0_CH3_P21_5,
    ATOM0_CH4_P02_4, ATOM0_CH5_P02_5, ATOM0_CH6_P02_6, ATOM0_CH7_P02_7,
};

static const char *test_name[8] =
{
    "P21_2", "P21_3", "P21_4", "P21_5", "P02_4", "P02_5", "P02_6", "P02_7"
};

/* 4 encoder signal pins that we believe are used by the two wheels */
static gpio_pin_enum enc_probe_pin[4] = { P10_1, P10_3, P20_0, P20_3 };
static const char   *enc_probe_name[4] = { "P10_1", "P10_3", "P20_0", "P20_3" };

/*-------------------------------------------------------------------------------------------------------------------
 * brief   raw GPIO scan of the 4 encoder pins (does not use the timer at all)
 * note    turn LEFT wheel, then RIGHT wheel, during the 20 s window.
 *         The two pins whose counters increase are the A/B lines of an encoder.
 *         If ALL stay 0 -> the encoder has no signal (power / wiring /复用电阻).
 *------------------------------------------------------------------------------------------------------------------*/
void selftest_encoder_gpio(void)
{
    int32  edge[4] = { 0, 0, 0, 0 };
    uint8  last[4];
    uint8  now;
    uint8  i;
    int32  t;

    printf("\r\n==== ENCODER PIN SCAN (GPIO, 20 s) ====\r\n");
    printf("Turn LEFT wheel by hand ~10 s, then RIGHT wheel ~10 s\r\n");

    for(i = 0; i < 4; i ++)
    {
        gpio_init(enc_probe_pin[i], GPI, 0, GPI_PULL_UP);
        last[i] = gpio_get_level(enc_probe_pin[i]);
    }

    for(t = 0; t < 20000; t ++)
    {
        for(i = 0; i < 4; i ++)
        {
            now = gpio_get_level(enc_probe_pin[i]);
            if(now != last[i])
            {
                edge[i] ++;
                last[i] = now;
            }
        }
        if(0 == (t % 500))
        {
            printf("edges %s=%d %s=%d %s=%d %s=%d\r\n",
                   enc_probe_name[0], (int)edge[0], enc_probe_name[1], (int)edge[1],
                   enc_probe_name[2], (int)edge[2], enc_probe_name[3], (int)edge[3]);
        }
        system_delay_ms(1);
    }
    printf("scan done : %s=%d %s=%d %s=%d %s=%d\r\n",
           enc_probe_name[0], (int)edge[0], enc_probe_name[1], (int)edge[1],
           enc_probe_name[2], (int)edge[2], enc_probe_name[3], (int)edge[3]);
    printf("the two pins that counted are the encoder A/B lines\r\n");
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   encoder self test with the GPT12 timer (5 s)
 *------------------------------------------------------------------------------------------------------------------*/
void selftest_encoder(void)
{
    uint16 i;
    printf("\r\n==== ENCODER TIMER TEST ====\r\n");
    printf("LEFT  wheel : ENC4 connector (P14) P20_3/P20_0 -> TIM6\r\n");
    printf("RIGHT wheel : ENC2 connector (P12) P10_3/P10_1 -> TIM5\r\n");
    printf("Turn LEFT wheel by hand, watch L ; then RIGHT wheel, watch R\r\n");

    for(i = 0; i < 25; i ++)
    {
        printf("L=%d  R=%d\r\n", encoder_get_left_raw(), encoder_get_right_raw());
        system_delay_ms(200);
    }
    encoder_clear_all();
    printf("encoder selftest done\r\n");
}

/*-------------------------------------------------------------------------------------------------------------------
 * brief   motor pin self test: 4 pairs x 4 level combos
 * note    CAR MUST BE LIFTED, wheels in the air
 * how to  only the "one pin = 40% PWM, other pin = 0" combo makes a wheel spin smoothly;
 *         that pin is the PWM pin, the other one is the DIR pin.
 *------------------------------------------------------------------------------------------------------------------*/
void selftest_motor(void)
{
    uint8 i, k, a, b;

    printf("\r\n==== MOTOR PIN SELFTEST (lift the car!) ====\r\n");
    for(i = 0; i < 8; i ++)
    {
        printf("pwm init %d : %s\r\n", i + 1, test_name[i]);
        pwm_init(test_ch[i], MOTOR_PWM_FREQ, 0);
    }
    system_delay_ms(300);

    for(k = 0; k < 4; k ++)
    {
        a = k * 2;
        b = k * 2 + 1;
        printf("\r\n---- PAIR %d : %s / %s ----\r\n", k + 1, test_name[a], test_name[b]);

        printf(" [%d-1] %s=40%%PWM  %s=0\r\n", k + 1, test_name[a], test_name[b]);
        pwm_set_duty(test_ch[a], 4000);
        pwm_set_duty(test_ch[b], 0);
        system_delay_ms(1500);
        pwm_set_duty(test_ch[a], 0);
        system_delay_ms(800);

        printf(" [%d-2] %s=0  %s=40%%PWM\r\n", k + 1, test_name[a], test_name[b]);
        pwm_set_duty(test_ch[a], 0);
        pwm_set_duty(test_ch[b], 4000);
        system_delay_ms(1500);
        pwm_set_duty(test_ch[b], 0);
        system_delay_ms(800);

        printf(" [%d-3] %s=100%%  %s=0\r\n", k + 1, test_name[a], test_name[b]);
        pwm_set_duty(test_ch[a], MOTOR_DUTY_MAX);
        pwm_set_duty(test_ch[b], 0);
        system_delay_ms(1200);
        pwm_set_duty(test_ch[a], 0);
        system_delay_ms(800);

        printf(" [%d-4] %s=0  %s=100%%\r\n", k + 1, test_name[a], test_name[b]);
        pwm_set_duty(test_ch[a], 0);
        pwm_set_duty(test_ch[b], MOTOR_DUTY_MAX);
        system_delay_ms(1200);
        pwm_set_duty(test_ch[b], 0);
        system_delay_ms(1000);
    }

    for(i = 0; i < 8; i ++)
    {
        pwm_set_duty(test_ch[i], 0);
    }
    printf("\r\nmotor selftest done. Note which pair / combo spins LEFT and which spins RIGHT\r\n");
}
