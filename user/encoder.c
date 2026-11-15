#include "encoder.h"
#include "board_config.h"

/*-------------------------------------------------------------------------------------------------------------------
 * brief   encoder init
 * note    left  wheel = connector ENC4 (P14) P20_3 / P20_0 -> TIM6
 *         right wheel = connector ENC2 (P12) P10_3 / P10_1 -> TIM5
 *         TIM5 / TIM6 do not occupy ERU channels (camera uses ERU ch2/ch3)
 *------------------------------------------------------------------------------------------------------------------*/
void encoder_init(void)
{
#if ENC_USE_QUADRATURE
    encoder_quad_init(ENC_LEFT_TIM,  ENC_LEFT_CH1,  ENC_LEFT_CH2);
    encoder_quad_init(ENC_RIGHT_TIM, ENC_RIGHT_CH1, ENC_RIGHT_CH2);
#else
    encoder_dir_init(ENC_LEFT_TIM,  ENC_LEFT_CH1,  ENC_LEFT_CH2);
    encoder_dir_init(ENC_RIGHT_TIM, ENC_RIGHT_CH1, ENC_RIGHT_CH2);
#endif
    encoder_clear_all();
}

int16 encoder_get_left_raw(void)
{
    int16 count = encoder_get_count(ENC_LEFT_TIM);
#if ENC_LEFT_REVERSE
    count = -count;
#endif
    return count;
}

int16 encoder_get_right_raw(void)
{
    int16 count = encoder_get_count(ENC_RIGHT_TIM);
#if ENC_RIGHT_REVERSE
    count = -count;
#endif
    return count;
}

void encoder_clear_all(void)
{
    encoder_clear_count(ENC_LEFT_TIM);
    encoder_clear_count(ENC_RIGHT_TIM);
}
