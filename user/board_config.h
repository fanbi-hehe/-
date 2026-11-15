#ifndef _board_config_h_
#define _board_config_h_

#include "zf_common_headfile.h"

/*====================================================================================
 *  Board : SeekFree TC264&3CX MainBoard V2.6
 *  Source: TC264_MainBoard_Schematic_V2.6.2.1.pdf
 *          - sheet 3 "pin table"
 *          - sheet 5 "device"  (connector P5 / P6 / P12 / P14)
 *  All pin definitions live in this file only.
 *====================================================================================*/

/*------------------------- Encoder (confirmed from schematic) ----------------------
 * Left  wheel : connector "ENC4" (P14) = P20_3 / P20_0 -> TIM6
 * Right wheel : connector "ENC2" (P12) = P10_3 / P10_1 -> TIM5
 * TIM5 / TIM6 do NOT use ERU channels, so no conflict with camera P02_0/P02_1.
 *----------------------------------------------------------------------------------*/
#define ENC_LEFT_TIM        TIM6_ENCODER
#define ENC_LEFT_CH1        TIM6_ENCODER_CH1_P20_3
#define ENC_LEFT_CH2        TIM6_ENCODER_CH2_P20_0

#define ENC_RIGHT_TIM       TIM5_ENCODER
#define ENC_RIGHT_CH1       TIM5_ENCODER_CH1_P10_3
#define ENC_RIGHT_CH2       TIM5_ENCODER_CH2_P10_1

/* 1 = quadrature (A/B) -> only TIM2/TIM3/TIM4 support, assert in zf_driver_encoder.c line 174
 * 0 = pulse + direction  -> works on TIM5/TIM6, also fine for A/B encoders
 *        (Infineon GPT12 does not need to distinguish the two, see library comment)
 * Our encoders are on TIM5 / TIM6, so this MUST be 0. */
#define ENC_USE_QUADRATURE  0

/* set to 1 if a wheel's count runs backwards when the car moves forward */
#define ENC_LEFT_REVERSE    0
#define ENC_RIGHT_REVERSE   0

/*------------------------- DC motor (default, confirm by selftest) -----------------
 * Brushed motor connector P5 : P21_2 / P21_3 , second pair P21_4 / P21_5
 * Brushed motor connector P6 : P02_4 / P02_5 , second pair P02_6 / P02_7
 * Current default: P5 (EM1, channel A) = left wheel, P6 (EM2, channel B) = right wheel
 * If motor direction is opposite, set xxx_REVERSE to 1 instead of rewiring.
 *----------------------------------------------------------------------------------*/
#define MOTOR_L_PWM         ATOM0_CH0_P21_2
#define MOTOR_L_DIR         P21_3

#define MOTOR_R_PWM         ATOM0_CH4_P02_4
#define MOTOR_R_DIR         P02_5

#define MOTOR_L_REVERSE     0
#define MOTOR_R_REVERSE     0

#define MOTOR_PWM_FREQ      20000       /* 20 kHz */
#define MOTOR_DUTY_MAX      10000       /* full scale duty */

/*------------------------- camera (MT9V03X "ZuanFeng") -----------------------------
 * 188 x 120 grey, 50 fps, config in the library already matches the board.
 * Picture orientation: if the image shows up upside down or mirrored, set ONE of
 * the flags below to 1 (no rewiring needed).
 *----------------------------------------------------------------------------------*/
#define CAM_W               MT9V03X_W
#define CAM_H               MT9V03X_H

#define CAM_ROTATE_180      0           /* whole picture rotated 180 */
#define CAM_MIRROR_X        0           /* left  <-> right */
#define CAM_MIRROR_Y        0           /* top   <-> bottom */

/*------------------------- image processing ----------------------------------------*/
#define IMG_ROI_TOP         40          /* ignore rows above this (room floor) */
#define IMG_LOOKAHEAD_ROW   70          /* row used for the steering deviation */
#define IMG_EDGE_STEP       6           /* per row search window (pixel) */
#define IMG_MIN_WIDTH       25          /* narrower than this -> line lost */
#define IMG_MAX_WIDTH       150         /* wider than this   -> cross / blow out */

/*------------------------- display (IPS200 2.0", 240x320 -> use crosswise) ---------*/
#define DISP_IMG_X          19
#define DISP_IMG_Y          42
#define DISP_IMG_W          282
#define DISP_IMG_H          180
#define DISP_REFRESH_DIV    2           /* refresh panel every N camera frames */

#endif
