#ifndef ZF_COMMON_HEADFILE_H
#define ZF_COMMON_HEADFILE_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

typedef uint8_t uint8;
typedef int8_t int8;
typedef uint16_t uint16;
typedef int16_t int16;
typedef uint32_t uint32;
typedef int32_t int32;
typedef volatile uint8_t vuint8;

#define MT9V03X_W (188)
#define MT9V03X_H (120)
#define TRUE (1)
#define FALSE (0)

extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];

void interrupt_global_disable(void);
void interrupt_global_enable(uint8 enable);

#endif
