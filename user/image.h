#ifndef _image_h_
#define _image_h_

#include "zf_common_headfile.h"
#include "board_config.h"

/* results, refreshed by image_process() every frame */
extern uint8 image_threshold;               /* dynamic threshold (otsu)               */
extern int16 image_deviation;               /* mid line - image center, negative = left */
extern uint8 image_left_edge[CAM_H];        /* left  boundary x per row, valid flag   */
extern uint8 image_right_edge[CAM_H];       /* right boundary x per row               */
extern uint8 image_mid_line[CAM_H];         /* mid point x per row                    */
extern uint8 image_edge_valid[CAM_H];       /* 1 = this row has a usable boundary     */
extern uint8 image_lost_flag;               /* 1 = road lost in the near field        */
extern int16 image_dev_norm;                /* deviation normalised by half width, %  */
extern uint8 image_half_width[CAM_H];       /* estimated half road width per row      */
extern uint8 image_mid_fixed[CAM_H];        /* mid line after single-side completion  */
extern uint8 image_cross_flag;              /* 1 = cross / very wide road             */
extern uint8 image_island_flag;             /* 1 = blue island inside the road        */

void image_process(void);

#endif
