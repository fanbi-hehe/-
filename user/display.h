#ifndef _display_h_
#define _display_h_

#include "zf_common_headfile.h"

/* view modes
 * 0 : grey picture
 * 1 : binary picture (dynamic threshold)
 * 2 : binary picture + mid line + lookahead point
 * 3 : text / parameters page
 */
void display_init(void);
void display_set_mode(uint8 mode);
uint8 display_get_mode(void);
void display_frame(uint32 frame);

#endif
