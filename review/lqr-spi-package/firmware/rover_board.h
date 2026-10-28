/* Integration entry points: make configures the board adapter while disarmed;
   poll performs sensor acquisition outside the controller snapshot callbacks. */
#ifndef ROVER_BOARD_H
#define ROVER_BOARD_H
#include "rover_stm32.h"
bool rover_board_make(RoverBoard *board);
void rover_board_poll(void);
#endif
