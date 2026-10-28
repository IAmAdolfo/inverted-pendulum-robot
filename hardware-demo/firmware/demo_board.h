#ifndef DEMO_BOARD_H
#define DEMO_BOARD_H
#include <stdbool.h>
#include "main.h"
bool demo_board_init(TIM_HandleTypeDef *encoder,UART_HandleTypeDef *uart);
void demo_board_poll(void);
void demo_emergency_stop(void);
#endif
