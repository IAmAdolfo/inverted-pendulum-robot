#ifndef PC_SIM_CONTROLLER_PARAMETERS_H
#define PC_SIM_CONTROLLER_PARAMETERS_H
#include "rover_control.h"
/* Override the simulation operating range only; STM32 firmware keeps 10 V. */
#define ROVER_BATTERY_MIN_V 8.0f
#include "../shared/rover_config.h"
/* Edit shared/rover_config.h, then Rebuild C controller.
 * STM32 requires a separate rebuild and flash to use those edits. */
static const RoverConfig PC_SIM_CONFIG = ROVER_CONFIG_INITIALIZER;
#endif
