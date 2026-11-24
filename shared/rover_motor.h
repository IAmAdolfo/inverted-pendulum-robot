#ifndef ROVER_MOTOR_H
#define ROVER_MOTOR_H
#include "rover_types.h"
RoverStatus rover_force_to_pwm(const RoverConfig *c, float force_N,
                              const float wheel_rad_s[2], float battery_V,
                              RoverCommand *out);
#endif
