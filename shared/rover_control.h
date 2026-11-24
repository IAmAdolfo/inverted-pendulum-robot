#ifndef ROVER_CONTROL_H
#define ROVER_CONTROL_H
#include "rover_types.h"
#include "rover_motor.h"
#include "rover_encoder.h"
#include "rover_odometry.h"
float rover_lqr(const RoverConfig *c, const RoverState *x, const RoverState *ref);
RoverStatus rover_step(const RoverConfig *c, const RoverState *x,
                      const RoverState *ref, const float wheel_rad_s[2],
                      float battery_V, float dt, RoverCommand *out);
#endif
