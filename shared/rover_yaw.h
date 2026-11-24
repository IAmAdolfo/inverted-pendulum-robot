#ifndef ROVER_YAW_H
#define ROVER_YAW_H
#include <stdbool.h>
bool rover_yaw_command(double kp,double kd,double inertia,double cap,double ref,double ref_rate,double ref_accel,double heading,double rate,double *out);
bool rover_yaw_allocate(double force,double moment,double left_current,double right_current,double track,double conversion,double out[7]);
/* Inputs: base L/R, battery, speed, yaw rate, moment, track, radius,
   ke, R, drag, kt, motor count, duty cap, current cap. Outputs: L/R,
   differential voltage fraction, limited flag. */
bool rover_yaw_mix(const double in[15],bool enabled,double out[4]);
#endif
