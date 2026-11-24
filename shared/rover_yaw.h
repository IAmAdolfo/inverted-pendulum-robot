#ifndef ROVER_YAW_H
#define ROVER_YAW_H
#include <stdbool.h>
bool rover_yaw_command(double kp,double kd,double inertia,double cap,double ref,double ref_rate,double ref_accel,double heading,double rate,double *out);
bool rover_yaw_allocate(double force,double moment,double left_current,double right_current,double track,double conversion,double out[7]);
#endif
