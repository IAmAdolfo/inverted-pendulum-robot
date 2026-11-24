#ifndef ROVER_TRAJECTORY_H
#define ROVER_TRAJECTORY_H
#include <stdbool.h>
typedef struct { double position,velocity,acceleration,jerk; bool completed; } RoverTrajectoryReference;
/* Scalar rest-to-rest quintic, in meters or radians. */
bool rover_trajectory_evaluate(double start,double end,double duration,double start_time,double time,RoverTrajectoryReference *out);
#endif
