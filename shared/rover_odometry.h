#ifndef ROVER_ODOMETRY_H
#define ROVER_ODOMETRY_H
#include "rover_encoder.h"
/* Hardware-independent differential feedback; left then right. */
typedef struct {
    RoverEncoder wheel[2];
    float velocity[2], position, speed, heading, yaw_rate;
    float x_m, y_m;
} RoverOdometry;
bool rover_odometry_init(RoverOdometry *o,const uint32_t count[2],
                         const uint32_t arr[2],const int sign[2]);
bool rover_odometry_update(RoverOdometry *o,const uint32_t count[2],float dt,
                           float track,float tau,const RoverConfig *c);
#endif
