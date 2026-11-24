#ifndef ROVER_TIME_WARP_H
#define ROVER_TIME_WARP_H
#include <stdbool.h>
/* State order is also the native bridge wire order. */
typedef struct { double phase,rate,rate_dot,rate_ddot,weight,raw_p,raw_v,raw_a,p,v,a; bool frozen; } RoverTimeWarp;
bool rover_time_warp_step(RoverTimeWarp *s,double distance,double duration,bool warped,const double x[4],double dt,bool limited);
#endif
