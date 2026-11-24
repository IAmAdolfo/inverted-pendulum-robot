#include "rover_control.h"
#include "rover_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void) {
    const RoverConfig c=ROVER_CONFIG_INITIALIZER;
    const uint32_t arr[2]={UINT32_MAX,65535u};
    const int sign[2]={1,1};
    uint32_t count[2]={UINT32_MAX-2u,65533u};
    RoverOdometry o;
    assert(rover_odometry_init(&o,count,arr,sign));
    count[0]=2;count[1]=2;
    assert(rover_odometry_update(&o,count,.01f,.4064f,.03f,&c));
    assert(o.wheel[0].total_counts==5 && o.wheel[1].total_counts==5);
    assert(o.speed>0 && fabsf(o.heading)<1e-6f);
    assert(fabsf(o.velocity[0]-.25f*o.wheel[0].velocity_m_s)<1e-6f);
    count[0]=UINT32_MAX-2u;count[1]=65533u;
    assert(rover_odometry_update(&o,count,.01f,.4064f,0,&c));
    assert(o.speed<0 && fabsf(o.position)<1e-6f);
    count[0]=UINT32_MAX-7u;count[1]=2;
    assert(rover_odometry_update(&o,count,.01f,.4064f,0,&c));
    assert(fabsf(o.speed)<1e-6f && o.heading>0 && o.yaw_rate>0);
    int64_t before=o.wheel[0].total_counts;
    count[0]++;count[1]+=32768u;
    assert(!rover_odometry_update(&o,count,.01f,.4064f,0,&c));
    assert(o.wheel[0].total_counts==before);
    assert(!rover_odometry_update(&o,count,.1f,.4064f,0,&c));
    puts("Dual odometry: rollover, forward, reverse, yaw, filtering and atomic rejection passed");
    return 0;
}
