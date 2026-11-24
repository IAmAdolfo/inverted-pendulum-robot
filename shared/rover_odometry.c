#include "rover_odometry.h"
#include <math.h>
static bool positive(float x) { return isfinite(x) && x>0.0f; }
bool rover_odometry_init(RoverOdometry *o,const uint32_t count[2],
                         const uint32_t arr[2],const int sign[2]) {
    if(!o || !count || !arr || !sign)return false;
    RoverOdometry n={0};
    for(unsigned j=0;j<2;j++)
        if(!rover_encoder_init(&n.wheel[j],count[j],arr[j],sign[j]))return false;
    *o=n;return true;
}
bool rover_odometry_update(RoverOdometry *o,const uint32_t count[2],float dt,
                           float track,float tau,const RoverConfig *c) {
    if(!o || !count || !rover_config_valid(c) || !positive(dt) ||
       dt>2*c->sample_s || !positive(track) || !isfinite(tau) || tau<0)return false;
    RoverOdometry n=*o;
    float a=dt/(tau+dt);
    for(unsigned j=0;j<2;j++) {
        if(!rover_encoder_update(&n.wheel[j],count[j],dt,c))return false;
        n.velocity[j]+=a*(n.wheel[j].velocity_m_s-n.velocity[j]);
    }
    n.position=.5f*(n.wheel[0].position_m+n.wheel[1].position_m);
    n.speed=.5f*(n.velocity[0]+n.velocity[1]);
    n.heading=(n.wheel[1].position_m-n.wheel[0].position_m)/track;
    n.yaw_rate=(n.velocity[1]-n.velocity[0])/track;
    float ds=n.position-o->position;
    float mid=.5f*(n.heading+o->heading);
    n.x_m+=ds*cosf(mid);n.y_m+=ds*sinf(mid);
    if(!isfinite(n.x_m)||!isfinite(n.y_m))return false;
    if(!isfinite(n.position)||!isfinite(n.speed)||!isfinite(n.heading)||!isfinite(n.yaw_rate))return false;
    *o=n;return true;
}
