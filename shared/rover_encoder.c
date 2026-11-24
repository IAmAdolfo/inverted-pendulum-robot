#include "rover_encoder.h"
#include <math.h>
#include <string.h>
#include <limits.h>
static bool positive(float x) { return isfinite(x) && x>0.0f; }
bool rover_encoder_init(RoverEncoder *e,uint32_t count,uint32_t arr,int sign) {
    if(!e || arr<1 || count>arr || (sign!=1 && sign!=-1)) return false;
    memset(e,0,sizeof(*e)); e->previous=count;
/* Use 64 bits for ARR+1: a full 32-bit timer wraps at 2^32, which
      cannot itself be represented in a uint32_t. */
    e->modulus=(uint64_t)arr+1u; e->sign=sign; return true;
}
bool rover_encoder_update(RoverEncoder *e,uint32_t count,float dt,const RoverConfig *c) {
    if(!e || !rover_config_valid(c) || !positive(dt) || e->modulus<2 ||
       count>=e->modulus || (e->sign!=1 && e->sign!=-1)) return false;
    /* Signed modular difference without implementation-defined uint32->int32 cast.
       Requires fewer than half a counter revolution between samples. */
    int64_t d=(int64_t)count-(int64_t)e->previous;
    int64_t m=(int64_t)e->modulus;
    if(2*d==m || 2*d==-m) return false; /* Ambiguous half-range jump. */
    if(2*d>m) d-=m;
    if(2*d<-m) d+=m;
    d*=e->sign;
/* A raw timer value is not distance. Convert its signed change into wheel
      radians, then multiply by radius; dividing by elapsed seconds gives speed. */
    float radians=(float)d*6.28318530718f/c->counts_per_rev;
    if(!isfinite(radians/dt) || fabsf(radians/dt)>c->max_wheel_rad_s) return false;
    if((d>0 && e->total_counts>INT64_MAX-d) ||
       (d<0 && e->total_counts<INT64_MIN-d)) return false;
    e->total_counts+=d; e->previous=count;
    e->position_m=(float)e->total_counts*(6.28318530718f*c->radius_m/c->counts_per_rev);
    e->velocity_m_s=radians*c->radius_m/dt;
    return isfinite(e->position_m) && isfinite(e->velocity_m_s);
}
