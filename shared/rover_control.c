/* Hardware-independent calculations: count differences -> distance/speed ->
   LQR force -> feasible force -> voltage/duty. This file calls no STM32 HAL.
   Invalid inputs return a status and leave command output zeroed. */
#include "rover_control.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <limits.h>

/* SHARED C CONTROLLER: both STM32 demos and the PC simulation can use it.
 * It never reads hardware pins: callers provide estimated position/speed,
 * IMU lean/rate, battery voltage and wheel speed.
 * Signal path: encoder_update -> rover_lqr -> force_to_pwm -> board output.
 */
static float clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
static bool positive(float x) { return isfinite(x) && x>0.0f; }
static bool state_ok(const RoverState *x) {
    return x && isfinite(x->p) && isfinite(x->v) &&
           isfinite(x->theta) && isfinite(x->omega);
}
bool rover_config_valid(const RoverConfig *c) {
    if (!c) return false;
    for(unsigned j=0;j<4;j++) if(!isfinite(c->K[j])) return false;
    return positive(c->sample_s) && positive(c->radius_m) &&
      positive(c->counts_per_rev) && positive(c->resistance_ohm) &&
      positive(c->kt_Nm_A) && positive(c->ke_V_s_rad) &&
      isfinite(c->viscous_Nm_s_rad) && c->viscous_Nm_s_rad>=0 &&
      c->motors[0]>0 && c->motors[0]<=16 && c->motors[1]==c->motors[0] &&
      positive(c->model_current_limit_A) && isfinite(c->max_force_N) && c->max_force_N>=0 &&
      positive(c->max_duty) && c->max_duty<=1 && isfinite(c->max_angle_rad) && c->max_angle_rad>=0 &&
      c->max_angle_rad<1.5707963f && positive(c->battery_min_V) &&
      positive(c->battery_max_V) && c->battery_max_V>c->battery_min_V &&
      positive(c->max_wheel_rad_s);
}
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
/* Gain entries correspond to [position, velocity, lean, angular rate].
 * Subtract the desired state and calculate a REQUESTED total ground force,
 * in newtons. Real motor limits are imposed only in the next function.
 */
float rover_lqr(const RoverConfig *c,const RoverState *x,const RoverState *r) {
    if(!rover_config_valid(c) || !state_ok(x) || !state_ok(r)) return NAN;
    return -(c->K[0]*(x->p-r->p)+c->K[1]*(x->v-r->v)+
             c->K[2]*(x->theta-r->theta)+c->K[3]*(x->omega-r->omega));
}
/* Force is not PWM: at each wheel speed, use back-EMF, torque constant,
 * battery voltage and modeled limits to calculate feasible voltage and
 * signed duty cycle. Hardware direction/PWM pins belong to the board layer.
 */
RoverStatus rover_force_to_pwm(const RoverConfig *c,float F,const float w[2],
                              float V,RoverCommand *out) {
    if(!out) return ROVER_BAD_SAMPLE;
    memset(out,0,sizeof(*out));
    if(!rover_config_valid(c)) return ROVER_BAD_CONFIG;
    if(!w || !isfinite(F) || !isfinite(V) || V<c->battery_min_V || V>c->battery_max_V)
        return ROVER_BAD_SAMPLE;
    /* Allocate the same wheel torque to every motor. Intersect feasible force
       intervals so one side cannot silently saturate and cause a yaw command. */
    const float n=(float)(c->motors[0]+c->motors[1]);
    const float scale=n/c->radius_m;
    const float vmax=V*c->max_duty;
    /* Zero disables the optional legacy force cap. Active profiles derive force. */
    float lo=c->max_force_N>0?-c->max_force_N:-INFINITY;
    float hi=c->max_force_N>0? c->max_force_N: INFINITY;
    for(unsigned j=0;j<2;j++) {
        if(!isfinite(w[j]) || fabsf(w[j])>c->max_wheel_rad_s) return ROVER_BAD_SAMPLE;
        float back_emf=c->ke_V_s_rad*w[j];
        float ilo=fmaxf(-c->model_current_limit_A,(-vmax-back_emf)/c->resistance_ohm);
        float ihi=fminf( c->model_current_limit_A,( vmax-back_emf)/c->resistance_ohm);
        if(ilo>ihi) return ROVER_NO_FEASIBLE_FORCE;
        lo=fmaxf(lo,scale*(c->kt_Nm_A*ilo-c->viscous_Nm_s_rad*w[j]));
        hi=fminf(hi,scale*(c->kt_Nm_A*ihi-c->viscous_Nm_s_rad*w[j]));
    }
    if(!isfinite(lo) || !isfinite(hi) || lo>hi) return ROVER_NO_FEASIBLE_FORCE;
/* Build a temporary command and publish it only after every side is valid.
      This prevents a half-calculated left/right command escaping on failure. */
    RoverCommand result={0};
    result.requested_force_N=F; result.feasible_min_N=lo; result.feasible_max_N=hi;
    result.limited_force_N=clip(F,lo,hi);
    result.saturated=fabsf(F-result.limited_force_N)>1e-5f;
    for(unsigned j=0;j<2;j++) {
        result.current_A[j]=(result.limited_force_N/scale+c->viscous_Nm_s_rad*w[j])/c->kt_Nm_A;
        result.voltage_V[j]=c->resistance_ohm*result.current_A[j]+c->ke_V_s_rad*w[j];
        result.duty[j]=clip(result.voltage_V[j]/V,-c->max_duty,c->max_duty);
        result.estimated_force_N+=(float)c->motors[j]/c->radius_m*
          (c->kt_Nm_A*result.current_A[j]-c->viscous_Nm_s_rad*w[j]);
        if(!isfinite(result.duty[j]) || !isfinite(result.current_A[j])) return ROVER_BAD_SAMPLE;
    }
    if(!isfinite(result.estimated_force_N)) return ROVER_BAD_SAMPLE;
    *out=result; return ROVER_OK;
}
RoverStatus rover_step(const RoverConfig *c,const RoverState *x,const RoverState *r,
                      const float w[2],float V,float dt,RoverCommand *out) {
    if(!out) return ROVER_BAD_SAMPLE;
    memset(out,0,sizeof(*out));
    if(!rover_config_valid(c)) return ROVER_BAD_CONFIG;
    if(!state_ok(x) || !state_ok(r)) return ROVER_BAD_SAMPLE;
    if(!isfinite(dt) || dt<0.8f*c->sample_s || dt>1.2f*c->sample_s) return ROVER_BAD_TIMING;
    if(c->max_angle_rad>0 && fabsf(x->theta)>c->max_angle_rad) return ROVER_EXCESS_TILT;
    return rover_force_to_pwm(c,rover_lqr(c,x,r),w,V,out);
}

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
