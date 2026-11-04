/* Shared model-based normal stop. Not a measured-current regulator.
 * Immediate STOP must bypass this helper. Timing settings are experiment
 * deadlines, not extra current/duty limits. */
#ifndef ROVER_NORMAL_STOP_H
#define ROVER_NORMAL_STOP_H
#include "rover_control.h"
#include "rover_config.h"
#include <math.h>
#include <string.h>
typedef struct { float elapsed_s, settled_s; } RoverNormalStop;
/* Preserve voltage headroom for the full modeled current before losing all
 * feasible current control. Derived from the same motor/current settings:
 * |ke*w| + R*Ilimit >= Vavailable triggers a latched normal slowdown.
 * No new PWM, angle or fixed speed cap. Not a physical protection guarantee. */
static inline bool rover_needs_early_stop(const RoverConfig *c,const float w[2],float battery) {
    if(!rover_config_valid(c) || !w || !isfinite(battery) ||
       battery<c->battery_min_V || battery>c->battery_max_V)return false;
    for(unsigned j=0;j<2;j++) {
        if(!isfinite(w[j]) || fabsf(w[j])>c->max_wheel_rad_s)return false;
    }
    float reserve=c->resistance_ohm*c->model_current_limit_A;
    return fabsf(c->ke_V_s_rad*w[0])+reserve>=battery*c->max_duty ||
           fabsf(c->ke_V_s_rad*w[1])+reserve>=battery*c->max_duty;
}
static inline RoverStatus rover_normal_stop(const RoverConfig *c,
        RoverNormalStop *s,const float w[2],float battery,float dt,
        RoverCommand *out,bool *done) {
    if(!out || !done || !s)return ROVER_BAD_SAMPLE;
    memset(out,0,sizeof(*out));*done=false;
    if(!rover_config_valid(c))return ROVER_BAD_CONFIG;
    if(!w || !isfinite(w[0]) || !isfinite(w[1]) ||
       fabsf(w[0])>c->max_wheel_rad_s || fabsf(w[1])>c->max_wheel_rad_s ||
       !isfinite(s->elapsed_s) || !isfinite(s->settled_s))return ROVER_BAD_SAMPLE;
    if(!isfinite(dt) || dt<.8f*c->sample_s || dt>1.2f*c->sample_s)return ROVER_BAD_TIMING;
    s->elapsed_s+=dt;
    if(s->elapsed_s>=ROVER_STOP_TIMEOUT_S)return ROVER_STOP_TIMEOUT;
    /* Two encoder counts per sample define near-rest resolution. Also require
       the model's zero-voltage brake current to be inside the shared bound. */
    float near_rest=2*6.28318530718f/(c->counts_per_rev*c->sample_s);
    bool slow=true;float force=0;
    for(unsigned j=0;j<2;j++) {
        float brake=-c->ke_V_s_rad*w[j]/c->resistance_ohm;
        slow=slow && fabsf(w[j])<=near_rest && fabsf(brake)<=c->model_current_limit_A;
        float current=fmaxf(-c->model_current_limit_A,fminf(c->model_current_limit_A,brake));
        force+=(float)c->motors[j]/c->radius_m*(c->kt_Nm_A*current-c->viscous_Nm_s_rad*w[j]);
    }
    s->settled_s=slow?s->settled_s+dt:0;
    RoverStatus status=rover_force_to_pwm(c,force,w,battery,out);
    if(status!=ROVER_OK)return status;
    if(s->settled_s>=ROVER_STOP_SETTLE_S){*done=true;memset(out,0,sizeof(*out));}
    return ROVER_OK;
}
#endif
