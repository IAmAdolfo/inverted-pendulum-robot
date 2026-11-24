/* Hardware-independent calculations: LQR and controller orchestration. This file calls no STM32 HAL.
   Invalid inputs return a status and leave command output zeroed. */
#include "rover_control.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* SHARED C CONTROLLER: both STM32 demos and the PC simulation can use it.
 * It never reads hardware pins: callers provide estimated position/speed,
 * IMU lean/rate, battery voltage and wheel speed.
 * Signal path: encoder_update -> rover_lqr -> force_to_pwm -> board output.
 */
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
/* Gain entries correspond to [position, velocity, lean, angular rate].
 * Subtract the desired state and calculate a REQUESTED total ground force,
 * in newtons. Real motor limits are imposed only in the next function.
 */
float rover_lqr(const RoverConfig *c,const RoverState *x,const RoverState *r) {
    if(!rover_config_valid(c) || !state_ok(x) || !state_ok(r)) return NAN;
    return -(c->K[0]*(x->p-r->p)+c->K[1]*(x->v-r->v)+
             c->K[2]*(x->theta-r->theta)+c->K[3]*(x->omega-r->omega));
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

