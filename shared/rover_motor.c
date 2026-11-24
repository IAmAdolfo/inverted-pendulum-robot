#include "rover_motor.h"
#include <math.h>
#include <string.h>
static float clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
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
