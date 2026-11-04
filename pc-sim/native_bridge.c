/* Thin ABI adapter only: NO duplicate LQR or force-to-PWM algorithm here.
   Compile together with ../review/lqr-spi-package/firmware/rover_control.c.
   Double arrays make the Python/C boundary independent of C struct padding. */
#include "controller_parameters.h"
#include "../shared/rover_stop.h"
#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif
EXPORT int sim_config(double *v) {
    const RoverConfig *c=&PC_SIM_CONFIG;
    if(!rover_config_valid(c)) return 0;
    for(int i=0;i<4;i++)v[i]=c->K[i];
    v[4]=c->sample_s;v[5]=c->radius_m;v[6]=c->counts_per_rev;
    v[7]=c->resistance_ohm;v[8]=c->kt_Nm_A;v[9]=c->ke_V_s_rad;
    v[10]=c->viscous_Nm_s_rad;v[11]=c->motors[0]+c->motors[1];
    v[12]=c->model_current_limit_A;v[13]=c->max_force_N;v[14]=c->max_duty;
    v[18]=ROVER_BALANCE_FAILED_RAD;
    v[15]=c->max_angle_rad;v[16]=c->battery_min_V;v[17]=c->battery_max_V;
    return 1;
}
EXPORT int sim_control(const double *x,const double *reference,double battery,double *v) {
    RoverState state={(float)x[0],(float)x[1],(float)x[2],(float)x[3]};
    RoverState ref={(float)reference[0],(float)reference[1],(float)reference[2],(float)reference[3]};
    float w[2]={(float)x[1]/PC_SIM_CONFIG.radius_m,(float)x[1]/PC_SIM_CONFIG.radius_m};
    RoverCommand cmd={0};
    RoverStatus status=rover_step(&PC_SIM_CONFIG,&state,&ref,w,(float)battery,PC_SIM_CONFIG.sample_s,&cmd);
    v[0]=cmd.requested_force_N;v[1]=cmd.limited_force_N;
    v[2]=cmd.voltage_V[0];v[3]=cmd.voltage_V[1];
    v[4]=cmd.duty[0];v[5]=cmd.duty[1];v[6]=cmd.current_A[0];v[7]=cmd.current_A[1];
    v[8]=cmd.saturated;return (int)status;
}

EXPORT int sim_normal_stop(double speed,double battery,double *state,double *v) {
    RoverNormalStop stop={(float)state[0],(float)state[1]};
    float w[2]={(float)speed/PC_SIM_CONFIG.radius_m,(float)speed/PC_SIM_CONFIG.radius_m};
    RoverCommand cmd={0};bool done=false;
    RoverStatus status=rover_normal_stop(&PC_SIM_CONFIG,&stop,w,(float)battery,PC_SIM_CONFIG.sample_s,&cmd,&done);
    state[0]=stop.elapsed_s;state[1]=stop.settled_s;state[2]=done?1:0;
    v[0]=cmd.requested_force_N;v[1]=cmd.limited_force_N;
    v[2]=cmd.voltage_V[0];v[3]=cmd.voltage_V[1];v[4]=cmd.duty[0];v[5]=cmd.duty[1];
    v[6]=cmd.current_A[0];v[7]=cmd.current_A[1];v[8]=cmd.saturated;return (int)status;
}

EXPORT int sim_needs_early_stop(double speed,double battery) {
    float w[2]={(float)speed/PC_SIM_CONFIG.radius_m,(float)speed/PC_SIM_CONFIG.radius_m};
    return rover_needs_early_stop(&PC_SIM_CONFIG,w,(float)battery)?1:0;
}
