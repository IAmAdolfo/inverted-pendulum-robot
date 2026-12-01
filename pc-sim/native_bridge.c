/* Thin ABI adapter only: NO duplicate LQR or force-to-PWM algorithm here.
   Compile together with ../shared/rover_control.c.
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

/* Opaque, caller-owned state; allocation alignment supplied by Python. */
EXPORT unsigned sim_odometry_size(void) { return (unsigned)sizeof(RoverOdometry); }
EXPORT int sim_odometry_reset(void *state) {
    const uint32_t counts[2]={0,0},arr[2]={UINT32_MAX,UINT32_MAX};
    const int signs[2]={1,1};
    return rover_odometry_init((RoverOdometry*)state,counts,arr,signs);
}
EXPORT int sim_odometry_update(void *state,uint32_t left,uint32_t right,
    double dt,double radius,double cpr,double track,double tau,double *out) {
    RoverConfig c=PC_SIM_CONFIG;
    c.radius_m=(float)radius;c.counts_per_rev=(float)cpr;
    /* Offline samples can have arbitrary intervals; firmware retains its
       fixed configured timing guard. */
    c.sample_s=(float)dt;
    const uint32_t counts[2]={left,right};
    RoverOdometry *o=(RoverOdometry*)state;
    if(!rover_odometry_update(o,counts,(float)dt,(float)track,(float)tau,&c))return 0;
    out[0]=o->wheel[0].position_m;out[1]=o->wheel[1].position_m;
    out[2]=o->velocity[0];out[3]=o->velocity[1];out[4]=o->speed;
    out[5]=o->heading;out[6]=o->yaw_rate;out[7]=o->x_m;out[8]=o->y_m;
    return 1;
}

#include "rover_trajectory.h"
EXPORT int sim_trajectory(double start,double end,double duration,double start_time,double time,double *out) {
    RoverTrajectoryReference r;
    if(!rover_trajectory_evaluate(start,end,duration,start_time,time,&r))return 0;
    out[0]=r.position;out[1]=r.velocity;out[2]=r.acceleration;out[3]=r.jerk;return 1;
}

#include "rover_time_warp.h"
EXPORT int sim_time_warp(double *v,double distance,double duration,int warped,const double *x,double dt,int limited){
    RoverTimeWarp s={v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],false};
    if(!rover_time_warp_step(&s,distance,duration,warped!=0,x,dt,limited!=0))return 0;
    double out[]={s.phase,s.rate,s.rate_dot,s.rate_ddot,s.weight,s.raw_p,s.raw_v,s.raw_a,s.p,s.v,s.a,s.frozen?1:0};
    for(int i=0;i<12;i++)v[i]=out[i];return 1;
}

#include "rover_yaw.h"
EXPORT int sim_yaw_command(double kp,double kd,double inertia,double cap,double ref,double rr,double ra,double heading,double rate,double *out){return rover_yaw_command(kp,kd,inertia,cap,ref,rr,ra,heading,rate,out);}
EXPORT int sim_yaw_allocate(double f,double m,double lc,double rc,double track,double conversion,double *out){return rover_yaw_allocate(f,m,lc,rc,track,conversion,out);}

EXPORT int sim_yaw_mix(const double *in,int enabled,double *out){return rover_yaw_mix(in,enabled!=0,out);}

#include "rover_dynamics.h"
EXPORT int sim_traction(const double*x,const double*v,const double*c,double rate,double*out){return rover_traction(x,v,c,rate,out);}
EXPORT int sim_rhs(const double*x,const double*v,const double*c,double push,double rate,double*out){return rover_dynamics_rhs(x,v,c,push,rate,out);}
EXPORT int sim_rk4(const double*x,const double*v,const double*c,double h,double push,double rate,double*out){return rover_dynamics_rk4(x,v,c,h,push,rate,out);}
EXPORT int sim_yaw_dynamics(double rate,double theta,double omega,double moment,double scrub,double inertia,double damping,double dt,double*out){return rover_yaw_dynamics(rate,theta,omega,moment,scrub,inertia,damping,dt,out);}

#include "rover_course.h"
EXPORT double sim_course_distance(unsigned stage) { return rover_slalom_distance(stage); }
EXPORT double sim_course_turn(unsigned stage) { return rover_slalom_turn(stage); }
EXPORT double sim_course_heading_tolerance(unsigned stage,double dwell) { return rover_slalom_heading_tolerance(stage,dwell); }
