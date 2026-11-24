#include "rover_time_warp.h"
#include "rover_trajectory.h"
#include <math.h>
static double clip(double v,double lo,double hi){return fmax(lo,fmin(hi,v));}
bool rover_time_warp_step(RoverTimeWarp *s,double distance,double duration,bool warped,const double x[4],double dt,bool limited){
    if(!s||!x||!isfinite(dt)||dt<=0||!isfinite(distance)||fabs(distance)>20||!isfinite(duration)||duration<1||duration>120)return false;
    for(int i=0;i<4;i++)if(!isfinite(x[i]))return false;
    RoverTimeWarp n=*s;
    RoverTrajectoryReference raw;
    if(!warped){
        n.phase=fmin(duration,n.phase+dt);
        if(!rover_trajectory_evaluate(0,distance,duration,0,n.phase,&raw))return false;
        n.rate=n.phase>=duration?0:1;n.rate_dot=n.rate_ddot=0;
        n.raw_p=n.p=raw.position;n.raw_v=n.v=raw.velocity;n.raw_a=n.a=raw.acceleration;n.weight=1;n.frozen=false;
    }else{
        double gate=fmin(clip((8-fabs(x[2])*57.29577951308232)/5,0,1),clip((100-fabs(x[3])*57.29577951308232)/70,0,1));
        if(limited)gate=fmin(gate,.25);
        double prior=n.rate, dot=clip(n.rate_dot+dt*(64*(gate-n.rate)-16*n.rate_dot),-2,2);
        n.rate=clip(n.rate+.5*dt*(n.rate_dot+dot),0,1);
        if((n.rate<=0&&dot<0)||(n.rate>=1&&dot>0))dot=0;
        n.rate_ddot=(dot-n.rate_dot)/dt;n.rate_dot=dot;
        n.phase=fmin(duration,n.phase+.5*dt*(prior+n.rate));
        if(!rover_trajectory_evaluate(0,distance,duration,0,n.phase,&raw))return false;
        n.raw_p=raw.position;n.raw_v=raw.velocity*n.rate;n.raw_a=raw.acceleration*n.rate*n.rate+raw.velocity*n.rate_dot;
        n.weight+=dt/(.35+dt)*(gate-n.weight);
        double w=clip(n.weight,0,1),target_p=w*raw.position+(1-w)*x[0];
        double target_v=clip(w*n.raw_v+(1-w)*x[1]+.8*(target_p-n.p),-.8,.8);
        double desired=clip((target_v-n.v)/.4,-.6,.6);
        double accel=clip(desired,n.a-2*dt,n.a+2*dt),v=n.v+dt*accel;
        n.p+=.5*dt*(n.v+v);n.a=(v-n.v)/dt;n.v=v;n.frozen=n.rate<.05;
    }
    if(!isfinite(n.p)||!isfinite(n.v)||!isfinite(n.a)||!isfinite(n.raw_a)||!isfinite(n.rate_ddot))return false;
    *s=n;return true;
}
