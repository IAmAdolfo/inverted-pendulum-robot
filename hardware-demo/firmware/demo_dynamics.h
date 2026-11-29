#ifndef DEMO_DYNAMICS_H
#define DEMO_DYNAMICS_H
#include "rover_control.h"
#include "rover_dynamics.h"
#include <math.h>
/* Nominal rover mechanics: 5 kg chassis, 2 kg pendulum, .875 m COM, J=5/3.
 * Encoder mode prescribes base acceleration. Ideal mode solves the coupled
 * nonlinear rover equations. Disturbance is horizontal at pendulum COM.
 * Both integrate with RK4 in <=0.5 ms substeps. */
typedef struct { float x[4],acceleration,previous_velocity,time; } DemoDynamics;
static inline void demo_dynamics_reset(DemoDynamics *d,float angle,float velocity) {
    *d=(DemoDynamics){0};d->x[2]=angle;d->previous_velocity=velocity;
}
static inline void demo_rhs(const float x[4],float duty,float battery,float push,
                            bool ideal,float acceleration,float out[4],const float *dual,double rate) {
    const float M=5,m=2,L=.875f,J=5.0f/3,g=9.81f;
    float sn=sinf(x[2]),cs=cosf(x[2]);
    if(ideal) {
        const double state[4]={x[0],x[1],x[2],x[3]};
        const double volts[2]={dual?dual[0]*battery:duty*battery,dual?dual[1]*battery:duty*battery};
        const double params[10]={DEMO_CONFIG.radius_m,DEMO_CONFIG.ke_V_s_rad,
            DEMO_CONFIG.resistance_ohm,DEMO_CONFIG.kt_Nm_A,DEMO_CONFIG.viscous_Nm_s_rad,
            DEMO_CONFIG.motors[0]+DEMO_CONFIG.motors[1],.65,.381,1,.4064};
        double result[4];
        if(!rover_dynamics_rhs(state,volts,params,push,rate,result)){
            for(unsigned i=0;i<4;i++)out[i]=NAN;
            return;
        }
        /* Preserve the firmware's disturbance applied at pendulum COM. */
        double torque=push*L*cs,den=J*(M+m)-m*m*L*L*cs*cs;
        result[1]-=m*L*cs*torque/den;
        result[3]+=(M+m)*torque/den;
        for(unsigned i=0;i<4;i++)out[i]=(float)result[i];
    } else {
        out[0]=out[1]=0;out[2]=x[3];
        out[3]=(m*g*L*sn-m*L*acceleration*cs+push*L*cs)/J;
    }
}
static inline bool demo_dynamics_step_dual(DemoDynamics *d,bool ideal,float measured_p,
                                      float measured_v,float duty,float battery,float push,float dt,const float *dual,double rate) {
    if(!isfinite(dt)||dt<=0||dt>.1f)return false;
    if(!ideal) {
        float raw=(measured_v-d->previous_velocity)/dt;
        d->previous_velocity=measured_v;
        /* Encoder velocity is already filtered upstream; avoid a second long lag. */
        d->acceleration=raw; /* Velocity already filtered by odometry; use interval-average acceleration. */
        d->x[0]=measured_p;d->x[1]=measured_v;
    }
    unsigned n=(unsigned)ceilf(dt/.0005f);float h=dt/n;
    for(unsigned k=0;k<n;k++) {
        float a[4],b[4],c[4],e[4],y[4];
        demo_rhs(d->x,duty,battery,push,ideal,d->acceleration,a,dual,rate);
        for(unsigned i=0;i<4;i++)y[i]=d->x[i]+h*a[i]/2;
        demo_rhs(y,duty,battery,push,ideal,d->acceleration,b,dual,rate);
        for(unsigned i=0;i<4;i++)y[i]=d->x[i]+h*b[i]/2;
        demo_rhs(y,duty,battery,push,ideal,d->acceleration,c,dual,rate);
        for(unsigned i=0;i<4;i++)y[i]=d->x[i]+h*c[i];
        demo_rhs(y,duty,battery,push,ideal,d->acceleration,e,dual,rate);
        for(unsigned i=0;i<4;i++) {
            d->x[i]+=h*(a[i]+2*b[i]+2*c[i]+e[i])/6;
            if(!isfinite(d->x[i]))return false;
        }
        if(fabsf(d->x[2])>=ROVER_BALANCE_FAILED_RAD) {
            d->x[2]=copysignf(ROVER_BALANCE_FAILED_RAD,d->x[2]);/* Preserve angular velocity for post-failure visualization. */
            return false; /* Controller must stop balancing. */
        }
        if(DEMO_CONFIG.max_angle_rad>0 && fabsf(d->x[2])>=DEMO_CONFIG.max_angle_rad)return false;
    }
    if(ideal) {float a[4];demo_rhs(d->x,duty,battery,push,true,0,a,dual,rate);d->acceleration=a[1];}
    d->time+=dt;return true;
}
/* Visualization only: latched failure cannot rearm control. Assume horizontal
 * contact at 90 degrees; this is not a physical contact-force model. */
static inline void demo_dynamics_fall(DemoDynamics *d,float p,float v,float dt) {
    if(!isfinite(dt)||dt<=0||dt>.1f||!isfinite(p)||!isfinite(v))return;
    float a=(v-d->previous_velocity)/dt;
    d->previous_velocity=v;d->acceleration=a;d->x[0]=p;d->x[1]=v;
    const float floor_angle=1.57079632679f;
    if(fabsf(d->x[2])<floor_angle){
        unsigned n=(unsigned)ceilf(dt/.0005f);float h=dt/n;
        for(unsigned k=0;k<n;k++){
            float rhs[4];
            demo_rhs(d->x,0,0,0,false,a,rhs,0,0);
            d->x[3]+=h*rhs[3];d->x[2]+=h*d->x[3];
            if(fabsf(d->x[2])>=floor_angle){
                d->x[2]=copysignf(floor_angle,d->x[2]);d->x[3]=0;break;
            }
        }
    }
    d->time+=dt;
}
static inline bool demo_dynamics_step(DemoDynamics *d,bool ideal,float p,float v,float duty,float battery,float push,float dt) {
    return demo_dynamics_step_dual(d,ideal,p,v,duty,battery,push,dt,0,0);
}
static inline bool demo_dynamics_yaw(const DemoDynamics *d,const float duty[2],float battery,double rate,double dt,double out[2]) {
    double x[4]={d->x[0],d->x[1],d->x[2],d->x[3]},v[2]={duty[0]*battery,duty[1]*battery};
    double params[10]={DEMO_CONFIG.radius_m,DEMO_CONFIG.ke_V_s_rad,DEMO_CONFIG.resistance_ohm,DEMO_CONFIG.kt_Nm_A,DEMO_CONFIG.viscous_Nm_s_rad,DEMO_CONFIG.motors[0]+DEMO_CONFIG.motors[1],.65,.381,1,.4064},t[35];
    return rover_traction(x,v,params,rate,t)&&rover_yaw_dynamics(rate,x[2],x[3],(t[1]-t[0])*.4064/2,-t[10],1,1,dt,out);
}
#endif
