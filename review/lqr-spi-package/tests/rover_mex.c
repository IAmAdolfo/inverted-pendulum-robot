/* Host gateway: no arguments run self-tests; five inputs compare one control step
   against MATLAB. mxArray conversion is test infrastructure, not STM32 firmware. */
/* MATLAB-hosted C verification gateway; not installed on STM32. */
#include "mex.h"
#include "rover_control.h"
#include "rover_parameters.h"
#include <math.h>
#include <string.h>
void rover_hal_self_test(void);
void rover_bmi_self_test(void);
static void check(int ok,const char *message) {
    if(!ok) mexErrMsgIdAndTxt("Rover:Test","%s",message);
}
static void self_test(void) {
    RoverConfig c=ROVER_CONFIG; RoverEncoder e; RoverCommand a,b;
    check(rover_config_valid(&c),"Exported config invalid");
    check(rover_encoder_init(&e,0,UINT32_MAX,1),"init32");
    check(rover_encoder_update(&e,UINT32_MAX,0.01f,&c),"reverse rollover32");
    check(e.total_counts==-1,"reverse rollover32 sign");
    check(rover_encoder_update(&e,1,0.01f,&c),"forward rollover32");
    check(e.total_counts==1,"forward rollover32 sign");
    check(rover_encoder_init(&e,65534,65535,-1),"init16");
    check(rover_encoder_update(&e,2,0.01f,&c),"forward rollover16");
    check(e.total_counts==-4,"encoder reversed mounting");
    check(!rover_encoder_update(&e,32770,0.01f,&c),"half range must reject");
    check(!rover_encoder_update(&e,3,0,&c),"zero dt must reject");
    float w[2]={0,0}; RoverState x={0},r={0};
    check(rover_force_to_pwm(&c,100,w,11.1f,&a)==ROVER_OK,"positive saturation");
    check(a.saturated && fabsf(a.duty[0])<=c.max_duty,"duty bound");
    check(rover_force_to_pwm(&c,-100,w,11.1f,&b)==ROVER_OK,"negative saturation");
    check(fabsf(a.duty[0]+b.duty[0])<1e-6f,"signed symmetry");
    check(rover_force_to_pwm(&c,NAN,w,11.1f,&a)!=ROVER_OK && a.duty[0]==0,"NaN zero output");
    check(rover_force_to_pwm(&c,1,w,0,&a)!=ROVER_OK,"battery reject");
    check(rover_step(&c,&x,&r,w,11.1f,0.03f,&a)==ROVER_BAD_TIMING,"late sample");
    x.theta=c.max_angle_rad+0.01f;
    check(rover_step(&c,&x,&r,w,11.1f,c.sample_s,&a)==ROVER_EXCESS_TILT,"tilt reject");
    w[0]=w[1]=40;
    check(rover_force_to_pwm(&c,0,w,11.1f,&a)==ROVER_NO_FEASIBLE_FORCE,"overspeed infeasible");
    mexPrintf("C core rollover, saturation, sign, invalid-input and timing tests passed.\n");
}
void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]) {
    if(nrhs==0) { self_test(); rover_hal_self_test(); rover_bmi_self_test(); return; }
    check(nrhs==5 && nlhs==1,"Use y=rover_mex(x,reference,w,V,dt)");
    const mwSize sizes[5]={4,4,2,1,1};
    for(int i=0;i<5;i++) check(mxIsDouble(prhs[i]) && !mxIsComplex(prhs[i]) &&
       mxGetNumberOfElements(prhs[i])==sizes[i],"Input size/type mismatch");
    double *xx=mxGetPr(prhs[0]),*rr=mxGetPr(prhs[1]),*ww=mxGetPr(prhs[2]);
    RoverState x={(float)xx[0],(float)xx[1],(float)xx[2],(float)xx[3]};
    RoverState r={(float)rr[0],(float)rr[1],(float)rr[2],(float)rr[3]};
    float w[2]={(float)ww[0],(float)ww[1]}; RoverCommand a;
    RoverStatus status=rover_step(&ROVER_CONFIG,&x,&r,w,(float)mxGetScalar(prhs[3]),
                                 (float)mxGetScalar(prhs[4]),&a);
    plhs[0]=mxCreateDoubleMatrix(1,13,mxREAL); double *o=mxGetPr(plhs[0]);
    o[0]=status; o[1]=a.requested_force_N; o[2]=a.limited_force_N;
    o[3]=a.estimated_force_N; o[4]=a.feasible_min_N; o[5]=a.feasible_max_N;
    o[6]=a.current_A[0];o[7]=a.current_A[1];o[8]=a.voltage_V[0];o[9]=a.voltage_V[1];
    o[10]=a.duty[0];o[11]=a.duty[1];o[12]=a.saturated;
}
