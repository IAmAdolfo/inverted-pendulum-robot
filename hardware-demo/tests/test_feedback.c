#include "rover_yaw.h"
#include "demo_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static DemoFrame command(const DemoFrame *t,unsigned mode,float angle) {
    DemoFrame c={0};c.type=1;c.seq=t->seq;c.ms=t->ms;c.flags=mode;
    c.v[0]=angle;c.v[2]=12;return c;
}
static void arm(DemoCore *s,DemoFrame *t,unsigned mode) {
    assert(demo_core_init(s,0,0));demo_core_tick(s,0,10,t);
    DemoFrame c=command(t,0,0);demo_core_receive(s,&c,10);
    demo_core_tick(s,0,20,t);c=command(t,mode,.0174532925f);demo_core_receive(s,&c,20);
    assert(s->mode==mode);
}
static void begin_stop(DemoCore *s,DemoFrame *t) {
    arm(s,t,1);demo_core_tick(s,0,30,t);
    DemoFrame c=command(t,5,0);demo_core_receive(s,&c,30);
    assert(s->mode==5);
}
static void commissioning_transitions(void) {
    DemoCore s; DemoFrame t,c;
    assert(demo_core_init(&s,0,0));
    unsigned ms=10;
    demo_core_tick(&s,0,ms,&t);
    for(unsigned repeat=0;repeat<4;repeat++){
        for(unsigned side=0;side<2;side++){
            c=command(&t,0,0);demo_core_receive(&s,&c,ms);
            ms+=10;demo_core_tick(&s,0,ms,&t);
            c=command(&t,2,0);c.v[4]=.10f;c.v[6]=(float)side;
            demo_core_receive(&s,&c,ms);
            assert(s.mode==2 && s.jog_side==side);
            ms+=10;demo_core_tick(&s,0,ms,&t);
            assert(fabsf(s.applied-.10f)<1e-6f);
            c=command(&t,0,0);demo_core_receive(&s,&c,ms);
            assert(s.mode==0 && s.applied==0);
        }
        ms+=10;demo_core_tick(&s,0,ms,&t);
        c=command(&t,7,0);demo_core_receive(&s,&c,ms);
        assert(s.mode==7);
        for(unsigned k=0;k<100;k++){
            ms+=10;demo_core_tick(&s,0,ms,&t);
            assert(s.mode==7 && s.fault==0);
            c=command(&t,7,0);demo_core_receive(&s,&c,ms);
        }
        c=command(&t,0,0);demo_core_receive(&s,&c,ms);
        assert(s.mode==0 && s.applied==0);
    }
    puts("Repeated controller-profile left/right jog, zero-lean run and STOP passed");
}
/* Ideal-following dual-encoder baseline; not a physical motor model. */
static void dual_balance_regression(void){
 for(int angle=-10;angle<=10;angle++) {
  if(angle!=0 && abs(angle)!=1 && abs(angle)!=5 && abs(angle)!=10)continue;
  DemoCore s;DemoFrame t,c;RoverOdometry od={0};
  assert(demo_core_init(&s,0,0));assert(demo_core_dual_feedback(&s,&od));
  demo_core_tick(&s,0,10,&t);c=command(&t,0,0);demo_core_receive(&s,&c,10);
  demo_core_tick(&s,0,20,&t);c=command(&t,7,angle*.0174532925f);demo_core_receive(&s,&c,20);
  assert(s.mode==7);
  for(unsigned ms=30;ms<=30020;ms+=10){
   /* Advance a copy with the same held input as the upcoming target step.
      This supplies end-of-interval ideal encoder samples without copying pitch. */
   DemoDynamics predicted=s.target_dynamics;
   float push=(ms>=3000 && ms<3100)?2.f:0.f;
   assert(demo_dynamics_step_dual(&predicted,true,0,0,s.virtual_applied,s.battery,push,.01f,s.yaw_enabled?s.virtual_duty:NULL,s.yaw_rate));
   /* Ideal velocity actuator follows the previous controller's bounded
      pitch correction, not just the independent reference trajectory.
      Integrate its own position; never copy the reference pitch. */
   float correction=s.pitch_velocity_correction;
   float previous_speed=od.speed;
   od.speed=predicted.x[1]+correction;
   od.position+=.005f*(previous_speed+od.speed);
   for(unsigned j=0;j<2;j++){od.wheel[j].position_m=od.position;od.velocity[j]=od.speed;od.wheel[j].velocity_m_s=od.speed;}
   assert(demo_core_dual_feedback(&s,&od));
   c=command(&t,7,0);c.v[5]=(ms>=3000 && ms<3100)?2.f:0.f;
   demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
   if(ms%100==0 && abs(angle)==10 && ms<=3000){
       printf("Ideal trace ms=%u target_deg=%g observed_deg=%g target_rate=%g observed_rate=%g target_accel=%g observed_accel=%g speed=%g duty=%g\n",ms,s.target_dynamics.x[2]*57.2957795,s.dynamics.x[2]*57.2957795,s.target_dynamics.x[3],s.dynamics.x[3],s.target_dynamics.acceleration,s.dynamics.acceleration,od.speed,s.cmd.duty[0]);
       fflush(stdout);
   }
   if(s.mode!=7){printf("Stop diagnostic: auto=%d source=%u speed=%g left=%g right=%g target_speed=%g\n",s.auto_stopping,s.stopping_source,od.speed,od.velocity[0],od.velocity[1],s.target_dynamics.x[1]);printf("Dual balance fault: angle=%d ms=%u fault=%u\n",angle,ms,s.fault);fflush(stdout);}
   assert(s.mode==7);
   for(unsigned j=0;j<2;j++){assert(isfinite(s.cmd.duty[j]));assert(fabsf(s.cmd.duty[j])<=DEMO_CONFIG.max_duty+1e-5f);assert(fabsf(s.cmd.current_A[j])<=DEMO_CONFIG.model_current_limit_A+1e-4f);}
  }
  printf("Dual balance angle=%d target lean=%g observed lean=%g\n",angle,s.target_dynamics.x[2],s.dynamics.x[2]);fflush(stdout);
  assert(fabsf(s.target_dynamics.x[2])<.00872665f);
  assert(fabsf(s.dynamics.x[2])<.00872665f);
  c=command(&t,0,0);demo_core_receive(&s,&c,30020);assert(s.mode==0 && s.cmd.duty[0]==0 && s.cmd.duty[1]==0);
 }
}
/* Independent first-order unloaded motor surrogate. Diagnostic only:
 * mechanical time constant is not yet measured on the bench. */
/* Provisional voltage-equivalent stiction model, not a fitted steady-state plant.
 * Breakaway bracket from 200 ms pulses; running friction is a sensitivity assumption. */
/* Unloaded commissioning 2026-11-29: 84 pulses at 11.1 V.
 * Effective sustained-motion thresholds, two-point running fits, and
 * apparent 63% rise times (includes breakaway and encoder filtering).
 * Diagnostic model only; not a physical current measurement. */
static double friction_motor_step(double w,double volts,unsigned side){
    const double breakaway[2][2]={{.888,.777},{.888,.999}};
    const double running[2][2]={{.580,.574},{.602,.613}};
    const double gain[2][2]={{.137,.119},{.110,.153}};
    const double tau[2][2]={{.090,.070},{.100,.170}};
    unsigned direction=volts<0;
    unsigned motion=fabs(w)>=.02 ? (w<0) : direction;
    double threshold=breakaway[side][direction];
    if(fabs(w)<.02 && fabs(volts)<threshold)return 0;
    double effective=volts-copysign(running[side][motion],fabs(w)>=.02?w:volts);
    double steady=effective*gain[side][motion]/DEMO_CONFIG.radius_m;
    double next=w+(steady-w)*(1-exp(-.01/tau[side][motion]));
    if(w*next<0 && fabs(volts)<threshold)return 0;
    return next;
}
/* Isolated velocity-loop experiment: no pendulum, yaw or course feedback.
 * Diagnostic only: compare nominal PI with bounded breakaway feedforward. */
static void independent_velocity_tracking(void){
 const double targets[]={.005,.015,.03,.06,.10,0,-.005,-.015,-.03,-.06,-.10,0};
 const double start[2][2]={{.888,.777},{.888,.999}};
 const double running[2][2]={{.580,.574},{.602,.613}};
 const double gain[2][2]={{.137,.119},{.110,.153}};
 const double battery=11.1,R=DEMO_CONFIG.resistance_ohm,ke=DEMO_CONFIG.ke_V_s_rad;
 const double radius=DEMO_CONFIG.radius_m;
 for(unsigned side=0;side<2;side++)for(unsigned strategy=0;strategy<5;strategy++){
  double w=0,integral=0,duty=0; unsigned moving_state=0, quiet=0;
  for(unsigned step=0;step<sizeof(targets)/sizeof(targets[0]);step++){
   double target=targets[step],sq=0,peak=0,late=0;
   unsigned stalled=0,limited=0;
   for(unsigned k=0;k<200;k++){
    double speed=w*radius,error=target-speed;
    unsigned dir=target<0;
    double ff=(ke+R*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)*target/radius;
    if(strategy==1 && target!=0){
     double moving=fmin(1.,fabs(speed)/.025);
     ff=target/gain[side][dir]+copysign(start[side][dir]*(1-moving)+running[side][dir]*moving,target);
    }
    if(strategy>=2){
     /* Hysteresis: detect actual motion, not requested speed. */
     double enter=.003,exit=.001;
     if(fabs(speed)>enter){moving_state=1;quiet=0;}
     else if(fabs(speed)<exit){if(++quiet>=3)moving_state=0;}
     else quiet=0;
     if(fabs(target)<.001){ff=0;integral=0;}
     else if(target*speed<0 && fabs(speed)>exit){ff=target/gain[side][dir];}
     else {
      double friction=moving_state?running[side][dir]:start[side][dir];
      double kp=strategy==2?2:strategy==3?8:16;
      ff=target/gain[side][dir]+copysign(friction,target)+(kp-2)*error;
     }
    }
    double request=ff+2*error+integral;
    double cap=.95*DEMO_CONFIG.model_current_limit_A*R;
    double lo=fmax(-battery,ke*w-cap),hi=fmin(battery,ke*w+cap);
    double voltage=fmax(lo,fmin(hi,request));
    double next=fmax(duty-.06,fmin(duty+.06,voltage/battery));
    if(fabs(next*battery-request)>.01)limited++;
    if(fabs(next*battery-request)<.01 || (request>next*battery && error<0) || (request<next*battery && error>0))
     integral=fmax(-.5,fmin(.5,integral+.01*(.3*error-.5*integral)));
    duty=next;
    peak=fmax(peak,fabs((battery*duty-ke*w)/R));
    w=friction_motor_step(w,battery*duty,side);
    assert(isfinite(w) && isfinite(duty) && fabs(duty)<=1.00001);
    if(fabs(target)>.001 && fabs(w*radius)<.002)stalled++;
    if(k>=150){double e=target-w*radius;sq+=e*e;late+=w*radius;}
   }
   printf("Independent velocity side=%u strategy=%u target=%.3f late_speed=%.5f rms=%.5f stalled_ms=%u limited_ms=%u peak_A=%.3f\n",side,strategy,target,late/50,sqrt(sq/50),10*stalled,10*limited,peak);
  }
 }
}
static void motor_surrogate(bool friction){
 for(int supply=0;supply<2;supply++){
 const float battery=supply?11.1f:12.f;
 const int angles[]={-10,-5,-1,0,1,5,10};
 for(unsigned ai=0;ai<sizeof(angles)/sizeof(angles[0]);ai++){
  const int angle=angles[ai];
  DemoCore s;DemoFrame t,c;RoverOdometry od;
  uint32_t counts[2]={0,0},arr[2]={UINT32_MAX,65535};int signs[2]={1,1};
  double w[2]={0},position[2]={0};unsigned ms;
  assert(rover_odometry_init(&od,counts,arr,signs));
  assert(demo_core_init(&s,0,0));assert(demo_core_dual_feedback(&s,&od));
  demo_core_tick(&s,0,10,&t);c=command(&t,0,0);c.v[2]=battery;demo_core_receive(&s,&c,10);
  demo_core_tick(&s,0,20,&t);c=command(&t,7,angle*.0174532925f);c.v[2]=battery;demo_core_receive(&s,&c,20);
  assert(s.mode==7);
  double peak_current=0,peak_duty=0,final_peak_lean=0,final_peak_rate=0,final_peak_position=0,final_peak_speed=0;
  unsigned reversals[2]={0},limited[2]={0},low_motion[2]={0},samples=0;
  int last_sign[2]={0};
  double error_sq[2]={0};
  for(ms=30;ms<=30020 && s.mode==7;ms+=10){
   for(unsigned j=0;j<2;j++){
    double duty=fmax(-DEMO_CONFIG.max_duty,fmin(DEMO_CONFIG.max_duty,s.cmd.duty[j]));
    int sign=(duty>.005)-(duty<-.005);
    if(sign && last_sign[j] && sign!=last_sign[j])reversals[j]++;
    if(sign)last_sign[j]=sign;
    if(fabs(s.requested_duty[j]-duty)>.005)limited[j]++;
    if(fabs(w[j]*DEMO_CONFIG.radius_m)<.005 && fabs(duty)>.04)low_motion[j]++;
    double current=(battery*duty-DEMO_CONFIG.ke_V_s_rad*w[j])/DEMO_CONFIG.resistance_ohm;
    double steady=battery*duty/(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A);
    if(friction)w[j]=friction_motor_step(w[j],battery*duty,j);else w[j]+=(steady-w[j])*(1-exp(-.01/.08));
    position[j]+=.01*w[j];
    int64_t ticks=(int64_t)llround(position[j]*DEMO_CONFIG.counts_per_rev/6.283185307179586);
    counts[j]=(uint32_t)ticks & arr[j];
    peak_current=fmax(peak_current,fabs(current));peak_duty=fmax(peak_duty,fabs(duty));
   }
   assert(rover_odometry_update(&od,counts,.01f,.4064f,.03f,&DEMO_CONFIG));
   assert(demo_core_dual_feedback(&s,&od));
   c=command(&t,7,0);c.v[2]=battery;demo_core_receive(&s,&c,ms);demo_core_tick(&s,counts[0],ms,&t);
   assert(isfinite(s.dynamics.x[2]));
   if(ms>=25030){
    samples++;
    for(unsigned j=0;j<2;j++){
      double e=s.target_dynamics.x[1]+s.pitch_velocity_correction-od.velocity[j];
      error_sq[j]+=e*e;
    }
    final_peak_lean=fmax(final_peak_lean,fabs(s.dynamics.x[2]));
    final_peak_rate=fmax(final_peak_rate,fabs(s.dynamics.x[3]));
    final_peak_position=fmax(final_peak_position,fabs(s.dynamics.x[0]));
    final_peak_speed=fmax(final_peak_speed,fabs(s.dynamics.x[1]));
   }
   for(unsigned j=0;j<2;j++){assert(isfinite(s.modeled_current_sq[j]) && s.modeled_current_sq[j]>=0);assert(fabsf(s.cmd.duty[j])<=DEMO_CONFIG.max_duty+1e-5f);}
   if(ms%100==0 && angle!=0 && ms<=1000)printf("Motor trace ms=%u speed=%g target=%g duty=%g error=%g mode=%u\n",ms,od.speed,s.target_dynamics.x[1],s.cmd.duty[0],s.tracking_speed_error_m_s,s.mode);
  }
  printf("Motor surrogate friction=%d battery=%.1f angle=%d elapsed_ms=%u mode=%u fault=%u observed_deg=%.3f target_deg=%.3f peak_A=%.3f peak_duty=%.3f\n",friction,battery,angle,ms-30,s.mode,s.fault,s.dynamics.x[2]*57.2957795,s.target_dynamics.x[2]*57.2957795,peak_current,peak_duty);
  if(s.fault==26)printf("Tracking failure: position_error_m=%g speed_error_m_s=%g correction_m_s=%g left_error_s=%g right_error_s=%g\n",s.tracking_pos_error_m,s.tracking_speed_error_m_s,s.pitch_velocity_correction,s.side_error_s[0],s.side_error_s[1]);
  bool recovered=s.mode==7 && ms>30020 && final_peak_lean<.00872665 && fabs(s.target_dynamics.x[2])<.00872665;
  printf("Motor recovery acceptance: %s (30 s, final-five-second lean < 0.5 deg)\n",recovered?"PASS":"FAIL");
  fflush(stdout);
  bool settled=recovered && final_peak_rate<.03490659 && final_peak_position<.02 && final_peak_speed<.03;
  printf("Five-second settling: %s lean_deg=%.4f rate_deg_s=%.4f position_m=%.4f speed_m_s=%.4f\n",settled?"PASS":"FAIL",final_peak_lean*57.2957795,final_peak_rate*57.2957795,final_peak_position,final_peak_speed);
  fflush(stdout);
  printf("Motor diagnostics friction=%d battery=%.1f angle=%d reversals_L=%u reversals_R=%u limited_ms_L=%u limited_ms_R=%u low_motion_ms_L=%u low_motion_ms_R=%u final_samples=%u center_reference_velocity_rms_L=%.5f center_reference_velocity_rms_R=%.5f\n",friction,battery,angle,reversals[0],reversals[1],10*limited[0],10*limited[1],10*low_motion[0],10*low_motion[1],samples,samples?sqrt(error_sq[0]/samples):NAN,samples?sqrt(error_sq[1]/samples):NAN);
  /* Enforce the demonstrated recovery envelope; +/-10 degrees remains a release blocker. */
  if(!friction){if(abs(angle)<=5)assert(settled);
  else if(!settled){assert(s.mode==5 && s.fault==25);}}
  /* Friction cases are diagnostic until calibrated; retain safety checks. */
  c=command(&t,0,0);c.v[2]=battery;demo_core_receive(&s,&c,ms);assert(s.mode==0 && s.cmd.duty[0]==0 && s.cmd.duty[1]==0);
 }
}
}
/* Independent RHS consistency: prescribing the coupled model's instantaneous
 * acceleration must reproduce its pitch acceleration, including disturbance. */
static void dynamics_consistency(void) {
    for(int angle=-10;angle<=10;angle+=5)
    for(int speed=-1;speed<=1;speed++)
    for(int duty=-1;duty<=1;duty++)
    for(int push=-2;push<=2;push+=2) {
        float x[4]={0,(float)speed,angle*.0174532925f,.2f};
        float a[4],b[4];
        demo_rhs(x,.2f*duty,12.f,(float)push,true,0,a,NULL,0);
        demo_rhs(x,0,12.f,(float)push,false,a[1],b,NULL,0);
        if(fabsf(a[3]-b[3])>.001f)
            printf("Dynamics mismatch angle=%d speed=%d duty=%d push=%d coupled=%g prescribed=%g\n",angle,speed,duty,push,a[3],b[3]);
        fflush(stdout);
        assert(isfinite(a[3]) && isfinite(b[3]));
        assert(fabsf(a[3]-b[3])<.001f);
    }
    puts("Coupled and prescribed acceleration pitch RHS consistency passed");
}
static void frozen_encoder_regression(void){
 for(unsigned course=0;course<=3;course+=3)for(int sign=-1;sign<=1;sign+=2){
    DemoCore s;DemoFrame t,c,state;RoverOdometry od={0};
    const float initial=sign*.0872664626f;
    assert(demo_core_init(&s,0,0));assert(demo_core_dual_feedback(&s,&od));
    demo_core_tick(&s,0,10,&t);c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);c=command(&t,7,initial);c.v[6]=(float)course;c.v[7]=5;c.v[8]=8;demo_core_receive(&s,&c,20);
    assert(s.mode==7);
    for(unsigned ms=30;ms<=5000 && s.mode==7;ms+=10){
      assert(demo_core_dual_feedback(&s,&od));
      c=command(&t,7,initial);c.v[6]=(float)course;c.v[7]=5;c.v[8]=8;demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
      demo_core_state(&s,&state);
      assert(fabsf(state.v[2])<1e-6f);
      assert(sign*state.v[0]>=fabsf(initial)-1e-6f);
    }
    assert(s.mode!=7);
    assert(sign*s.dynamics.x[2]>fabsf(initial));
 }
 puts("Frozen encoders cannot recover nonzero lean in balance or course mode");
}
int main(void) {
    frozen_encoder_regression();
    dynamics_consistency();
    independent_velocity_tracking();
    motor_surrogate(false);
    motor_surrogate(true);
    commissioning_transitions();
    dual_balance_regression();
    DemoCore s;DemoFrame t,c,state,cfg;
    demo_core_config(&cfg);assert((cfg.flags&3)==3);
    assert((cfg.flags&32u)==32u); /* compiled Mode C hardware demo */
    assert(DEMO_CONFIG.max_force_N==0);
    RoverCommand out;float wheels[2]={0,0};
    assert(rover_force_to_pwm(&DEMO_CONFIG,1000,wheels,12,&out)==ROVER_OK);
    assert(out.limited_force_N>10 && out.limited_force_N<=30);
    assert(fabsf(out.duty[0])<=DEMO_CONFIG.max_duty);
    /* Current fraction is not a fixed duty fraction. At rest and 12 V the
       current ceiling happens to imply 25% duty; back EMF changes that bound. */
    assert(fabsf(DEMO_CONFIG.model_current_limit_A-1.375f)<1e-6f);
    assert(DEMO_CONFIG.max_duty==1.0f);
    assert(fabsf(out.duty[0]-.25f)<1e-5f);
    for(int speed=-30;speed<=30;speed+=5)for(int sign=-1;sign<=1;sign+=2) {
        wheels[0]=wheels[1]=(float)speed;
        assert(rover_force_to_pwm(&DEMO_CONFIG,sign*1000.0f,wheels,12,&out)==ROVER_OK);
        for(int j=0;j<2;j++) {
            float modeled=(out.duty[j]*12-DEMO_CONFIG.ke_V_s_rad*wheels[j])/DEMO_CONFIG.resistance_ohm;
            assert(fabsf(modeled)<=DEMO_CONFIG.model_current_limit_A+1e-5f);
            assert(fabsf(out.duty[j])<=1.0f);
        }
    }
    wheels[0]=wheels[1]=10;
    assert(rover_force_to_pwm(&DEMO_CONFIG,1000,wheels,12,&out)==ROVER_OK);
    assert(out.duty[0]>.25f);
    /* Ideal motion does not silently become measured motion. */
    arm(&s,&t,3);
    for(unsigned ms=30;ms<=3000;ms+=10){
        c=command(&t,3,.0174532925f);demo_core_receive(&s,&c,ms);
        demo_core_tick(&s,0,ms,&t);assert(s.mode==3);
        assert(fabsf(s.applied)<=DEMO_CONFIG.max_duty);
    }
    assert(s.enc.position_m==0);assert(fabsf(s.dynamics.x[2])<.0174532925f);
    demo_core_state(&s,&state);assert(state.type==4 && state.seq==t.seq);
    /* A source change while running must disarm, not change active source. */
    c=command(&t,4,0);demo_core_receive(&s,&c,3000);assert(s.mode==0&&s.applied==0&&s.fault==4);
    arm(&s,&t,4);
    c=command(&t,4,0);demo_core_receive(&s,&c,30);demo_core_tick(&s,20,30,&t);
    assert(s.mode==4);assert(s.dynamics.x[0]==s.enc.position_m-s.reference);
    assert(s.dynamics.x[1]==s.velocity);
    assert(s.dynamics.acceleration>0);
    /* Stale or replayed messages cannot sustain output. */
    for(unsigned ms=40;ms<=110;ms+=10){demo_core_receive(&s,&c,ms);demo_core_tick(&s,20,ms,&t);}
    assert(s.mode==0 && s.applied==0 && s.fault==1);
    arm(&s,&t,3);demo_core_tick(&s,0,30,&t);c=command(&t,3,0);c.v[5]=NAN;demo_core_receive(&s,&c,30);
    assert(s.mode==0 && s.applied==0 && s.fault==4);
    assert(DEMO_CONFIG.max_angle_rad==0);
    for(unsigned mode=3;mode<=4;mode++) {
        assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);c=command(&t,mode,.35f);
        demo_core_receive(&s,&c,20);assert(s.mode==mode);
        demo_core_tick(&s,0,30,&t);assert(s.mode==mode && s.fault==0);
        assert(s.dynamics.x[2]>.2618f);
    }
    /* Disabled tilt cutoff must not disable invalid-state rejection. */
    s.dynamics.x[2]=NAN;demo_core_tick(&s,0,40,&t);
    assert(s.mode==0 && s.applied==0 && s.fault==12);
    RoverConfig limited=DEMO_CONFIG;limited.max_angle_rad=.26f;
    RoverState x={0,0,.35f,0},ref={0};float w[2]={0,0};
    assert(rover_step(&limited,&x,&ref,w,12,.01f,&out)==ROVER_EXCESS_TILT);
    /* Actual encoder speed constrains output even when ideal speed disagrees. */
    arm(&s,&t,3);demo_core_tick(&s,80,30,&t);assert(s.mode==3);
    float real_w=s.enc.velocity_m_s/DEMO_CONFIG.radius_m;
    assert(fabsf(real_w-s.dynamics.x[1]/DEMO_CONFIG.radius_m)>1);
    float real_i=(s.applied*12-DEMO_CONFIG.ke_V_s_rad*real_w)/DEMO_CONFIG.resistance_ohm;
    assert(fabsf(real_i)<=DEMO_CONFIG.model_current_limit_A+1e-5f);
    assert(fabsf(real_i-s.cmd.current_A[0])<1e-5f);
    /* Normal stop cannot arm a stopped motor, even after STOP handshake. */
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);c=command(&t,5,0);demo_core_receive(&s,&c,20);
    assert(s.mode==0 && s.applied==0);
    /* Repeated normal-stop commands do not reset its timeout. */
    begin_stop(&s,&t);
    assert(s.mode==5);unsigned count=0;
    for(unsigned ms=40;ms<=3060 && s.mode;ms+=10) {
        c=command(&t,5,0);demo_core_receive(&s,&c,ms);count+=30;
        demo_core_tick(&s,count,ms,&t);
        if(s.mode)assert(s.cmd.current_A[0]<0);
    }
    assert(s.mode==0 && s.fault==16 && s.applied==0);
    /* Fresh near-rest samples complete after a settling interval. */
    begin_stop(&s,&t);
    for(unsigned ms=40;ms<=210 && s.mode;ms+=10) {
        c=command(&t,5,0);demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
    }
    assert(s.mode==0 && s.fault==0 && s.applied==0);
    /* Immediate STOP and stale command fault preempt normal stopping. */
    begin_stop(&s,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,31);assert(s.mode==0 && s.applied==0);
    begin_stop(&s,&t);
    count=0;for(unsigned ms=40;ms<=110;ms+=10){count+=30;demo_core_tick(&s,count,ms,&t);}
    assert(s.mode==0 && s.fault==1 && s.applied==0);
    /* Excess back EMF faults rather than claiming an impossible current limit. */
    begin_stop(&s,&t);
    demo_core_tick(&s,140,40,&t);assert(s.mode==0 && s.fault==15);
    /* Headroom guard is symmetric and derives its threshold from voltage/R/I. */
    float threshold=(12*DEMO_CONFIG.max_duty-DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A)/DEMO_CONFIG.ke_V_s_rad;
    for(int sign=-1;sign<=1;sign+=2) {
        float slow[2]={sign*threshold*.99f,sign*threshold*.99f};
        float fast[2]={sign*threshold*1.01f,sign*threshold*1.01f};
        assert(!rover_needs_early_stop(&DEMO_CONFIG,slow,12));
        assert(rover_needs_early_stop(&DEMO_CONFIG,fast,12));
    }
    arm(&s,&t,3);s.dynamics.x[1]=2;
    demo_core_tick(&s,0,30,&t);assert(s.mode==3 && !s.auto_stopping);
    /* Real encoder speed, not that ideal speed, activates autonomous stopping. */
    c=command(&t,3,0);demo_core_receive(&s,&c,30);
    demo_core_tick(&s,84,40,&t);assert(s.mode==5 && s.auto_stopping && (t.flags&16));
    /* Old-mode heartbeats in flight cannot rearm or restart the deadline. */
    float elapsed=s.normal_stop.elapsed_s;
    c=command(&t,3,0);demo_core_receive(&s,&c,40);
    assert(s.mode==5 && s.normal_stop.elapsed_s==elapsed);
    c=command(&t,0,0);demo_core_receive(&s,&c,41);
    assert(s.mode==0 && s.applied==0);
    /* Ideal 5-degree recovery must be independent of physical encoder motion. */
    for(int sign=-1;sign<=1;sign+=2) {
        DemoCore fixed,moving;DemoFrame tf,tm,cf,cm;
        arm(&fixed,&tf,3);arm(&moving,&tm,3);
        fixed.dynamics.x[2]=moving.dynamics.x[2]=sign*5*.0174532925f;
        int32_t count_m=0;bool different_output=false;
        for(unsigned ms=30;ms<=12020;ms+=10) {
            cf=command(&tf,3,0);cm=command(&tm,3,0);
            demo_core_receive(&fixed,&cf,ms);demo_core_receive(&moving,&cm,ms);
            count_m+=(ms%200<100)?4:-4;
            demo_core_tick(&fixed,0,ms,&tf);demo_core_tick(&moving,(uint32_t)count_m,ms,&tm);
            assert(fixed.mode==3 && moving.mode==3);
            for(unsigned k=0;k<4;k++)assert(fabsf(fixed.dynamics.x[k]-moving.dynamics.x[k])<1e-6f);
            if(fabsf(fixed.applied-moving.applied)>.01f)different_output=true;
            float wi=moving.enc.velocity_m_s/DEMO_CONFIG.radius_m;
            float ii=(moving.applied*12-DEMO_CONFIG.ke_V_s_rad*wi)/DEMO_CONFIG.resistance_ohm;
            assert(fabsf(ii)<=DEMO_CONFIG.model_current_limit_A+1e-5f);
        }
        assert(different_output);assert(fabsf(fixed.dynamics.x[2])<.001f);
        assert(fabsf(fixed.dynamics.x[1])<.001f);
    }
    /* Mode C: a fast-moving but near-upright VIRTUAL rover gets a
       progressively filtered speed-opposing LQR reference, not a direct
       physical duty override. Positive velocity -> negative force bias.
       Physical encoder still independently governs hardware headroom. */
    arm(&s,&t,3);
    s.dynamics.x[0]=0;s.dynamics.x[1]=1.2f;
    s.dynamics.x[2]=0;s.dynamics.x[3]=0;
    c=command(&t,3,0);demo_core_receive(&s,&c,30);
    demo_core_tick(&s,0,30,&t);
    assert(s.mode==3);
    assert(s.balance_assist_force_N<0.0f);
    assert(s.balance_assist_force_N>=-20.0f);
    assert((t.flags&64u)!=0u); /* board reports Mode C bias active */
    assert(fabsf(s.balance_assist_reference_m-
                 s.balance_assist_force_N/DEMO_CONFIG.K[0])<1e-6f);
    /* STOP must clear the filtered bias; it may not survive rearm. */
    c=command(&t,0,0);demo_core_receive(&s,&c,31);
    assert(s.mode==0 && s.balance_assist_force_N==0 &&
           s.balance_assist_reference_m==0);
    /* High lean inhibits a NEW speed bias and preserves normal LQR guard. */
    arm(&s,&t,3);
    s.dynamics.x[1]=1.2f;
    s.dynamics.x[2]=.25f;
    c=command(&t,3,0);demo_core_receive(&s,&c,30);
    demo_core_tick(&s,0,30,&t);
    assert(s.mode==3 && fabsf(s.balance_assist_force_N)<1e-5f);
    /* Controller demo ends a large VIRTUAL lean before the 90 degree
       horizontal plant limit. The emergency/normal-stop mechanisms stay
       independent of this simulation-only cutoff. */
    arm(&s,&t,3);
    s.dynamics.x[2]=.62f; /* about 35.5 degrees */
    c=command(&t,3,0);demo_core_receive(&s,&c,30);
    demo_core_tick(&s,0,30,&t);
    assert(s.mode==5 && s.balance_failed && s.auto_stopping);
    assert(s.balance_assist_force_N==0.0f);
    c=command(&t,0,0);demo_core_receive(&s,&c,31);
    assert(s.mode==0 && s.applied==0.0f);
    /* A fallen pendulum freezes at horizontal and cannot keep balancing. */
    for(unsigned mode=3;mode<=4;mode++)for(int sign=-1;sign<=1;sign+=2) {
        arm(&s,&t,mode);s.dynamics.x[2]=sign*1.56f;s.dynamics.x[3]=sign*5.0f;
        demo_core_tick(&s,0,30,&t);
        assert(s.balance_failed && s.auto_stopping && s.mode==5 && (t.flags&32));
        assert(fabsf(fabsf(s.dynamics.x[2])-ROVER_BALANCE_FAILED_RAD)<1e-6f);
        float frozen=s.dynamics.x[2];
        for(unsigned ms=40;ms<=200;ms+=10) {
            c=command(&t,mode,0);demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
            assert(s.dynamics.x[2]==frozen);
        }
        assert(s.mode==0 && s.applied==0 && s.balance_failed);
    }
    /* Unloaded motor emulation: real encoder remains a separate measurement
       while the ideal rover generates the reference motion. */
    demo_core_config(&cfg);
    assert((cfg.flags&64u)==64u);
    arm(&s,&t,7);
    assert(s.mode==7 && s.enc.position_m==0);
    demo_core_tick(&s,0,30,&t);
    assert(s.mode==7 && isfinite(s.applied));
    assert(fabsf(s.applied)<=.20001f);
    assert(fabsf(s.cmd.current_A[0])<=DEMO_CONFIG.model_current_limit_A+1e-4f);
    demo_core_state(&s,&state);
    assert(state.flags==7 && isfinite(state.v[7]) && isfinite(state.v[8]));
    /* A stale independent prediction must be discarded, not drive motion.
       Frozen encoder/nonzero lean failure is exercised separately below. */
    /* arm() initializes one degree of lean, so compare against an
       identical uncorrupted controller rather than requiring zero PWM. */
    DemoCore clean=s;
    DemoFrame clean_t=t;
    s.target_dynamics.x[0]=1.0f;
    c=command(&t,7,0);
    demo_core_receive(&s,&c,40);
    demo_core_receive(&clean,&c,40);
    demo_core_tick(&s,0,40,&t);
    demo_core_tick(&clean,0,40,&clean_t);
    assert(s.mode==7 && s.fault==0);
    assert(clean.mode==s.mode && clean.fault==s.fault);
    assert(fabsf(s.target_dynamics.x[0]-clean.target_dynamics.x[0])<1e-6f);
    assert(fabsf(s.applied-clean.applied)<1e-6f);
    c=command(&t,0,0);demo_core_receive(&s,&c,50);
    assert(s.mode==0 && s.applied==0);
    /* Mode 7 regression: with disconnected motor power, stationary encoder
       feedback must NOT let the observed virtual pendulum balance itself.
       Loaded target may move independently, but observed position remains zero. */
    arm(&s,&t,7);
    s.dynamics.x[2]=.0872664626f; /* five degrees */
    s.target_dynamics.x[2]=.0872664626f;
    float initial_lean=fabsf(s.dynamics.x[2]);
    bool observed_fell=false;
    for(unsigned ms=30;ms<=2000 && s.mode==7;ms+=10) {
        c=command(&t,7,.0872664626f);
        demo_core_receive(&s,&c,ms);
        demo_core_tick(&s,0,ms,&t);
        assert(fabsf(s.dynamics.x[0])<1e-6f);
        assert(fabsf(s.dynamics.x[1])<1e-6f);
        if(fabsf(s.dynamics.x[2])>initial_lean+.005f) observed_fell=true;
    }
    assert(observed_fell);
    /* Trajectory configuration is latched at arm, and changing it mid-run
       cannot silently alter the motor reference. */
    demo_core_config(&cfg);assert(cfg.flags&128u);
    DemoFrame trajectory_packet;
    for(unsigned feedback_mode=3;feedback_mode<=7;feedback_mode+=(feedback_mode==4?3:1)) {
        assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);
        c=command(&t,feedback_mode,.0174532925f);
        c.v[6]=1;c.v[7]=.2f;c.v[8]=8;
        demo_core_receive(&s,&c,20);
        assert(s.mode==feedback_mode && s.trajectory_mode==1);
        demo_core_tick(&s,0,30,&t);
        assert(s.trajectory_phase_s>0 && s.trajectory_ref_p>=0);
        demo_core_trajectory(&s,&trajectory_packet);
        assert(trajectory_packet.type==5 && trajectory_packet.flags==1);
        assert(trajectory_packet.seq==t.seq && trajectory_packet.ms==t.ms);
        for(unsigned i=0;i<10;i++)assert(isfinite(trajectory_packet.v[i]));
        DemoFrame electrical_packet;
        demo_core_electrical(&s,&electrical_packet);
        assert(electrical_packet.type==6 && electrical_packet.seq==t.seq && electrical_packet.ms==t.ms);
        for(unsigned i=0;i<6;i++)assert(isfinite(electrical_packet.v[i]));
        assert(electrical_packet.v[2]>0);
        if(feedback_mode==7)assert(electrical_packet.flags==7);
        if(s.mode==feedback_mode) {
            c=command(&t,feedback_mode,.0174532925f);
            c.v[6]=2;c.v[7]=.2f;c.v[8]=8;
            demo_core_receive(&s,&c,30);
            assert(s.mode==0 && s.fault==4);
        }
    }
    /* Compare active firmware reference to the shared generator at each tick. */
    for(unsigned warp_mode=1;warp_mode<=2;warp_mode++) {
        assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);c=command(&t,3,0);
        c.v[6]=(float)warp_mode;c.v[7]=.2f;c.v[8]=8;
        demo_core_receive(&s,&c,20);
        RoverTimeWarp expected={0};
        for(unsigned ms=30;ms<=230;ms+=10) {
            bool saturated=s.virtual_cmd.saturated;
            c=command(&t,3,0);c.v[6]=(float)warp_mode;c.v[7]=.2f;c.v[8]=8;
            demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
            assert(s.mode==3);
            double warp_state[4]={s.dynamics.x[0],s.dynamics.x[1],s.dynamics.x[2],s.dynamics.x[3]};
            float warp_wheels[2]={s.dynamics.x[1]/DEMO_CONFIG.radius_m,s.dynamics.x[1]/DEMO_CONFIG.radius_m};
            assert(rover_time_warp_step(&expected,(double).2f,8,warp_mode==2,warp_state,(double)(10*.001f),
                saturated||rover_needs_early_stop(&DEMO_CONFIG,warp_wheels,s.battery)));
            assert(fabs(s.trajectory_ref_p-expected.p)<1e-6);
            assert(fabs(s.trajectory_ref_v-expected.v)<1e-6);
            assert(fabs(s.trajectory_ref_accel-expected.a)<1e-6);
        }
        c=command(&t,0,0);demo_core_receive(&s,&c,230);
        demo_core_tick(&s,0,240,&t);c=command(&t,3,0);
        c.v[6]=(float)warp_mode;c.v[7]=.2f;c.v[8]=8;
        demo_core_receive(&s,&c,240);
        assert(s.mode==3 && s.warp.phase==0 && s.warp.weight==0);
        s.trajectory_duration_s=0;
        demo_core_tick(&s,0,250,&t);
        assert(s.mode==0 && s.fault==4 && s.applied==0);
    }
    double mix_in[15]={1,1,12,0,0,0.1,.4,.05,.1,2,.01,.2,4,.9,2};
    double mix_out[4];
    assert(rover_yaw_mix(mix_in,true,mix_out));
    assert(fabs(mix_out[0]+mix_out[1]-2)<1e-9 && mix_out[1]>mix_out[0]);
    mix_in[5]=100;
    assert(rover_yaw_mix(mix_in,true,mix_out) && mix_out[3]==1);
    assert(fabs(mix_out[0]+mix_out[1]-2)<1e-9 && fabs(mix_out[1])<=4);
    assert(rover_yaw_mix(mix_in,false,mix_out) && mix_out[0]==1 && mix_out[1]==1);
    mix_in[3]=100;
    assert(!rover_yaw_mix(mix_in,true,mix_out));
    /* Full virtual course, with diagnostics before timeout. */
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);
    c=command(&t,3,0);c.v[6]=3;c.v[7]=5;c.v[8]=8;
    demo_core_receive(&s,&c,20);
    assert(s.mode==3 && s.course.stage==1);
    unsigned previous_stage=1;
    for(unsigned ms=30;ms<=600020 && s.course.stage!=6;ms+=10){
        c=command(&t,3,0);c.v[6]=3;c.v[7]=5;c.v[8]=8;
        demo_core_receive(&s,&c,ms);
        if(s.course.stage==4 && ms%5000==0){
            printf("TURN t=%.2f p=%.4f v=%.4f theta=%.3f omega=%.3f heading=%.3f target=%.3f rate=%.3f phase=%.3f limited=%d saturated=%d dwell=%.3f\n",
                ms/1000.0,s.dynamics.x[0],s.dynamics.x[1],s.dynamics.x[2]*57.2957795,s.dynamics.x[3]*57.2957795,s.heading*57.2957795,s.heading_target*57.2957795,s.yaw_rate*57.2957795,s.heading_phase,s.yaw_limited,s.virtual_cmd.saturated,s.course.dwell);
            fflush(stdout);
        }
        demo_core_tick(&s,0,ms,&t);
        if(s.mode!=3){printf("Course fault: ms=%u stage=%u fault=%u\n",ms,previous_stage,s.fault);fflush(stdout);}
        assert(s.mode==3);
        assert(s.course.stage>=previous_stage && s.course.stage<=previous_stage+1);
        for(unsigned j=0;j<2;j++){
            assert(isfinite(s.virtual_cmd.current_A[j]));
            assert(fabsf(s.virtual_cmd.current_A[j])<=DEMO_CONFIG.model_current_limit_A+1e-4f);
            assert(fabsf(s.virtual_cmd.duty[j])<=DEMO_CONFIG.max_duty+1e-5f);
        }
        if(s.course.stage!=previous_stage){
            printf("Stage %u time %.2f p=%.3f heading=%.2f\n",s.course.stage,ms/1000.0,s.dynamics.x[0],s.heading*57.2957795);
            fflush(stdout);previous_stage=s.course.stage;
        }
    }
    assert(s.course.stage==6);
    {DemoFrame hold;demo_core_trajectory(&s,&hold);assert(hold.count==6 && fabsf(hold.v[0]-13)<1e-5f && fabsf(hold.v[3]-13)<1e-5f && hold.v[1]==0 && hold.v[2]==0);}
    assert(fabs(s.dynamics.x[0]-13)<=.05);
    assert(fabs(s.heading+3.141592653589793)<=.07);
    c=command(&t,0,0);demo_core_receive(&s,&c,s.tick);
    assert(s.mode==0 && s.course.stage==0 && !s.yaw_enabled && s.applied==0);
    puts("Full firmware course traversal passed");
    /* Mode 7 course requires both encoders. */
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);
    c=command(&t,7,0);c.v[6]=3;c.v[7]=5;c.v[8]=8;
    demo_core_receive(&s,&c,20);
    assert(s.mode==0 && s.fault==4);
    /* Synthetic perfect wheel feedback: exercise the actual mode 7 course
       and tracking code, not a physical motor plant or gain validation. */
    RoverOdometry od={0};
    assert(demo_core_init(&s,0,0));
    assert(demo_core_dual_feedback(&s,&od));
    demo_core_tick(&s,0,10,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);
    c=command(&t,7,0);c.v[6]=3;c.v[7]=5;c.v[8]=8;
    demo_core_receive(&s,&c,20);
    assert(s.mode==7 && s.course.stage==1);
    bool differential=false;
    for(unsigned ms=30;ms<=600020 && s.course.stage!=6;ms+=10){
        DemoDynamics predicted=s.target_dynamics;
        assert(demo_dynamics_step_dual(&predicted,true,0,0,s.virtual_applied,s.battery,s.disturbance,.01f,s.yaw_enabled?s.virtual_duty:NULL,s.yaw_rate));
        float previous_speed=od.speed;
        od.speed=predicted.x[1]+s.pitch_velocity_correction;
        od.position+=.005f*(previous_speed+od.speed);
        double yaw_next[2];
        assert(demo_dynamics_yaw(&predicted,s.virtual_duty,s.battery,od.yaw_rate,.01f,yaw_next));
        od.heading+=(float)yaw_next[1];od.yaw_rate=(float)yaw_next[0];
        for(unsigned j=0;j<2;j++){
            float sign=j?1.f:-1.f;
            od.wheel[j].position_m=od.position+sign*od.heading*.4064f/2;
            od.velocity[j]=od.speed+sign*od.yaw_rate*.4064f/2;
            od.wheel[j].velocity_m_s=od.velocity[j];
        }
        assert(demo_core_dual_feedback(&s,&od));
        c=command(&t,7,0);c.v[6]=3;c.v[7]=5;c.v[8]=8;
        demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
        if(s.mode!=7){printf("Mode 7 fault at %u ms: mode=%u fault=%u stage=%u\n",ms,s.mode,s.fault,s.course.stage);fflush(stdout);}
        assert(s.mode==7);
        for(unsigned j=0;j<2;j++){
            assert(isfinite(s.cmd.duty[j]));
            assert(fabsf(s.cmd.duty[j])<=DEMO_CONFIG.max_duty+1e-5f);
            assert(fabsf(s.cmd.current_A[j])<=DEMO_CONFIG.model_current_limit_A+1e-4f);
        }
        if(fabsf(s.cmd.duty[0]-s.cmd.duty[1])>.01f)differential=true;
    }
    assert(s.course.stage==6 && differential);
    assert(fabs(od.position-13)<=.05);
    {DemoFrame hold;demo_core_trajectory(&s,&hold);assert(hold.count==6 && fabsf(hold.v[0]-13)<1e-5f && hold.v[1]==0);}
    assert(fabs(s.heading+3.141592653589793)<=.07);
    c=command(&t,0,0);demo_core_receive(&s,&c,s.tick);
    assert(s.mode==0 && s.cmd.duty[0]==0 && s.cmd.duty[1]==0);
    puts("Dual motor course with synthetic encoder feedback passed");
    /* Independent motor plant course diagnostic: never substitute target
       position or speed for measured encoder feedback. */
    for(unsigned friction=0;friction<2;friction++){
        uint32_t counts[2]={0,0},arr[2]={UINT32_MAX,65535};
        int signs[2]={1,1};
        double w[2]={0},position[2]={0},peak=0;
        unsigned ms;
        assert(rover_odometry_init(&od,counts,arr,signs));
        assert(demo_core_init(&s,0,0));
        assert(demo_core_dual_feedback(&s,&od));
        demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);c.v[2]=11.1f;demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);
        c=command(&t,7,0);c.v[2]=11.1f;c.v[6]=3;c.v[7]=5;c.v[8]=8;
        demo_core_receive(&s,&c,20);
        assert(s.mode==7);
        for(ms=30;ms<=600020 && s.mode==7 && s.course.stage!=6;ms+=10){
            for(unsigned j=0;j<2;j++){
                double volts=11.1*s.cmd.duty[j];
                double amps=(volts-DEMO_CONFIG.ke_V_s_rad*w[j])/DEMO_CONFIG.resistance_ohm;
                peak=fmax(peak,fabs(amps));
                double steady=volts/(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A);
                if(friction)w[j]=friction_motor_step(w[j],volts,j);else w[j]+=(steady-w[j])*(1-exp(-.01/.08));
                position[j]+=.01*w[j];
                counts[j]=(uint32_t)(int64_t)llround(position[j]*DEMO_CONFIG.counts_per_rev/6.283185307179586)&arr[j];
            }
            assert(rover_odometry_update(&od,counts,.01f,.4064f,.03f,&DEMO_CONFIG));
            assert(demo_core_dual_feedback(&s,&od));
            c=command(&t,7,0);c.v[2]=11.1f;c.v[6]=3;c.v[7]=5;c.v[8]=8;
            unsigned stage_before=s.course.stage;
            if(friction && (ms%1000==0 || s.course.elapsed>=119.98f)){
                double target=s.course_origin+(stage_before%2?rover_course_distance(stage_before):0);
                printf("Friction course trace ms=%u stage=%u elapsed=%.3f dwell=%.3f p_error=%.5f v=%.5f lean_deg=%.4f rate_deg_s=%.4f heading_error_deg=%.4f yaw_rate_deg_s=%.4f phase=%.4f duration=%.4f yaw_limited=%d saturated=%d duty_L=%.4f duty_R=%.4f\n",
                    ms,stage_before,s.course.elapsed,s.course.dwell,s.dynamics.x[0]-target,s.dynamics.x[1],s.dynamics.x[2]*57.2957795,s.dynamics.x[3]*57.2957795,(s.heading-s.heading_target)*57.2957795,s.yaw_rate*57.2957795,s.warp.phase,s.trajectory_duration_s,s.yaw_limited,s.virtual_cmd.saturated,s.cmd.duty[0],s.cmd.duty[1]);
            }
            demo_core_receive(&s,&c,ms);
            if(s.mode!=7)printf("Course command fault ms=%u stage=%u fault=%u\n",ms,stage_before,s.fault);
            else {
                demo_core_tick(&s,counts[0],ms,&t);
                if(s.mode!=7)printf("Course tick exit ms=%u stage=%u mode=%u fault=%u\n",ms,stage_before,s.mode,s.fault);
            }
            for(unsigned j=0;j<2;j++)assert(isfinite(s.cmd.duty[j]) && fabsf(s.cmd.duty[j])<=DEMO_CONFIG.max_duty+1e-5f);
        }
        bool completed=s.mode==7 && s.course.stage==6 && fabs(od.position-13)<=.10 && fabs(od.heading+3.141592653589793)<=.10;
        printf("Motor course acceptance: %s elapsed_ms=%u stage=%u fault=%u measured_p=%.3f measured_heading=%.3f peak_A=%.3f\n",completed?"PASS":"FAIL",ms-30,s.course.stage,s.fault,od.position,od.heading,peak);
        fflush(stdout);
        if(!friction)assert(completed);
        printf("Course model friction=%u result=%s mode=%u fault=%u\n",friction,completed?"PASS":"FAIL",s.mode,s.fault);
        c=command(&t,0,0);c.v[2]=11.1f;demo_core_receive(&s,&c,ms);
        assert(s.mode==0 && s.cmd.duty[0]==0 && s.cmd.duty[1]==0);
    }


    puts("Shared yaw voltage allocation and headroom tests passed");
    puts("Shared trajectory integration, reset and fault rejection passed");
    puts("Derived force, ideal and encoder modes, and unloaded motor emulation safety passed");
}
