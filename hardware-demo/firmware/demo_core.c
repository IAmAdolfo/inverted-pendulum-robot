/* Hardware-independent protocol/state machine; exercised by host C tests.
   Feedback is selected explicitly: measured encoder or on-board ideal plant.
   The PC selects the initial angle and disturbance, never physical p/v. */
#include "demo_core.h"
#include "rover_trajectory.h"
#include "demo_config.h"
#include <math.h>
#include <string.h>
/* THIS IS A HYBRID DEMO: encoder counts are read from the REAL motor,
 * while modes 3/4 compute a virtual pendulum on the STM32.
 * Mode 1 remains compatible with the older PC pendulum protocol.
 * The shared C controller computes a duty, and the board adapter may apply
 * that duty only when the demo is explicitly enabled and safe to run.
 * This is not yet physical pendulum balancing with an IMU.
 */
static void put32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
uint16_t demo_crc(const uint8_t *p,size_t n) {
    uint16_t c=0xffff;
    while(n--) { c^=(uint16_t)*p++<<8; for(unsigned i=0;i<8;i++)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0)); }
    return c;
}
void demo_encode(const DemoFrame *f,uint8_t out[64]) {
    memset(out,0,64);out[0]='R';out[1]='V';out[2]=1;out[3]=f->type;
    put32(out+4,f->seq);put32(out+8,f->ms);put32(out+12,f->flags);put32(out+16,f->count);
    for(unsigned i=0;i<10;i++) { uint32_t u;memcpy(&u,&f->v[i],4);put32(out+20+i*4,u); }
    uint16_t c=demo_crc(out,62);out[62]=(uint8_t)c;out[63]=(uint8_t)(c>>8);
}
bool demo_decode(const uint8_t in[64],DemoFrame *f) {
    if(in[0]!='R'||in[1]!='V'||in[2]!=1||in[60]||in[61]||demo_crc(in,62)!=((uint16_t)in[62]|((uint16_t)in[63]<<8)))return false;
    memset(f,0,sizeof(*f));f->type=in[3];f->seq=get32(in+4);f->ms=get32(in+8);f->flags=get32(in+12);f->count=get32(in+16);
    for(unsigned i=0;i<10;i++) { uint32_t u=get32(in+20+i*4);memcpy(&f->v[i],&u,4); }
    return true;
}
bool demo_core_init(DemoCore *s,uint32_t count,uint32_t ms) {
    memset(s,0,sizeof(*s));s->tick=ms;s->battery=11.1f;
    return rover_config_valid(&DEMO_CONFIG)&&rover_encoder_init(&s->enc,count,UINT32_MAX,DEMO_ENCODER_SIGN);
}
bool demo_core_dual_feedback(DemoCore *s,const RoverOdometry *o) {
    if(!s||!o||!isfinite(o->speed)||!isfinite(o->position)||!isfinite(o->heading)||!isfinite(o->yaw_rate))return false;
    for(unsigned j=0;j<2;j++)if(!isfinite(o->velocity[j]))return false;
    s->odometry=*o;s->dual_feedback=true;return true;
}
/* Internal heading command for the future course supervisor; no wire protocol change. */
bool demo_core_heading(DemoCore *s,double angle,double duration) {
    if(!s||(s->mode!=3&&s->mode!=7)||!isfinite(angle)||fabs(angle)>3.141592653589793||!isfinite(duration)||duration<1||duration>120)return false;
    s->heading_target=s->heading+angle;s->heading_origin=(float)s->heading;
    s->heading_duration=duration;s->heading_phase=0;s->yaw_enabled=true;return true;
}
static RoverStatus yaw_step(DemoCore *s,const RoverState *x,float dt) {
    if(!s->yaw_enabled)return ROVER_OK;
    RoverTrajectoryReference ref;
    double moment,out[4];
    s->heading_phase=fmin(s->heading_duration,s->heading_phase+((s->yaw_limited||fabs(x->theta)>.0523598776)?0:dt));
    if(!rover_trajectory_evaluate(s->heading_origin,s->heading_target,s->heading_duration,0,s->heading_phase,&ref)
       ||!rover_yaw_command(1.8,1.7,.65,1.2,ref.position,ref.velocity,ref.acceleration,s->heading,s->yaw_rate,&moment))return ROVER_BAD_SAMPLE;
    double in[15]={s->virtual_cmd.voltage_V[0],s->virtual_cmd.voltage_V[1],s->battery,x->v,s->yaw_rate,moment,.4064,DEMO_CONFIG.radius_m,
        DEMO_CONFIG.ke_V_s_rad,DEMO_CONFIG.resistance_ohm,DEMO_CONFIG.viscous_Nm_s_rad,DEMO_CONFIG.kt_Nm_A,
        DEMO_CONFIG.motors[0]+DEMO_CONFIG.motors[1],DEMO_CONFIG.max_duty,DEMO_CONFIG.model_current_limit_A};
    bool allow=fabs(x->theta)<.0523598776 && fabs(x->omega)<.5235987756 && !s->virtual_cmd.saturated;
    if(!rover_yaw_mix(in,allow,out))return ROVER_BAD_SAMPLE;
    s->yaw_limited=out[3]!=0||!allow;
    for(unsigned j=0;j<2;j++){
        s->virtual_cmd.voltage_V[j]=(float)out[j];
        s->virtual_cmd.duty[j]=(float)(out[j]/s->battery);
        s->virtual_cmd.current_A[j]=(float)((out[j]-DEMO_CONFIG.ke_V_s_rad*(x->v+(j?1:-1)*s->yaw_rate*.4064/2)/DEMO_CONFIG.radius_m)/DEMO_CONFIG.resistance_ohm);
    }
    return ROVER_OK;
}
void demo_core_stop(DemoCore *s,unsigned fault) {
    if(fault && !s->first_fault)s->first_fault=fault;
    if(fault==1 && s->mode)s->watchdog_events++;
    s->requested_duty[0]=s->requested_duty[1]=0;
    s->pitch_velocity_correction=0;
    s->course=(RoverCourse){0};memset(s->side_integral,0,sizeof(s->side_integral));memset(s->side_error_s,0,sizeof(s->side_error_s));s->yaw_enabled=false;s->yaw_limited=false;s->virtual_duty[0]=s->virtual_duty[1]=0;
    s->mode=0;s->applied=0;s->virtual_applied=0;s->fault=fault;s->stop_seen=false;s->disturbance=0;
    s->balance_assist_force_N=0;s->balance_assist_reference_m=0;
    s->tracking_integral=s->tracking_error_s=s->tracking_target_m_s=0;
    s->tracking_pos_error_m=s->tracking_speed_error_m_s=0;
    memset(&s->cmd,0,sizeof(s->cmd));
}
/* Onboard reference: trajectory progress never depends on USB scheduling. */
static bool trajectory_step(DemoCore *s,const RoverState *x,float dt,RoverState *ref) {
    if(!s->trajectory_mode){if(s->course.stage)ref->p=s->course_origin;return true;}
    const double state[4]={x->p-s->course_origin,x->v,x->theta,x->omega};
    const float wheels[2]={x->v/DEMO_CONFIG.radius_m,x->v/DEMO_CONFIG.radius_m};
    const bool virtual_feedback=s->mode==3||s->mode==7;
    const bool limited=(virtual_feedback?s->virtual_cmd.saturated:s->cmd.saturated)
        ||rover_needs_early_stop(&DEMO_CONFIG,wheels,s->battery);
    RoverTrajectoryReference nominal;
    if(!rover_time_warp_step(&s->warp,s->trajectory_distance_m,s->trajectory_duration_s,
                             s->trajectory_mode==2,state,dt,limited)
       ||!rover_trajectory_evaluate(0,s->trajectory_distance_m,s->trajectory_duration_s,0,
                 s->dynamics.time,&nominal))return false;
    s->trajectory_phase_s=(float)s->warp.phase;
    s->trajectory_rate=(float)s->warp.rate;
    s->trajectory_rate_dot=(float)s->warp.rate_dot;
    s->trajectory_ref_p=(float)s->warp.p;s->trajectory_ref_v=(float)s->warp.v;
    s->trajectory_ref_accel=(float)s->warp.a;
    s->trajectory_nominal_p=(float)nominal.position;
    s->trajectory_nominal_v=(float)nominal.velocity;
    s->trajectory_nominal_accel=(float)nominal.acceleration;
    ref->p+=s->course_origin+s->trajectory_ref_p;ref->v+=s->trajectory_ref_v;
    return true;
}

static bool course_step(DemoCore *s,const RoverState *x,float dt){
    unsigned stage=s->course.stage;
    const bool slalom=s->arm_trajectory_mode==4;
    const unsigned hold=slalom?ROVER_SLALOM_HOLD_STAGE:6;
    if(!stage || stage>hold || (!slalom && stage==hold))return true;
    bool straight=slalom?rover_slalom_distance(stage)>0:stage%2!=0;
    double distance=slalom?rover_slalom_distance(stage):rover_course_distance(stage);
    double target=s->course_origin+(straight?distance:0);
    bool ready=fabs(x->p-target)<=.05 && fabs(x->v)<=.03 &&
        fabs(x->theta)<=.01745329252 && fabs(x->omega)<=.05235987756 &&
        fabs(s->heading-s->heading_target)<=(slalom?rover_slalom_heading_tolerance(stage,s->course.dwell):.03490658504) &&
        fabs(s->yaw_rate)<=.03490658504 && !s->yaw_limited && !s->virtual_cmd.saturated &&
        (stage==hold || (straight?s->warp.phase>=s->trajectory_duration_s:s->heading_phase>=s->heading_duration));
    if(stage==hold){
        s->course.dwell=ready?s->course.dwell+dt:0;
        if(s->course.dwell>=30){s->course.stage++;s->course.dwell=0;}
        return true; /* Completion keeps balancing; never disable motors here. */
    }
    if(!rover_course_ready(&s->course,dt,ready))return s->course.elapsed<120;
    if(straight)s->course_origin=(float)target;
    unsigned next=s->course.stage;
    s->trajectory_mode=0;
    if(next==hold)return true;
    double next_distance=slalom?rover_slalom_distance(next):(next%2?rover_course_distance(next):0);
    if(next_distance==0)return demo_core_heading(s,slalom?s->heading_target+rover_slalom_turn(next)-s->heading:-1.5707963267948966,5);
    s->trajectory_mode=2;s->trajectory_distance_m=(float)next_distance;
    s->trajectory_duration_s=8;memset(&s->warp,0,sizeof(s->warp));
    return true;
}

void demo_core_receive(DemoCore *s,const DemoFrame *f,uint32_t now) {
    if(f->type!=1)return;
    /* Any valid STOP is honored even if delayed; it never turns a motor on. */
    if(f->flags==0) { demo_core_stop(s,0);s->stop_seen=true;return; }
#if defined(DEMO_SCOPE_TEST) && DEMO_SCOPE_TEST
    /* Scope build permits only the configured bounded 200 ms jog.
       Never run closed-loop control without verified encoder feedback. */
    if(f->flags!=2) { demo_core_stop(s,7);return; }
    if(f->v[6]!=0 && f->v[6]!=1){demo_core_stop(s,4);return;}
    if(s->mode==2 && s->jog_side!=(unsigned)f->v[6]){demo_core_stop(s,4);return;}
#endif
    /* Echo the latest board seq/time: old buffered packets cannot renew the
       watchdog. Sequence comparison is modular across uint32 wrap. */
    if((f->flags!=1&&f->flags!=2&&f->flags!=3&&f->flags!=4&&f->flags!=5&&f->flags!=7)||s->seq-f->seq>5u||now-f->ms>DEMO_TIMEOUT_MS)return;
    if(s->have_reply && (f->seq-s->accepted_seq==0 || f->seq-s->accepted_seq>=0x80000000u))return;
    s->have_reply=true;s->accepted_seq=f->seq;s->echo_ms=f->ms;
    for(unsigned i=0;i<10;i++)if(!isfinite(f->v[i])) { demo_core_stop(s,4);return; }
    if((DEMO_CONFIG.max_angle_rad>0 && fabsf(f->v[0])>DEMO_CONFIG.max_angle_rad) || fabsf(f->v[1])>20 ||
       f->v[2]<DEMO_CONFIG.battery_min_V || f->v[2]>DEMO_CONFIG.battery_max_V ||
       (f->flags<=2 && fabsf(f->v[3]-s->enc.position_m)>2) || fabsf(f->v[4])>DEMO_JOG_DUTY+0.000001f || fabsf(f->v[5])>20 || (f->flags>=3 && f->flags!=5 && (f->v[6]<0 || f->v[6]>4 || floorf(f->v[6])!=f->v[6] || fabsf(f->v[7])>20 || (f->v[6]!=0 && (f->v[8]<1 || f->v[8]>120))))) { demo_core_stop(s,4);return; }
    if(f->flags==4 && f->v[6]==4){demo_core_stop(s,4);return;}
    if(f->flags==7 && f->v[9]!=0.0f && f->v[9]!=1.0f){demo_core_stop(s,4);return;}
    if(f->flags==2 && (f->v[9]<0 || f->v[9]>2 || floorf(f->v[9])!=f->v[9])){demo_core_stop(s,4);return;}
    if(f->flags==2 && f->v[9]!=0 && (f->v[7]!=2000 || fabsf(f->v[4])<=.10f || !s->dual_feedback)){demo_core_stop(s,4);return;}
    if(f->flags==2 && (f->v[6]!=0 && f->v[6]!=1)){demo_core_stop(s,4);return;}
    if(f->flags==2 && f->v[7]!=0 && f->v[7]!=200 && f->v[7]!=500 && f->v[7]!=1000 && f->v[7]!=2000){demo_core_stop(s,4);return;}
#if defined(DEMO_SCOPE_TEST) && DEMO_SCOPE_TEST
    if(f->flags==2 && f->v[7]>200){demo_core_stop(s,4);return;}
#endif
    if(f->flags==2 && (fabsf(f->v[4])>.100001f || f->v[7]>1000) && !s->dual_feedback){demo_core_stop(s,4);return;}
    if(s->mode==2 && f->flags==2 && (s->jog_side!=(unsigned)f->v[6] || s->jog!=f->v[4] || s->jog_duration_ms!=(f->v[7]==0?200u:(uint32_t)f->v[7]) || s->jog_profile!=(unsigned)f->v[9])){demo_core_stop(s,4);return;}
    if(f->flags!=3 && f->flags!=7 && f->v[6]==3 && f->flags!=5){demo_core_stop(s,4);return;}
    if(s->mode && s->command_seen && now-s->last_command_ms>s->max_command_gap_ms)s->max_command_gap_ms=now-s->last_command_ms;
    s->last_command_ms=now;s->command_seen=true;
    if(!DEMO_MOTOR_ALLOWED) { demo_core_stop(s,7);return; }
    if(f->flags==5 && s->mode!=5) {
        if(s->mode!=1 && s->mode!=3 && s->mode!=4 && s->mode!=7)return; /* Never arm from STOP/jog. */
        s->stopping_source=s->mode;s->mode=5;
        memset(&s->normal_stop,0,sizeof(s->normal_stop));s->disturbance=0;
        s->balance_assist_force_N=0;s->balance_assist_reference_m=0;
    }
    if(s->mode==0) {
        if(f->flags!=2 && fabsf(f->v[0])>=ROVER_BALANCE_FAILED_RAD){demo_core_stop(s,4);return;}
        if(!s->stop_seen)return;
        if(f->flags==7 && f->v[6]>=3 && !s->dual_feedback){demo_core_stop(s,4);return;} /* Faults require STOP before a new Run. */
        s->disable_balance_assist=(f->v[9]==1.0f);
        s->first_fault=0;s->watchdog_events=0;s->max_command_gap_ms=0;
        s->yaw_enabled=false;s->heading_target=0;s->heading=s->yaw_rate=0;s->virtual_duty[0]=s->virtual_duty[1]=0;
        s->forward_origin=s->odometry.position;s->encoder_heading_origin=s->odometry.heading;
        for(unsigned j=0;j<2;j++){s->side_origin[j]=s->odometry.wheel[j].position_m;s->side_integral[j]=s->side_error_s[j]=0;}
        s->auto_stopping=false;s->balance_failed=false;s->virtual_applied=0;memset(&s->virtual_cmd,0,sizeof(s->virtual_cmd));s->fault=0;s->mode=f->flags;s->stop_seen=false;s->jog_start=now;
        s->jog_side=f->v[6]==1?1u:0u;
        s->jog_profile=f->flags==2?(unsigned)f->v[9]:0;
        s->jog_duration_ms=f->flags==2 && f->v[7]!=0?(uint32_t)f->v[7]:200u;
        s->balance_assist_force_N=0;s->balance_assist_reference_m=0;
        s->tracking_integral=s->tracking_error_s=s->tracking_target_m_s=0;
        s->tracking_pos_error_m=s->tracking_speed_error_m_s=0;
        s->trajectory_mode=(s->mode==3||s->mode==4||s->mode==7)?(unsigned)f->v[6]:0;
        s->trajectory_distance_m=f->v[7];s->trajectory_duration_s=f->v[8];
        s->arm_trajectory_mode=s->trajectory_mode;s->arm_distance=f->v[7];s->arm_duration=f->v[8];
        s->course=(RoverCourse){0};s->course_origin=0;
        if(s->trajectory_mode>=3){s->course.stage=1;s->trajectory_mode=2;s->trajectory_distance_m=5;s->trajectory_duration_s=8;}
        memset(&s->warp,0,sizeof(s->warp));
        s->trajectory_phase_s=s->trajectory_rate=s->trajectory_rate_dot=0;
        s->trajectory_ref_p=s->trajectory_ref_v=s->trajectory_ref_accel=0;
        s->trajectory_nominal_p=s->trajectory_nominal_v=s->trajectory_nominal_accel=0;
        if(s->mode>=3) {
            s->reference=s->enc.position_m;
            demo_dynamics_reset(&s->dynamics,f->v[0],s->velocity);
            demo_dynamics_reset(&s->target_dynamics,f->v[0],s->velocity);
        }
    }
    /* In-flight original-mode heartbeats may arrive after an autonomous stop.
       They may maintain freshness, but cannot resume balancing or reset timing. */
    if(s->mode==5 && s->auto_stopping && f->flags==s->stopping_source)return;
    if(s->mode!=f->flags) { demo_core_stop(s,4);return; }
    if((s->mode==3||s->mode==4||s->mode==7) && ((unsigned)f->v[6]!=s->arm_trajectory_mode || f->v[7]!=s->arm_distance || f->v[8]!=s->arm_duration)) {demo_core_stop(s,4);return;}
    s->theta=f->v[0];s->omega=f->v[1];s->battery=f->v[2];
    if(s->mode<=2)s->reference=f->v[3];
    s->jog=f->v[4];s->disturbance=f->v[5];
}
static void begin_failed_balance(DemoCore *s) {
    s->fault=25;s->balance_failed=true;s->auto_stopping=true;s->stopping_source=s->mode;s->mode=5;
    s->virtual_applied=0;s->disturbance=0;memset(&s->normal_stop,0,sizeof(s->normal_stop));
    s->balance_assist_force_N=0;s->balance_assist_reference_m=0;
}
static void slowdown_output(DemoCore *s,float dt) {
    float w[2]={(s->dual_feedback?s->odometry.velocity[0]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m,(s->dual_feedback?s->odometry.velocity[1]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m};
    bool done=false;
    RoverStatus status=rover_normal_stop(&DEMO_CONFIG,&s->normal_stop,w,s->battery,dt,&s->cmd,&done);
    if(status!=ROVER_OK)demo_core_stop(s,10+(unsigned)status);
    else if(done)demo_core_stop(s,s->auto_stopping?s->fault:0);
    else s->applied=s->cmd.duty[0];
}
/* Demo-only 30-degree VIRTUAL tilt cutoff prevents extended driving of
 * an obviously failed simulated pendulum. This is not a physical IMU trip.
 * The normal stop is still model-based and zero PWM still means BRAKE. */
#define DEMO_MODE_C_VIRTUAL_TILT_CUTOFF_RAD 0.5235987756f

/* MODE C: optional balance-aware speed reduction, from the PC simulation
 * policy. No new motor commands are created: we slightly shift the POSITION
 * reference so the same shared LQR requests a speed-opposing force.
 * Only modes 3/4 (STM32 virtual-pendulum demo) use this. Not navigation.
 * The independent physical encoder headroom guard still takes precedence;
 * Mode C never overrides its auto-stop, fault, current allocator or STOP.
 *
 * Alpha is the first-order 0.15 s filter; the magnitude of this helper's
 * requested force bias is <=20 N for the FOUR-motor virtual model, and the
 * existing allocator can reduce that request further. 20 N is not a
 * measurement or physical current limit.
 */
static void demo_mode_c_reference(DemoCore *s,RoverState *reference,
                                  const RoverState *state,float dt) {
    const float c=DEMO_CONFIG.ke_V_s_rad;
    const float headroom=(s->battery*DEMO_CONFIG.max_duty-
        DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A);
    const float threshold=fmaxf(0.0f,headroom/c*DEMO_CONFIG.radius_m);
    const float onset=0.70f*threshold;
    /* In hardware emulation use each encoder's speed, not just mean travel.
       A forward bias cannot correct a pure differential turn; yaw allocation
       and independent per-wheel stopping protection remain responsible there. */
    float critical_speed=fabsf(state->v);
    if(s->mode==7 && s->dual_feedback)
        critical_speed=fmaxf(fabsf(s->odometry.velocity[0]),fabsf(s->odometry.velocity[1]));
    const float excess=fmaxf(0.0f,critical_speed-onset);
    const float angle_weight=fmaxf(0.0f,1.0f-fabsf(state->theta)/0.2094395102f); /* 12 deg */
    const float rate_weight=fmaxf(0.0f,1.0f-fabsf(state->omega)/2.0943951024f); /* 120 deg/s */
    float desired=0.0f;
    if(excess>0.0f && fabsf(state->v)>0.01f) {
        desired=-copysignf(fminf(20.0f,40.0f*excess)*
                          angle_weight*rate_weight,state->v);
    }
    const float smoothing=dt/(0.15f+dt);
    s->balance_assist_force_N+=(desired-s->balance_assist_force_N)*smoothing;
    /* F=-K*(x-ref) -> dF=K_position*d(ref.position).
       Use the compiled K, never assume its sign or numeric value. */
    const float kp=DEMO_CONFIG.K[0];
    s->balance_assist_reference_m =
        fabsf(kp)>1e-6f?s->balance_assist_force_N/kp:0.0f;
    reference->p+=s->balance_assist_reference_m;
}
/* Mode 7: observed-state LQR drives a loaded motion generator. The
 * unloaded motor tracks that reference with encoder feedback. This EMULATES KINEMATICS,
 * not inertia, torque, winding temperature or loaded current.
 * Commission gains and current model before powered tests.
 */
static float unloaded_friction_voltage(unsigned side,float target,float measured) {
    const float forward[2]={.45f,.40f}, reverse[2]={.48f,.38f};
    float magnitude=target>=0?forward[side]:reverse[side];
    float blend=target/(.035f+fabsf(target));
    /* Fade when the wheel is already outrunning the requested motion. */
    if(target*measured>0 && fabsf(measured)>fabsf(target))
        blend*=fabsf(target)/(fabsf(measured)+.001f);
    return magnitude*blend;
}
static RoverStatus emulation_output(DemoCore *s,const RoverState *virtual_x,float dt) {
    /* Outer pitch-error feedback: request corrective base velocity relative
       to the loaded reference. Provisional gains, bounded before motor PI. */
    float pitch_error=s->dynamics.x[2]-s->target_dynamics.x[2];
    float rate_error=s->dynamics.x[3]-s->target_dynamics.x[3];
    float correction=s->pitch_velocity_correction;
    float position_error=s->dynamics.x[0]-s->target_dynamics.x[0];
    float velocity_error=s->dynamics.x[1]-s->target_dynamics.x[1];
    /* Observed pitch feedback remains active in every emulation trajectory. */
    float accel=27.41f*pitch_error+7.0f*rate_error+.25f*position_error+2.3f*velocity_error;
    /* Feed forward only the correction actually admitted by the velocity bound. */
    float previous_correction=correction;
    /* Near a stationary reference, damp accumulated correction without
       disabling pitch feedback. Fade damping out during translation. */
    const float stationary_weight=1.0f-fminf(1.0f,fabsf(virtual_x->v)/0.15f);
    correction=fmaxf(-.6f,fminf(.6f,correction+dt*(accel-1.0f*stationary_weight*correction)));
    s->pitch_velocity_correction=correction;
    float correction_accel=(correction-previous_correction)/dt;
    /* Preserve full admitted correction acceleration: factorial course candidate. */
    const float ff_accel=s->target_dynamics.acceleration+correction_accel;
    /* Keep commanded speed below the independent back-EMF stop threshold.
       Reserve a full modeled current drop, rather than the stop's half drop. */
    const float speed_cap=fmaxf(0.0f,(s->battery*DEMO_CONFIG.max_duty-
        DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A)*
        DEMO_CONFIG.radius_m/DEMO_CONFIG.ke_V_s_rad);
    if(s->dual_feedback){
        RoverCommand next=s->virtual_cmd;
        /* Encoder heading is feedback, not the commanded wheel trajectory.
           Evaluate the same time-warped heading reference used by yaw_step. */
        double heading_ref=s->heading_target,yaw_ref=0;
        if(s->yaw_enabled){
            RoverTrajectoryReference yr;
            if(!rover_trajectory_evaluate(s->heading_origin,s->heading_target,s->heading_duration,0,s->heading_phase,&yr))return ROVER_BAD_SAMPLE;
            heading_ref=yr.position;
            yaw_ref=yr.velocity;
        }
        for(unsigned j=0;j<2;j++){
            float sign=j?1.0f:-1.0f;
            float p=virtual_x->p+sign*(float)heading_ref*.4064f/2;
            float v=virtual_x->v+sign*(float)yaw_ref*.4064f/2;
            float ep=p-(s->odometry.wheel[j].position_m-s->side_origin[j]);
            float target=fmaxf(-speed_cap,fminf(speed_cap,v+correction+fmaxf(-.15f,fminf(.15f,2.0f*ep))));
            float ev=target-s->odometry.velocity[j];
            float motor_ev=target-s->odometry.wheel[j].velocity_m_s;
            s->side_error_s[j]=(fabsf(ep)>.25f||fabsf(ev)>.50f)?s->side_error_s[j]+dt:0;
            if(s->side_error_s[j]>.25f){s->fault=26;return ROVER_BAD_SAMPLE;}
            float integral=fmaxf(-.5f,fminf(.5f,s->side_integral[j]+dt*(.3f*ev-.5f*s->side_integral[j])));
            float emf=DEMO_CONFIG.ke_V_s_rad*s->odometry.wheel[j].velocity_m_s/DEMO_CONFIG.radius_m;
            /* Continuous-rating baseline pending validated transient thermal model. */
            float bound=DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A*.95f;
            float lo=fmaxf(-DEMO_CONFIG.max_duty,(emf-bound)/s->battery);
            float hi=fminf(DEMO_CONFIG.max_duty,(emf+bound)/s->battery);
            if(lo>hi){s->fault=27;return ROVER_BAD_SAMPLE;}
            /* Provisional unloaded motor time constant, matched to host surrogate. */
            float acceleration_ff=DEMO_CONFIG.ke_V_s_rad*.08f*ff_accel/DEMO_CONFIG.radius_m;
            float request=((DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)*target/DEMO_CONFIG.radius_m+acceleration_ff+2.0f*motor_ev+integral+0.5f*unloaded_friction_voltage(j,target,s->odometry.wheel[j].velocity_m_s))/s->battery;
            s->requested_duty[j]=request;
            /* Faster tracking slew, still bounded by measured-speed current envelope.
               Separate from the controlled-stop slew. */
            const float tracking_slew=6.0f*dt;
            float duty=fmaxf(lo,fminf(hi,fmaxf(s->cmd.duty[j]-tracking_slew,fminf(s->cmd.duty[j]+tracking_slew,request))));
            if(fabsf(duty-request)<1e-6f||(duty<request&&ev<0)||(duty>request&&ev>0))s->side_integral[j]=integral;
            next.duty[j]=duty;next.voltage_V[j]=duty*s->battery;
            next.current_A[j]=(next.voltage_V[j]-emf)/DEMO_CONFIG.resistance_ohm;
            if(j==0){s->tracking_pos_error_m=ep;s->tracking_speed_error_m_s=ev;s->tracking_target_m_s=target;}
        }
        s->cmd=next;s->applied=next.duty[0];return ROVER_OK;
    }
    const float physical_p=s->enc.position_m-s->reference;
    const float physical_v=s->velocity;
    const float pos_error=virtual_x->p-physical_p;
    const float target=fmaxf(-speed_cap,fminf(speed_cap,virtual_x->v+correction+fmaxf(-0.15f,fminf(0.15f,2.0f*pos_error))));
    const float speed_error=target-physical_v;
    s->tracking_pos_error_m=pos_error;
    s->tracking_speed_error_m_s=speed_error;
    s->tracking_target_m_s=target;
    /* Persistently losing track disarms; a brief target transition is allowed. */
    s->tracking_error_s=(fabsf(pos_error)>0.25f || fabsf(speed_error)>0.50f)
        ?s->tracking_error_s+dt:0.0f;
    if(s->tracking_error_s>0.25f){s->fault=26;return ROVER_BAD_SAMPLE;}
    /* Bounded leaky voltage PI: avoid persistent friction windup; existing
       anti-windup and current envelope remain authoritative. */
    float integral=fmaxf(-.5f,fminf(.5f,s->tracking_integral+dt*(.3f*speed_error-.5f*s->tracking_integral)));
    float v_request=(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)*target/DEMO_CONFIG.radius_m
                   +DEMO_CONFIG.ke_V_s_rad*.08f*ff_accel/DEMO_CONFIG.radius_m
                   +2.0f*(target-s->enc.velocity_m_s)+integral+0.5f*unloaded_friction_voltage(0,target,s->enc.velocity_m_s);
    const float measured_w=s->enc.velocity_m_s/DEMO_CONFIG.radius_m;
    const float emf=DEMO_CONFIG.ke_V_s_rad*measured_w;
    const float current_V=DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A*.95f;
    /* Physical output constrained by predicted command current at measured speed.
       Braking transients and true winding current are NOT guaranteed limited. */
    /* No arbitrary 20% duty cap: constrain PWM by modeled winding current,
       measured encoder back EMF, and the configured physical duty ceiling.
       This is NOT measured current protection. */
    float low=fmaxf(-DEMO_CONFIG.max_duty,(emf-current_V)/s->battery);
    float high=fminf(DEMO_CONFIG.max_duty,(emf+current_V)/s->battery);
    if(low>high){s->fault=27;return ROVER_BAD_SAMPLE;}
    s->requested_duty[0]=v_request/s->battery;
    float desired=fmaxf(low,fminf(high,v_request/s->battery));
    float slew=6.0f*dt;
    float applied=fmaxf(s->applied-slew,fminf(s->applied+slew,desired));
    /* Slew-constrained PWM must also satisfy the modeled-current envelope. */
    applied=fmaxf(low,fminf(high,applied));
    if(fabsf(applied-v_request/s->battery)<1e-6f || (applied>v_request/s->battery && speed_error>0) ||
       (applied<v_request/s->battery && speed_error<0))
        s->tracking_integral=integral;
    s->cmd=s->virtual_cmd;
    s->cmd.duty[0]=applied;
    s->cmd.voltage_V[0]=applied*s->battery;
    s->cmd.current_A[0]=(applied*s->battery-emf)/DEMO_CONFIG.resistance_ohm;
    s->applied=applied;
    return ROVER_OK;
}
/* Nominal 10-ms step: update real encoder travel, check for stale or
 * invalid commands, run the shared LQR core if armed, and report telemetry.
 * 'requested' force and current are modeled, not directly measured.
 */
void demo_core_tick(DemoCore *s,uint32_t count,uint32_t now,DemoFrame *out) {
    uint32_t elapsed=now-s->tick;s->tick=now;s->seq++;
    float dt=(float)elapsed*.001f;
    if(elapsed<8||elapsed>12)demo_core_stop(s,2);
    if(!rover_encoder_update(&s->enc,count,dt,&DEMO_CONFIG)) {
        demo_core_stop(s,3);
        /* Discard invalid delta without inventing travel; allow later recovery. */
        s->enc.previous=count;s->enc.velocity_m_s=0;
    }
    /* 30 ms velocity low-pass; position always uses accumulated raw counts. */
    float alpha=dt/(.03f+dt);s->velocity+=alpha*(s->enc.velocity_m_s-s->velocity);
    if(s->dual_feedback)s->velocity=s->odometry.speed;
    if(s->mode && now-s->echo_ms>DEMO_TIMEOUT_MS)demo_core_stop(s,1);
    if(s->mode==1 || s->mode==3 || s->mode==4 || s->mode==7) {
        float measured_w[2]={(s->dual_feedback?s->odometry.velocity[0]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m,(s->dual_feedback?s->odometry.velocity[1]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m};
        /* Emulation can operate with reduced motoring headroom; retain the
         * conservative stop threshold for other modes. In mode 7 stop before
         * back EMF reaches the available rail, preserving braking authority. */
        bool headroom_stop=rover_needs_early_stop(&DEMO_CONFIG,measured_w,s->battery);
        if(s->mode==7){
            float rail=s->battery*DEMO_CONFIG.max_duty;
            float reserve=.5f*DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A;
            headroom_stop=!isfinite(rail)||rail<=reserve;
            for(unsigned j=0;j<2;j++)if(!isfinite(measured_w[j])||fabsf(DEMO_CONFIG.ke_V_s_rad*measured_w[j])>=rail-reserve)headroom_stop=true;
        }
        if(headroom_stop) {
            s->fault=24;
            s->stopping_source=s->mode;s->mode=5;s->auto_stopping=true;
            memset(&s->normal_stop,0,sizeof(s->normal_stop));s->disturbance=0;
        }
    }
    if(s->mode==5) {
        /* Physical slowing continues independently of failed visualization. */
        s->virtual_applied=0;slowdown_output(s,dt);
    } else if(s->mode==2) {
        if(now-s->jog_start>=s->jog_duration_ms)demo_core_stop(s,0);
        else if(fabsf(s->jog)>.100001f || s->jog_duration_ms>1000){
            float speed=s->odometry.wheel[s->jog_side].velocity_m_s;
            float desired=s->jog;
            unsigned age=now-s->jog_start;
            if(s->jog_profile==1 && age<1000)desired=copysignf(.10f,s->jog);
            if(s->jog_profile==2 && age>=1000)desired=copysignf(.10f,s->jog);
            /* Bound transition rate; zero PWM at expiry remains braking. */
            desired=fmaxf(s->applied-.02f,fminf(s->applied+.02f,desired));
            float emf=DEMO_CONFIG.ke_V_s_rad*speed/DEMO_CONFIG.radius_m;
            float cap=DEMO_JOG_CURRENT_LIMIT_A*DEMO_CONFIG.resistance_ohm;
            if(!s->dual_feedback || !isfinite(emf) || fabsf(emf)>cap ||
               fabsf(desired*s->battery-emf)>cap)demo_core_stop(s,27);
            else s->applied=desired;
        }else s->applied=s->jog;
    } else if(s->mode==3 || s->mode==4 || s->mode==7) {
        /* Mode 7 keeps a loaded reference trajectory separate from the
         * encoder-driven observed pendulum. Never report the reference
         * trajectory as actual hardware motion. */
        bool ideal=s->mode==3;
        if(s->mode==7 && s->dual_feedback){s->heading=s->odometry.heading-s->encoder_heading_origin;s->yaw_rate=s->odometry.yaw_rate;}
        if(ideal && s->yaw_enabled){
            double next[2];
            if(!demo_dynamics_yaw(ideal?&s->dynamics:&s->target_dynamics,s->virtual_duty,s->battery,s->yaw_rate,dt,next)) {demo_core_stop(s,4);goto report;}
            s->yaw_rate=next[0];s->heading+=next[1];
        }
        /* Never substitute ideal pitch for encoder-driven pitch, including turns. */
        bool ok=(s->mode==5) ? true : demo_dynamics_step_dual(&s->dynamics,ideal,s->dual_feedback?s->odometry.position-s->forward_origin:s->enc.position_m-s->reference,
            s->velocity,ideal?s->virtual_applied:s->applied,s->battery,s->disturbance,dt,s->yaw_enabled?s->virtual_duty:NULL,s->yaw_rate);
        if(s->mode==5) {
            /* Reference failed; stopping already initiated above. */
        } else if(!ok || (isfinite(s->dynamics.x[2]) &&
                    fabsf(s->dynamics.x[2])>=DEMO_MODE_C_VIRTUAL_TILT_CUTOFF_RAD)) {
            if(isfinite(s->dynamics.x[2]) &&
               (fabsf(s->dynamics.x[2])>=ROVER_BALANCE_FAILED_RAD ||
                (ok && fabsf(s->dynamics.x[2])>=DEMO_MODE_C_VIRTUAL_TILT_CUTOFF_RAD))) {
                begin_failed_balance(s);slowdown_output(s,dt);
            } else demo_core_stop(s,DEMO_CONFIG.max_angle_rad>0 && isfinite(s->dynamics.x[2]) && fabsf(s->dynamics.x[2])>=DEMO_CONFIG.max_angle_rad?14:12);
        } else {
            RoverState x={s->dynamics.x[0],s->dynamics.x[1],s->dynamics.x[2],s->dynamics.x[3]};
            RoverState ref={0};
            RoverState trajectory_state=x;
            /* Course progression uses observed state, not ideal motion. */
            if(!course_step(s,&trajectory_state,dt)||!trajectory_step(s,&trajectory_state,dt,&ref))demo_core_stop(s,4);
            else {
            if(!s->disable_balance_assist)demo_mode_c_reference(s,&ref,&x,dt);
            float physical_w[2]={(s->dual_feedback?s->odometry.velocity[0]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m,(s->dual_feedback?s->odometry.velocity[1]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m};
            RoverStatus status;
            if(ideal || s->mode==7) {
                RoverState target_x=x;
                if(s->mode==7) {
                    target_x=(RoverState){s->target_dynamics.x[0],s->target_dynamics.x[1],
                        s->target_dynamics.x[2],s->target_dynamics.x[3]};
                }
                float virtual_w[2]={(float)(target_x.v-s->yaw_rate*.4064/2)/DEMO_CONFIG.radius_m,(float)(target_x.v+s->yaw_rate*.4064/2)/DEMO_CONFIG.radius_m};
                /* Loaded force allocation uses observed pitch and encoder wheel speed. The ideal plant remains a motion reference. */
                status=rover_step(&DEMO_CONFIG,&x,&ref,s->mode==7?physical_w:virtual_w,s->battery,dt,&s->virtual_cmd);
                if(status==ROVER_OK && (ideal||s->mode==7))status=yaw_step(s,&x,dt);
                if(status==ROVER_OK) {
                    for(unsigned j=0;j<2;j++)s->virtual_duty[j]=s->virtual_cmd.duty[j];
                    s->virtual_applied=s->virtual_cmd.duty[0];
                    if(s->mode==7){
                        /* Receding one-step loaded prediction, anchored to observed state.
                           Preserve elapsed experiment time for nominal reference telemetry. */
                        s->target_dynamics=s->dynamics;
                        if(!demo_dynamics_step_dual(&s->target_dynamics,true,0,0,
                            s->virtual_applied,s->battery,s->disturbance,dt,s->virtual_duty,s->yaw_rate)){
                            begin_failed_balance(s);slowdown_output(s,dt);goto report;
                        }
                        target_x=(RoverState){s->target_dynamics.x[0],s->target_dynamics.x[1],
                            s->target_dynamics.x[2],s->target_dynamics.x[3]};
                        status=emulation_output(s,&target_x,dt);
                    }
                    else status=rover_force_to_pwm(&DEMO_CONFIG,s->virtual_cmd.limited_force_N,physical_w,s->battery,&s->cmd);
                }
            } else status=rover_step(&DEMO_CONFIG,&x,&ref,physical_w,s->battery,dt,&s->cmd);
            if(status!=ROVER_OK){
                if(s->fault==26){begin_failed_balance(s);s->fault=26;slowdown_output(s,dt);}
                else demo_core_stop(s,s->fault==27?s->fault:10+(unsigned)status);
            }
            else s->applied=s->cmd.duty[0];
            }
        }
    } else if(s->mode==1 && fabsf(s->theta)>=ROVER_BALANCE_FAILED_RAD) {
        begin_failed_balance(s);slowdown_output(s,dt);
    } else if(s->mode==1) {
        RoverState x={s->enc.position_m,s->velocity,s->theta,s->omega};
        RoverState ref={s->reference,0,0,0};
        float w[2]={(s->dual_feedback?s->odometry.velocity[0]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m,(s->dual_feedback?s->odometry.velocity[1]:s->enc.velocity_m_s)/DEMO_CONFIG.radius_m};
        RoverStatus status=rover_step(&DEMO_CONFIG,&x,&ref,w,s->battery,dt,&s->cmd);
        if(status!=ROVER_OK)demo_core_stop(s,10+(unsigned)status);
        else s->applied=s->cmd.duty[0];
    }
report:
    if(s->balance_failed && s->stopping_source>=3 && elapsed>=8 && elapsed<=12){
        bool ideal_failure=s->stopping_source==3;
        demo_dynamics_fall(&s->dynamics,
            ideal_failure?s->dynamics.x[0]:(s->dual_feedback?s->odometry.position-s->forward_origin:s->enc.position_m-s->reference),
            ideal_failure?0.0f:s->velocity,dt);
    }
    /* Diagnostic 10-second I-squared average; not a calibrated thermal model.
       Include estimated zero-PWM braking when stopped, rather than assuming zero current. */
    if(dt>0 && dt<=.02f){
        for(unsigned j=0;j<2;j++){
            float speed=s->dual_feedback?s->odometry.wheel[j].velocity_m_s:s->enc.velocity_m_s;
            float duty=(s->mode==7 || s->mode==5)?s->cmd.duty[j]:0.0f;
            if(s->mode==2 && j==s->jog_side)duty=s->applied;
            float amps=(duty*s->battery-DEMO_CONFIG.ke_V_s_rad*speed/DEMO_CONFIG.radius_m)/DEMO_CONFIG.resistance_ohm;
            if(isfinite(amps))s->modeled_current_sq[j]+=dt/(10.0f+dt)*(amps*amps-s->modeled_current_sq[j]);
        }
    }
    if(s->fault && !s->first_fault)s->first_fault=s->fault;
    memset(out,0,sizeof(*out));out->type=2;out->seq=s->seq;out->ms=now;out->count=count;
    out->flags=(s->mode?1u:0u)|(DEMO_MOTOR_ALLOWED?2u:0u)|(s->cmd.saturated?4u:0u)|(s->mode==2?8u:0u)|(s->auto_stopping?16u:0u)|(s->balance_failed?32u:0u)|((s->mode==3||s->mode==4||s->mode==7) && fabsf(s->balance_assist_force_N)>0.05f?64u:0u)|(s->fault<<8);
    float values[10]={s->enc.position_m,s->velocity,s->cmd.requested_force_N,s->cmd.limited_force_N,s->applied,s->cmd.current_A[0],s->battery,DEMO_CONFIG.counts_per_rev,DEMO_CONFIG.radius_m,dt};
    memcpy(out->v,values,sizeof(values));
}
/* Separate type-5 frame preserves existing state packet and protocol size. */
void demo_core_trajectory(const DemoCore *s,DemoFrame *out) {
    memset(out,0,sizeof(*out));out->type=5;out->seq=s->seq;out->ms=s->tick;
    out->flags=s->trajectory_mode;
    const bool course=s->course.stage!=0;
    const bool moving=s->trajectory_mode!=0;
    /* Report the same cumulative reference used by the controller.
       During turns and final hold the longitudinal reference is stationary. */
    out->count=s->course.stage;
    out->v[0]=(course?s->course_origin:0)+(moving?s->trajectory_ref_p:0);
    out->v[1]=moving?s->trajectory_ref_v:0;
    out->v[2]=moving?s->trajectory_ref_accel:0;
    RoverTrajectoryReference nominal;
    if(course && moving && rover_trajectory_evaluate(0,s->trajectory_distance_m,s->trajectory_duration_s,0,s->course.elapsed,&nominal)){
        out->v[3]=s->course_origin+(float)nominal.position;
        out->v[4]=(float)nominal.velocity;
        out->v[5]=(float)nominal.acceleration;
    }else{
        out->v[3]=(course?s->course_origin:0)+(moving?s->trajectory_nominal_p:0);
        out->v[4]=moving?s->trajectory_nominal_v:0;
        out->v[5]=moving?s->trajectory_nominal_accel:0;
    }
    out->v[6]=s->trajectory_phase_s;
    out->v[7]=s->trajectory_rate;
    out->v[8]=s->trajectory_distance_m;
    out->v[9]=s->trajectory_duration_s;
}
/* Type 6: explicit modeled currents. No physical current sensor is present.
   v0 = physical-output current estimate, v1 = virtual loaded current
   estimate (Mode 7 only), v2 = configured modeled current envelope.
   These estimates must never be presented as measured winding current. */
void demo_core_electrical(const DemoCore *s,DemoFrame *out) {
    memset(out,0,sizeof(*out));out->type=6;out->seq=s->seq;out->ms=s->tick;
    out->flags=s->mode;
    out->v[0]=s->cmd.current_A[0];
    out->v[1]=s->mode==7?s->virtual_cmd.current_A[0]:0.0f;
    out->v[2]=DEMO_CONFIG.model_current_limit_A;
    out->v[3]=s->cmd.duty[0];
    out->v[4]=s->mode==7?s->virtual_cmd.duty[0]:0.0f;
    out->v[5]=s->cmd.saturated?1.0f:0.0f;
}
void demo_core_config(DemoFrame *out) {
    memset(out,0,sizeof(*out));out->type=3;
    out->flags=1u; /* capability: board state and selectable feedback */
#if DEMO_MOTOR_ALLOWED && !(defined(DEMO_SCOPE_TEST) && DEMO_SCOPE_TEST)
    out->flags|=30u; /* controller modes enabled in this build */
    out->flags|=32u; /* new Mode C speed bias built into STM32 virtual demo */
    out->flags|=64u; /* unloaded motor rover-motion emulation */
    out->flags|=256u; /* course telemetry */
    out->flags|=8192u; /* extended slalom stages and trajectory mode 4 */
    out->flags|=256u;
    out->flags|=128u; /* onboard quintic trajectory selector */
    out->flags|=512u|1024u|2048u; /* selectable channel and duration */
#endif
    #if defined(DEMO_SCOPE_TEST) && DEMO_SCOPE_TEST && DEMO_SCOPE_SIDE == 2
    out->flags|=512u; /* selectable commissioning channel */
#endif
    /* Type 3 count carries jog duty in basis points; type 2 remains encoder count. */
    out->count=DEMO_JOG_BASIS_POINTS;
    for(unsigned i=0;i<4;i++)out->v[i]=DEMO_CONFIG.K[i];
    out->v[4]=DEMO_CONFIG.max_duty;out->v[5]=DEMO_CONFIG.max_force_N;
    out->v[6]=DEMO_CONFIG.max_angle_rad;out->v[7]=DEMO_CONFIG.sample_s;
    out->v[8]=DEMO_CONFIG.model_current_limit_A;out->v[9]=(float)(DEMO_CONFIG.motors[0]+DEMO_CONFIG.motors[1]);
}

void demo_core_state(const DemoCore *s,DemoFrame *out) {
    memset(out,0,sizeof(*out));out->type=4;out->seq=s->seq;out->ms=s->tick;
    out->flags=s->mode;out->count=s->enc.previous;
    out->v[0]=s->dynamics.x[2];out->v[1]=s->dynamics.x[3];
    out->v[2]=s->dynamics.acceleration;out->v[3]=s->dynamics.x[0];out->v[4]=s->dynamics.x[1];
    float speed=s->enc.velocity_m_s;
    out->v[5]=s->cmd.current_A[0]*DEMO_CONFIG.kt_Nm_A-DEMO_CONFIG.viscous_Nm_s_rad*speed/DEMO_CONFIG.radius_m;
    out->v[6]=s->cmd.duty[0];out->v[7]=s->cmd.feasible_min_N;out->v[8]=s->cmd.feasible_max_N;
    out->v[9]=s->dynamics.time;
    if(s->mode==7) {
        /* In emulation only, replace force-range diagnostics with tracking values. */
        out->v[7]=s->tracking_target_m_s;
        out->v[8]=s->tracking_speed_error_m_s;
    }
}

void demo_core_course(const DemoCore *s,DemoFrame *out){
    memset(out,0,sizeof(*out));out->type=7;out->seq=s->seq;out->ms=s->tick;
    /* Signed virtual forward velocity in micrometres/s, carried in count. */
    out->count=(uint32_t)(int32_t)(1e6f*(s->mode==7?s->target_dynamics.x[1]:s->dynamics.x[1]));
    out->flags=(s->course.stage&15u)|(s->course.stage<<16)|(s->dual_feedback?16u:0u)|(s->yaw_limited?32u:0u);
    out->v[0]=(float)s->heading;out->v[1]=(float)s->heading_target;out->v[2]=(float)s->yaw_rate;
    out->v[3]=s->odometry.heading-s->encoder_heading_origin;
    out->v[4]=s->cmd.duty[0];out->v[5]=s->cmd.duty[1];
    out->v[6]=s->cmd.current_A[0];out->v[7]=s->cmd.current_A[1];
    out->v[8]=s->odometry.velocity[0];out->v[9]=s->odometry.velocity[1];
}
