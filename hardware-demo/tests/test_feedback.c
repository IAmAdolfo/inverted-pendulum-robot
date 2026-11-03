#include "demo_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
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
int main(void) {
    DemoCore s;DemoFrame t,c,state,cfg;
    demo_core_config(&cfg);assert((cfg.flags&3)==3);
    assert(DEMO_CONFIG.max_force_N==0);
    RoverCommand out;float wheels[2]={0,0};
    assert(rover_force_to_pwm(&DEMO_CONFIG,1000,wheels,12,&out)==ROVER_OK);
    assert(out.limited_force_N>10 && out.limited_force_N<=30);
    assert(fabsf(out.duty[0])<=DEMO_CONFIG.max_duty);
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
    arm(&s,&t,4);s.dynamics.x[2]=DEMO_CONFIG.max_angle_rad;
    c=command(&t,4,0);demo_core_receive(&s,&c,30);demo_core_tick(&s,0,30,&t);
    assert(s.mode==0 && s.applied==0 && s.fault==14);
    puts("Derived force, board ideal recovery, encoder authority, mode/timeout/invalid/tilt stops passed");
}
