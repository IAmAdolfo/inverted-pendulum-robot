#include "demo_core.h"
#include "demo_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static DemoFrame command(const DemoFrame *t,unsigned mode,float duty) {
    DemoFrame c={0};c.type=1;c.seq=t->seq;c.ms=t->ms;c.flags=mode;
    c.v[2]=12;c.v[4]=duty;return c;
}
int main(void) {
    DemoCore s;DemoFrame t,c;
    demo_core_config(&t);assert(t.count==1000);assert(t.flags==1);
    for(int sign=-1;sign<=1;sign+=2) {
        assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);
        c=command(&t,2,sign*.10f);demo_core_receive(&s,&c,20);
        demo_core_tick(&s,0,30,&t);assert(fabsf(s.applied-sign*.10f)<1e-6f);
        for(unsigned ms=40;ms<=230;ms+=10) {
            c=command(&t,2,sign*.10f);demo_core_receive(&s,&c,ms);
            demo_core_tick(&s,0,ms,&t);
        }
        assert(s.mode==0 && s.applied==0);
        c=command(&t,0,0);demo_core_receive(&s,&c,230);
        demo_core_tick(&s,0,240,&t);
        c=command(&t,2,sign*.11f);demo_core_receive(&s,&c,240);
        assert(s.mode==0 && s.fault==4);
        c=command(&t,0,0);demo_core_receive(&s,&c,240);
        demo_core_tick(&s,0,250,&t);
        c=command(&t,1,0);demo_core_receive(&s,&c,250);
        assert(s.mode==0 && s.applied==0 && s.fault==7);
    }
    /* Every balancing/slowdown mode must be rejected, with fresh valid packets. */
    for(unsigned mode=1;mode<=5;mode++) {
        if(mode==2)continue;
        assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
        c=command(&t,0,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);c=command(&t,mode,0);demo_core_receive(&s,&c,20);
        assert(s.mode==0 && s.applied==0 && s.fault==7);
    }
    /* Loss of heartbeat ends a pulse before its 200 ms duration. */
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
    c=command(&t,0,0);demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);c=command(&t,2,.1f);demo_core_receive(&s,&c,20);
    for(unsigned ms=30;ms<=90;ms+=10)demo_core_tick(&s,0,ms,&t);
    assert(s.mode==0 && s.applied==0 && s.fault==1);
    puts("Scope: +/-10% accepted, 200 ms cutoff, 11% and controller Run rejected");
}
