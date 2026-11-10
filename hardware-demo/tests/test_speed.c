#include "demo_core.h"
#include <assert.h>
#include <stdio.h>
static DemoFrame reply(DemoFrame *t,unsigned mode,float rpm) {
 DemoFrame c={0};c.type=1;c.seq=t->seq;c.ms=t->ms;c.flags=mode;c.v[2]=12;c.v[3]=rpm;return c;
}
static void arm(DemoCore *s,DemoFrame *t,float rpm) {
 assert(demo_core_init(s,0,0));demo_core_tick(s,0,10,t);
 DemoFrame c=reply(t,0,0);demo_core_receive(s,&c,10);
 demo_core_tick(s,0,20,t);c=reply(t,6,rpm);demo_core_receive(s,&c,20);
}
int main(void) {
 DemoCore s;DemoFrame t,c,cfg;demo_core_config(&cfg);assert(cfg.flags==128&&cfg.count==0);
 for(unsigned mode=1;mode<=5;mode++) {arm(&s,&t,20);c=reply(&t,mode,0);demo_core_receive(&s,&c,20);assert(s.mode==0&&s.applied==0&&s.fault==7);}
 for(int bad=0;bad<3;bad++){arm(&s,&t,20);demo_core_tick(&s,0,30,&t);c=reply(&t,6,bad==0?-1:bad==1?61:NAN);demo_core_receive(&s,&c,30);assert(s.mode==0&&s.fault==4);}
 arm(&s,&t,30);for(unsigned ms=30;ms<=90;ms+=10)demo_core_tick(&s,0,ms,&t);assert(s.mode==0&&s.fault==1);
 arm(&s,&t,30);for(unsigned ms=30;ms<3000&&s.mode;ms+=10){c=reply(&t,6,30);demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);}assert(s.mode==0&&s.fault==19);
 arm(&s,&t,20);demo_core_tick(&s,40,30,&t);assert(s.mode==0&&s.fault==17);
 arm(&s,&t,20);for(unsigned ms=30;ms<=210&&s.mode;ms+=10){c=reply(&t,6,20);demo_core_receive(&s,&c,ms);demo_core_tick(&s,(uint32_t)(-(int)(ms-20)),ms,&t);}assert(s.mode==0&&s.fault==18);
 /* Closed-loop synthetic motor sweep: quantized encoder, different gain/time constants.
    This validates the algorithm only, not the physical motor or current. */
 for(int variant=0;variant<3;variant++) {
  arm(&s,&t,30);double rpm=0,counts=0;float previous=0;bool ran=false;
  double gain=250+100*variant,tau=.04+.06*variant;
  for(unsigned ms=30;ms<=15100;ms+=10){
   c=reply(&t,6,ms<6000?30:ms<10000?50:0);demo_core_receive(&s,&c,ms);
   rpm+=(gain*s.applied-rpm)*(.01/(tau+.01));counts+=rpm*1920/60*.01;
   demo_core_tick(&s,(uint32_t)llround(counts),ms,&t);
   assert(s.applied>=0&&s.applied<=.250001f);assert(s.fault==0);
   if(s.mode){ran=true;assert(fabsf(s.applied-previous)<=.002501f);}
   if(ms==5500)assert(fabs(rpm-30)<4);
   if(ms==9500)assert(fabs(rpm-50)<4);
   if(ms==14000)assert(rpm<2);
   previous=s.applied;
  }
  assert(ran&&s.mode==0&&s.applied==0);
  c=reply(&t,6,30);demo_core_receive(&s,&c,15100);assert(s.mode==0);
 }
 arm(&s,&t,20);demo_core_tick(&s,0,30,&t);c=reply(&t,0,0);demo_core_receive(&s,&c,30);assert(s.mode==0&&s.applied==0&&s.speed_integral==0);
 puts("Speed: profile isolation, limits, timeout, stalled/reversed encoder, overspeed, ramp, tracking sweep, zero target and STOP passed");
}
