#include "demo_core.h"
#include "demo_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static DemoFrame reply(const DemoFrame *t,unsigned mode) {
    DemoFrame c={0};c.type=1;c.seq=t->seq;c.ms=t->ms;c.flags=mode;
    c.v[0]=.01f;c.v[2]=11.1f;c.v[4]=DEMO_JOG_DUTY;return c;
}
/* Byte-stream parser mirrors board sliding-window resynchronization. */
static void feed(DemoCore *s,uint8_t *window,unsigned *used,const uint8_t *bytes,unsigned n,unsigned now){
 for(unsigned i=0;i<n;i++){
  window[(*used)++]=bytes[i];
  if(*used==64){DemoFrame f;if(demo_decode(window,&f)){demo_core_receive(s,&f,now);*used=0;}else{memmove(window,window+1,63);*used=63;}}
 }
}
static void serial_regression(void){
 DemoCore s;DemoFrame t,c;uint8_t bytes[64],window[64],noise[3]={0xff,0x12,0x52};unsigned used=0;
 assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
 c=reply(&t,0);demo_encode(&c,bytes);feed(&s,window,&used,noise,3,10);
 feed(&s,window,&used,bytes,17,10);feed(&s,window,&used,bytes+17,47,10);assert(s.stop_seen);
 demo_core_tick(&s,0,20,&t);c=reply(&t,1);demo_encode(&c,bytes);
 bytes[25]^=1;feed(&s,window,&used,bytes,64,20);assert(s.mode==0);
 bytes[25]^=1;feed(&s,window,&used,bytes,64,20);
#if DEMO_MOTOR_ALLOWED
 assert(s.mode==1);
 for(unsigned ms=30;ms<=100;ms+=10){feed(&s,window,&used,bytes,64,ms);demo_core_tick(&s,0,ms,&t);}
 assert(s.mode==0 && s.fault==1 && s.applied==0);
#else
 assert(s.mode==0 && s.applied==0);
#endif
 c=reply(&t,0);demo_encode(&c,bytes);feed(&s,window,&used,bytes,64,100);assert(s.stop_seen && s.mode==0);
 puts("Serial fragmentation, noise, CRC rejection, replay timeout and STOP passed");
}
int main(void) {
    serial_regression();
    DemoCore s;DemoFrame t,c,d;uint8_t bytes[64];
    assert(demo_crc((const uint8_t*)"123456789",9)==0x29b1);
    assert(demo_core_init(&s,UINT32_MAX-1,0));
    demo_core_tick(&s,1,10,&t); /* Three forward edges across wrap, not a huge jump. */
    assert(fabsf(t.v[0]-3*6.28318530718f*.0485f/1920)<1e-8f);
    demo_encode(&t,bytes);assert(demo_decode(bytes,&d));assert(d.count==1);
    assert(d.v[0]==t.v[0]);bytes[25]^=1;assert(!demo_decode(bytes,&d));
    demo_core_config(&t);demo_encode(&t,bytes);
    FILE *golden=fopen("golden.bin","wb");assert(golden);assert(fwrite(bytes,1,64,golden)==64);fclose(golden);
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,10,&t);
    c=reply(&t,1);demo_core_receive(&s,&c,10);
#if DEMO_MOTOR_ALLOWED
    assert(s.mode==0); /* A STOP handshake must precede any first arm. */
#else
    assert(s.mode==0&&s.fault==7);
#endif
    c.flags=0;demo_core_receive(&s,&c,10);
    demo_core_tick(&s,0,20,&t);c=reply(&t,1);demo_core_receive(&s,&c,20);
    demo_core_tick(&s,0,30,&t);
#if DEMO_MOTOR_ALLOWED
    assert(s.mode==1&&s.applied>0&&s.applied<=.25f);
    /* Replaying a packet cannot keep the motor alive. */
    for(unsigned ms=40;ms<=90;ms+=10){demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);}
    assert(s.mode==0&&s.applied==0&&s.fault==1);
    c=reply(&t,1);demo_core_receive(&s,&c,90);assert(s.mode==0);
    c.flags=0;demo_core_receive(&s,&c,90);
    demo_core_tick(&s,0,100,&t);c=reply(&t,1);demo_core_receive(&s,&c,100);assert(s.mode==1);
    demo_core_tick(&s,0,110,&t);c=reply(&t,1);c.v[0]=NAN;demo_core_receive(&s,&c,110);
    assert(!s.mode&&s.fault==4&&s.applied==0);
    /* Fresh jog commands cannot extend the 200 ms pulse indefinitely. */
    c.flags=0;demo_core_receive(&s,&c,110);
    for(unsigned ms=120;ms<=340;ms+=10){demo_core_tick(&s,0,ms,&t);c=reply(&t,2);demo_core_receive(&s,&c,ms);}
    assert(!s.mode&&s.applied==0);
#else
    assert(!s.mode&&s.applied==0&&s.fault==7);
#endif
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,100000,10,&t);
    assert(s.fault==3&&s.applied==0&&s.enc.position_m==0);
    assert(demo_core_init(&s,0,0));demo_core_tick(&s,0,30,&t);assert(s.fault==2);
    puts("C protocol, wrap, interlocks, freshness, pulse duration and fault tests passed");
}
