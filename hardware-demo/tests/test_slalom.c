/* Virtual course and synthetic encoder feedback only; never board validation. */
#include "demo_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static DemoFrame command(const DemoFrame *t,unsigned mode){
    DemoFrame c={0};c.type=1;c.seq=t->seq;c.ms=t->ms;c.flags=mode;
    c.v[2]=12;c.v[6]=4;c.v[7]=5;c.v[8]=8;return c;
}
int main(void){
    for(unsigned mode=3;mode<=7;mode+=4){
        DemoCore s;DemoFrame t,c;RoverOdometry od={0};
        assert(demo_core_init(&s,0,0));
        if(mode==7)assert(demo_core_dual_feedback(&s,&od));
        demo_core_tick(&s,0,10,&t);c=command(&t,0);demo_core_receive(&s,&c,10);
        demo_core_tick(&s,0,20,&t);c=command(&t,mode);demo_core_receive(&s,&c,20);
        assert(s.mode==mode && s.course.stage==1);
        unsigned previous=1,hold_start=0;double x=0,y=0;
        char name[40];snprintf(name,sizeof name,"slalom_mode_%u.csv",mode);
        FILE *trace=fopen(name,"w");assert(trace);fprintf(trace,"time,stage,x,y,heading\n");
        for(unsigned ms=30;ms<=1500020 && s.course.stage!=22;ms+=10){
            double p0=mode==7?s.target_dynamics.x[0]:s.dynamics.x[0],h0=s.heading;
            if(mode==7){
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
            }
            c=command(&t,mode);demo_core_receive(&s,&c,ms);demo_core_tick(&s,0,ms,&t);
            if(s.mode!=mode){printf("Slalom fault mode=%u ms=%u stage=%u fault=%u\n",mode,ms,previous,s.fault);fflush(stdout);}
            assert(s.mode==mode && !s.fault);
            double p=mode==7?s.target_dynamics.x[0]:s.dynamics.x[0];
            x+=(p-p0)*cos((h0+s.heading)/2);y+=(p-p0)*sin((h0+s.heading)/2);
            fprintf(trace,"%.2f,%u,%.9f,%.9f,%.9f\n",ms/1000.,s.course.stage,x,y,s.heading);
            assert(s.course.stage>=previous && s.course.stage<=previous+1);
            if(s.course.stage!=previous){printf("Slalom mode=%u stage=%u t=%.2f x=%.4f y=%.4f\n",mode,s.course.stage,ms/1000.,x,y);fflush(stdout);}
            if(s.course.stage==21 && !hold_start)hold_start=ms;
            previous=s.course.stage;
            for(unsigned j=0;j<2;j++){
                assert(fabs(s.virtual_cmd.current_A[j])<=DEMO_CONFIG.model_current_limit_A+1e-4);
                assert(fabs(s.virtual_cmd.duty[j])<=1.00001);
                assert(fabs(s.cmd.current_A[j])<=DEMO_CONFIG.model_current_limit_A+1e-4);
            }
            DemoFrame course;demo_core_course(&s,&course);assert((course.flags>>16)==s.course.stage);
        }
        fclose(trace);
        assert(s.course.stage==22 && hold_start && s.tick-hold_start>=30000);
        assert(fabs(x+.85)<.05 && fabs(y+5)<.05 && fabs(s.heading+3.141592653589793)<.002);
        /* Completion must retain balancing. Explicit STOP still clears course. */
        c=command(&t,mode);demo_core_receive(&s,&c,s.tick+10);demo_core_tick(&s,0,s.tick+10,&t);
        assert(s.mode==mode && s.course.stage==22);
        c=command(&t,0);demo_core_receive(&s,&c,s.tick);
        assert(!s.mode && !s.course.stage && !s.applied && !s.cmd.duty[0] && !s.cmd.duty[1]);
    }
    puts("Slalom virtual and synthetic-feedback completion, limits, telemetry and STOP passed");
}
