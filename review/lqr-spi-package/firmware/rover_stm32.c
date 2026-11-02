/* Main-loop adapter between HAL peripherals and the hardware-independent controller.
   It reads snapshots, checks timing, computes commands while disarmed, and only
   applies PWM after explicit arming. Faults latch rather than automatically retry. */
#include "rover_stm32.h"
#include <math.h>
#include <string.h>

static bool port_ok(const RoverMotorPort *p) {
    return p && p->timer && p->timer->Instance && p->dir_port && p->dir_pin &&
      (p->forward_sign==1 || p->forward_sign==-1) &&
      (p->channel==TIM_CHANNEL_1 || p->channel==TIM_CHANNEL_2 ||
       p->channel==TIM_CHANNEL_3 || p->channel==TIM_CHANNEL_4);
}
/* Always remove PWM from both channels and clear armed state before
 * initialization changes or after a fault. The LQR math can run while
 * disarmed, but it must not move the motors until explicitly armed.
 */
void rover_app_disarm(RoverApp *a) {
    if(!a) return;
    a->armed=false;
    for(unsigned j=0;j<2;j++) if(port_ok(&a->board.motor[j])) {
        __HAL_TIM_SET_COMPARE(a->board.motor[j].timer,a->board.motor[j].channel,0);
        (void)HAL_TIM_PWM_Stop(a->board.motor[j].timer,a->board.motor[j].channel);
        a->pwm_started[j]=false;
    }
}
void rover_app_fault(RoverApp *a) {
    if(!a) return;
    rover_app_disarm(a); a->fault=true;
}
/* Validate actual timer channels, encoder sources, board callbacks,
 * and sampling period before allowing any control operation.
 * rover_control.c provides the controller math; this file schedules it
 * and translates results into STM32 HAL calls.
 */
bool rover_app_init(RoverApp *a,const RoverConfig *c,const RoverBoard *b) {
    if(!a || !b || !rover_config_valid(c)) return false;
    /* Reinitialization must be preceded by disarm; preserve no armed state. */
    if(a->initialized) rover_app_disarm(a);
    memset(a,0,sizeof(*a)); a->config=*c; a->board=*b;
    rover_app_disarm(a);
    if(!port_ok(&b->motor[0]) || !port_ok(&b->motor[1]) ||
       !b->read_imu || !b->read_battery || !b->stop_requested) return false;
    if(b->motor[0].timer->Instance==b->motor[1].timer->Instance &&
       b->motor[0].channel==b->motor[1].channel) return false;
    if(b->motor[0].dir_port==b->motor[1].dir_port &&
       b->motor[0].dir_pin==b->motor[1].dir_pin) return false;
    float period=c->sample_s*1000;
    a->period_ms=(uint32_t)lroundf(period);
    if(a->period_ms<2 || a->period_ms>100 || fabsf(period-a->period_ms)>0.001f) return false;
    for(unsigned j=0;j<2;j++) {
        TIM_HandleTypeDef *t=b->encoder_timer[j];
        if(!t || !t->Instance) return false;
        for(unsigned k=0;k<2;k++) if(t->Instance==b->motor[k].timer->Instance) return false;
        if(j && t->Instance==b->encoder_timer[0]->Instance) return false;
        if(!rover_encoder_init(&a->encoder[j],__HAL_TIM_GET_COUNTER(t),
                               __HAL_TIM_GET_AUTORELOAD(t),b->encoder_sign[j])) return false;
        if(HAL_TIM_Encoder_Start(t,TIM_CHANNEL_ALL)!=HAL_OK) return false;
        uint32_t arr=__HAL_TIM_GET_AUTORELOAD(b->motor[j].timer);
        /* ARR+1 must fit compare register and be >= 2 for PWM mode 1. */
        if(arr<1 || arr>=65535) return false;
    }
    a->last_ms=HAL_GetTick(); a->initialized=true; return true;
}
bool rover_app_arm(RoverApp *a) {
    if(!a || !a->initialized || a->fault || !a->config.hardware_reviewed ||
       a->good_samples<10 || a->board.stop_requested() ||
       (uint32_t)(HAL_GetTick()-a->last_ms)>a->period_ms) return false;
    /* This does not establish physical readiness; operator must support upright. */
    if(fabsf(a->state.theta)>a->config.max_angle_rad*0.25f || fabsf(a->state.v)>0.05f ||
       fabsf(a->state.omega)>0.1f) return false;
/* Balance about the position at arming, not necessarily the power-on origin. */
    a->reference=(RoverState){a->state.p,0,0,0};
    a->armed=true; return true;
}
static bool apply(RoverApp *a,unsigned j,float duty) {
    RoverMotorPort *p=&a->board.motor[j];
    float physical=duty*p->forward_sign;
    int direction=physical>=0 ? 1 : -1;
    /* Stop the output before changing DIR. H-bridge supplies transistor deadtime.
       The few-microsecond blank is not modeled by the averaged simulation. */
    if(a->pwm_started[j] && direction!=a->direction[j]) {
        if(HAL_TIM_PWM_Stop(p->timer,p->channel)!=HAL_OK) return false;
        a->pwm_started[j]=false;
    }
    HAL_GPIO_WritePin(p->dir_port,p->dir_pin,direction>0?GPIO_PIN_SET:GPIO_PIN_RESET);
    uint32_t arr=__HAL_TIM_GET_AUTORELOAD(p->timer);
/* PWM mode 1 uses ARR+1 timer ticks per cycle. Duty magnitude sets CCR;
      the separate direction GPIO carries the physical voltage sign. */
    uint32_t compare=(uint32_t)lroundf(fabsf(physical)*(float)(arr+1u));
    __HAL_TIM_SET_COMPARE(p->timer,p->channel,compare);
    a->direction[j]=direction;
    if(!a->pwm_started[j]) {
        if(HAL_TIM_PWM_Start(p->timer,p->channel)!=HAL_OK) return false;
        a->pwm_started[j]=true;
    }
    return true;
}
void rover_app_poll(RoverApp *a) {
    if(!a || !a->initialized || a->fault) return;
    if(a->board.stop_requested()) { rover_app_fault(a); return; }
/* Unsigned elapsed-time subtraction handles the millisecond tick wrapping.
      Late polls fault rather than replaying missed updates with stale measurements. */
    uint32_t now=HAL_GetTick(), elapsed=now-a->last_ms;
    if(elapsed<a->period_ms) return;
    a->last_ms=now;
    float dt=(float)elapsed*0.001f;
    if(dt>1.2f*a->config.sample_s) {
        a->status=ROVER_BAD_TIMING; rover_app_fault(a); return;
    }
    for(unsigned j=0;j<2;j++) {
        if(!rover_encoder_update(&a->encoder[j],
          __HAL_TIM_GET_COUNTER(a->board.encoder_timer[j]),dt,&a->config)) {
            a->status=ROVER_BAD_SAMPLE; rover_app_fault(a); return;
        }
    }
    float theta,omega,V; uint32_t imu_ms,battery_ms;
    bool sensors=a->board.read_imu(&theta,&omega,&imu_ms) &&
                 a->board.read_battery(&V,&battery_ms);
    uint32_t finished=HAL_GetTick();
    if((uint32_t)(finished-now)>1u) {
        a->status=ROVER_BAD_TIMING; rover_app_fault(a); return;
    }
    /* Age limits are initial integration choices. Include their delay in trials. */
    if(!sensors || (uint32_t)(finished-imu_ms)>2*a->period_ms ||
                   (uint32_t)(finished-battery_ms)>100) {
        a->good_samples=0; a->status=ROVER_BAD_SAMPLE;
        if(a->armed) rover_app_fault(a);
        return;
    }
/* Average the two side measurements for straight-line rover translation.
      This does not estimate yaw or detect slip of an unmeasured parallel motor. */
    a->state=(RoverState){(a->encoder[0].position_m+a->encoder[1].position_m)*0.5f,
        (a->encoder[0].velocity_m_s+a->encoder[1].velocity_m_s)*0.5f,theta,omega};
    float w[2]={a->encoder[0].velocity_m_s/a->config.radius_m,
                a->encoder[1].velocity_m_s/a->config.radius_m};
    a->status=rover_step(&a->config,&a->state,&a->reference,w,V,dt,&a->command);
    if(a->status!=ROVER_OK) { a->good_samples=0; if(a->armed) rover_app_fault(a); return; }
    if(a->good_samples<1000) a->good_samples++;
    /* Shadow calculation runs disarmed, but no PWM is started until explicit arm. */
    if(a->armed) {
        if(!apply(a,0,a->command.duty[0]) || !apply(a,1,a->command.duty[1]))
            rover_app_fault(a);
    }
}
