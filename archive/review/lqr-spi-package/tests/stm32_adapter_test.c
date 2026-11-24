/* Fake timer/GPIO/time callbacks exercise arming and fault paths without motors.
   Assertions cover output signs and stale/timing/stop handling on the host. */
#include "mex.h"
#include "rover_stm32.h"
#include "rover_parameters.h"
static uint32_t ticks,age;
static float tilt;
static bool stop;
uint32_t HAL_GetTick(void) {return ticks;}
void HAL_Delay(uint32_t ms) {ticks+=ms;}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t ch) {
    t->Instance->running|=1u<<(ch/4);return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t,uint32_t ch) {
    t->Instance->running&=~(1u<<(ch/4));return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t,uint32_t ch) {
    (void)t;(void)ch;return HAL_OK;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pin,GPIO_PinState s) {
    if(s==GPIO_PIN_SET) p->bits|=pin;else p->bits&=(uint16_t)~pin;
}
static bool imu(float *t,float *w,uint32_t *stamp) {*t=tilt;*w=0;*stamp=ticks-age;return true;}
static bool battery(float *v,uint32_t *stamp) {*v=11.1f;*stamp=ticks;return true;}
static bool stopped(void) {return stop;}
static void require(bool ok,const char *m) {if(!ok)mexErrMsgIdAndTxt("Rover:HALTest","%s",m);}
void rover_hal_self_test(void) {
    TIM_TypeDef e0={0},e1={0},pwm={0};e0.arr=UINT32_MAX;e1.arr=65535;pwm.arr=8499;
    TIM_HandleTypeDef t0={&e0},t1={&e1},tp={&pwm};GPIO_TypeDef gpio={0};
    RoverBoard b={{&t0,&t1},{1,1},{{&tp,TIM_CHANNEL_1,&gpio,1,1},
        {&tp,TIM_CHANNEL_2,&gpio,2,-1}},imu,battery,stopped};
    RoverConfig c=ROVER_CONFIG;RoverApp a={0}; ticks=0;age=0;tilt=0;stop=false;
    require(rover_app_init(&a,&c,&b),"HAL init");
    for(int i=0;i<12;i++){ticks+=10;rover_app_poll(&a);}
    require(!pwm.running && !rover_app_arm(&a),"hardware approval gate");
    a.config.hardware_reviewed=true;
    require(rover_app_arm(&a),"explicit arm after valid samples");
    tilt=0.01f;ticks+=10;rover_app_poll(&a);
    require(pwm.running==3 && pwm.ccr[0]>0 && pwm.ccr[1]>0,"PWM activation");
    require((gpio.bits&1)!=0 && (gpio.bits&2)==0,"opposite mounting DIR");
    tilt=0.5f;ticks+=10;rover_app_poll(&a);
    require(a.fault && !a.armed && !pwm.running && !pwm.ccr[0] && !pwm.ccr[1],"tilt shutdown");
    require(!rover_app_arm(&a),"fault latched");
    tilt=0;c.hardware_reviewed=true;require(rover_app_init(&a,&c,&b),"explicit reset");
    for(int i=0;i<12;i++){ticks+=10;rover_app_poll(&a);}require(rover_app_arm(&a),"rearm");
    age=100;ticks+=10;rover_app_poll(&a);
    require(a.fault && !pwm.running,"stale IMU shutdown");
    age=0;require(rover_app_init(&a,&c,&b),"reset2");
    ticks+=30;rover_app_poll(&a);require(a.fault,"deadline fault");
    require(rover_app_init(&a,&c,&b),"reset3");
    stop=true;rover_app_poll(&a);require(a.fault,"external stop fault");
    mexPrintf("STM32 adapter host tests: arming, DIR signs, tilt, stale data, timing and stop passed.\n");
}
