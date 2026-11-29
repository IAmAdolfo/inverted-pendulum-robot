/* NUCLEO-G431RB bench adapter. TIM2 PA0/PA1 stays an encoder.
   TIM3 PA6/PA7 right encoder; TIM1 PA8/PA9 PWM; PB5/PB10 DIR.
   Commissioning only: both motor outputs locked.
   BSP LPUART1 on PA2/PA3 reaches ST-LINK USB VCP at 230400 8N1.
   Call poll continuously; do not add HAL_Delay or printf to this loop. */
#include <stdbool.h>
#include "demo_board.h"
#include "demo_core.h"
#include "demo_config.h"
#include <math.h>
#include <string.h>
static TIM_HandleTypeDef pwm;
static TIM_HandleTypeDef right_enc;
volatile uint16_t demo_right_encoder_raw;
static RoverOdometry odometry;
/* Commissioning diagnostics, SI units; heading is relative to boot. */
volatile float demo_side_position_m[2],demo_side_velocity_m_s[2];
volatile float demo_forward_position_m,demo_forward_velocity_m_s;
volatile float demo_heading_rad,demo_yaw_rate_rad_s;
volatile bool demo_encoder_fault;
static unsigned odometry_fault_code=20;
volatile float demo_fault_dt;
volatile uint32_t demo_fault_counts[2],demo_fault_previous[2];
#define DEMO_TRACK_WIDTH_M 0.4064f
#define DEMO_RIGHT_ENCODER_SIGN (-1) /* Forward commissioning: right raw counts decrease. */
#define DEMO_LEFT_MOTOR_SIGN (-1) /* Left physical forward requires reversed DIR. */
#define DEMO_RIGHT_MOTOR_SIGN 1
static TIM_HandleTypeDef *enc;
static UART_HandleTypeDef *serial;
static DemoCore core;
static uint8_t rx[64];
/* UART RX and TX are interrupt driven; TX buffer lives until completion. */
static uint8_t tx_bytes[128];
static uint32_t tx_started;
volatile uint32_t demo_cycle_interval_ms,demo_cycle_compute_us,demo_cycle_peak_us,demo_cycle_missed_interval_ms;
volatile uint32_t demo_tx_busy_skips;
volatile uint32_t demo_odometry_peak_us,demo_core_peak_us,demo_telemetry_peak_us,demo_rx_peak_us;
static uint32_t elapsed_us(uint32_t start){return (uint32_t)(((uint64_t)(DWT->CYCCNT-start)*1000000u)/SystemCoreClock);}
static void record_peak(volatile uint32_t *peak,uint32_t start){uint32_t us=elapsed_us(start);if(us>*peak)*peak=us;}
static uint8_t rx_byte;
static volatile uint8_t rx_queue[256];
static volatile uint16_t rx_head,rx_tail;
static volatile bool uart_fault;
static unsigned used;
static volatile bool emergency;
static bool initialized;
static int direction[2]={1,1};
void demo_emergency_stop(void) {
    emergency=true;
    if(pwm.Instance) { pwm.Instance->CCR1=0;pwm.Instance->CCR2=0;pwm.Instance->EGR=TIM_EGR_UG; }
}
/* Blue USER button latches stop until MCU reset; independent of PC messages. */
void BSP_PB_Callback(Button_TypeDef button) { (void)button;demo_emergency_stop(); }
void LPUART1_IRQHandler(void) { if(serial)HAL_UART_IRQHandler(serial); }
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) {
    if(uart!=serial)return;
    if((uint16_t)(rx_head-rx_tail)>=256u)uart_fault=true;
    else { rx_queue[rx_head&255u]=rx_byte;rx_head++; }
    if(HAL_UART_Receive_IT(serial,&rx_byte,1)!=HAL_OK)uart_fault=true;
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart) { if(uart==serial)uart_fault=true; }
/* SAFETY-CRITICAL OUTPUT BOUNDARY: turn the signed duty request into
 * timer compare (PWM) plus PB5 direction. If emergency stop is latched
 * or motor enable is false, the commanded output is forced to zero.
 * MDD20A datasheet Table 3: PWM LOW means BRAKE (both outputs LOW),
 * not coast. Fault/STOP/blanking can therefore generate braking current.
 * PWM/DIR provides no documented coast command; this is not a 1.375 A
 * hardware current regulator. Do not replace STOP with continued drive.
 * Keep the one-cycle blanking on direction reversal when editing this.
 */
static float output_side(unsigned side,float duty) {
    const uint32_t channel=side?TIM_CHANNEL_2:TIM_CHANNEL_1;
    const uint16_t pin=side?GPIO_PIN_10:GPIO_PIN_5;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(emergency || !DEMO_MOTOR_ALLOWED || !isfinite(duty))duty=0;
    /* Only the dedicated scope image may energize one selected channel.
       Controller and monitor images remain physically locked. */
#if defined(DEMO_SCOPE_TEST) && DEMO_SCOPE_TEST
    if(core.mode!=2 || side!=(DEMO_SCOPE_SIDE==2 ? core.jog_side : DEMO_SCOPE_SIDE) || fabsf(duty)>DEMO_JOG_DUTY+0.000001f)duty=0;
#else
    /* Initial unloaded bench operation only; all other modes locked. */
    if(!core.dual_feedback || demo_encoder_fault || uart_fault)duty=0;
    else if(core.mode==2){if(side!=core.jog_side || fabsf(duty)>DEMO_JOG_DUTY+0.000001f)duty=0;
        float emf=DEMO_CONFIG.ke_V_s_rad*odometry.wheel[side].velocity_m_s/DEMO_CONFIG.radius_m;
        if(fabsf((duty*core.battery-emf)/DEMO_CONFIG.resistance_ohm)>DEMO_CONFIG.model_current_limit_A){demo_core_stop(&core,27);duty=0;}}
    else if(core.mode!=7 && !(core.mode==5 && core.stopping_source==7))duty=0;
    /* Mode 7 uses the core's modeled-current envelope; jog remains capped. */
#endif
    duty=fmaxf(-DEMO_CONFIG.max_duty,fminf(DEMO_CONFIG.max_duty,duty));
    int next=duty*DEMO_MOTOR_SIGN*(side==0?DEMO_LEFT_MOTOR_SIGN:DEMO_RIGHT_MOTOR_SIGN)>=0?1:-1;
    if(duty!=0 && next!=direction[side]) {
        __HAL_TIM_SET_COMPARE(&pwm,channel,0);
        pwm.Instance->EGR=TIM_EGR_UG;
        HAL_GPIO_WritePin(GPIOB,pin,next>0?GPIO_PIN_RESET:GPIO_PIN_SET);
        direction[side]=next;duty=0;
    }
    __HAL_TIM_SET_COMPARE(&pwm,channel,(uint32_t)(fabsf(duty)*8500));
    if(!irq)__enable_irq();
    return duty;
}
static float output(float duty) {
    if(duty==0)output_side(1,0);
    return output_side(0,duty);
}
/* Bind HAL encoder/UART handles to this adapter and initialize the
 * TIM1 PWM and TIM3 right encoder. The algorithm in demo_core.c does not
 * manipulate GPIO pins directly; this board layer owns that hardware.
 */
bool demo_board_init(TIM_HandleTypeDef *encoder,UART_HandleTypeDef *uart) {
    enc=encoder;serial=uart;
    __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();__HAL_RCC_TIM3_CLK_ENABLE();
    GPIO_InitTypeDef pin={0};
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5|GPIO_PIN_10,GPIO_PIN_RESET);
    pin.Pin=GPIO_PIN_5|GPIO_PIN_10;pin.Mode=GPIO_MODE_OUTPUT_PP;pin.Pull=GPIO_PULLDOWN;pin.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB,&pin);
    pin.Pin=GPIO_PIN_6|GPIO_PIN_7;pin.Mode=GPIO_MODE_AF_PP;pin.Pull=GPIO_NOPULL;pin.Alternate=GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA,&pin);
    right_enc.Instance=TIM3;
    right_enc.Init.CounterMode=TIM_COUNTERMODE_UP;
    right_enc.Init.Period=65535;
    right_enc.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    TIM_Encoder_InitTypeDef ec={0};
    ec.EncoderMode=TIM_ENCODERMODE_TI12;
    ec.IC1Polarity=TIM_ICPOLARITY_RISING;ec.IC2Polarity=TIM_ICPOLARITY_RISING;
    ec.IC1Selection=TIM_ICSELECTION_DIRECTTI;ec.IC2Selection=TIM_ICSELECTION_DIRECTTI;
    ec.IC1Prescaler=TIM_ICPSC_DIV1;ec.IC2Prescaler=TIM_ICPSC_DIV1;
    if(HAL_TIM_Encoder_Init(&right_enc,&ec)!=HAL_OK)return false;
    __HAL_TIM_SET_COUNTER(&right_enc,0);
    if(HAL_TIM_Encoder_Start(&right_enc,TIM_CHANNEL_ALL)!=HAL_OK)return false;
    pin.Pin=GPIO_PIN_8|GPIO_PIN_9;pin.Mode=GPIO_MODE_AF_PP;pin.Pull=GPIO_PULLDOWN;pin.Alternate=GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA,&pin);
    if(HAL_RCC_GetPCLK2Freq()!=170000000u)return false;
    pwm.Instance=TIM1;pwm.Init.Prescaler=0;pwm.Init.Period=8499;
    pwm.Init.CounterMode=TIM_COUNTERMODE_UP;pwm.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    if(HAL_TIM_PWM_Init(&pwm)!=HAL_OK)return false;
    TIM_OC_InitTypeDef oc={0};oc.OCMode=TIM_OCMODE_PWM1;oc.OCPolarity=TIM_OCPOLARITY_HIGH;
    if(HAL_TIM_PWM_ConfigChannel(&pwm,&oc,TIM_CHANNEL_1)!=HAL_OK)return false;
    if(HAL_TIM_PWM_ConfigChannel(&pwm,&oc,TIM_CHANNEL_2)!=HAL_OK)return false;
    if(HAL_TIM_PWM_Start(&pwm,TIM_CHANNEL_1)!=HAL_OK)return false;
    if(HAL_TIM_PWM_Start(&pwm,TIM_CHANNEL_2)!=HAL_OK)return false;
    const uint32_t counts[2]={__HAL_TIM_GET_COUNTER(enc),__HAL_TIM_GET_COUNTER(&right_enc)};
    const uint32_t arr[2]={UINT32_MAX,65535u};
    const int signs[2]={DEMO_ENCODER_SIGN,DEMO_RIGHT_ENCODER_SIGN};
    if(!rover_odometry_init(&odometry,counts,arr,signs))return false;
    if(!demo_core_init(&core,__HAL_TIM_GET_COUNTER(enc),HAL_GetTick()))return false;
    HAL_NVIC_SetPriority(LPUART1_IRQn,1,0);HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    if(HAL_UART_Receive_IT(serial,&rx_byte,1)!=HAL_OK)return false;
    /* LSI watchdog: approximately 200 ms (oscillator tolerance applies).
       Reset returns PWM to input mode: fit external 10k PWM-to-GND pulldown.
       Deliberately do not freeze this watchdog when a debugger halts the CPU. */
    /* CMSIS registers avoid adding an absent HAL IWDG driver to the baseline. */
    IWDG->KR=0xcccc;IWDG->KR=0x5555;
    IWDG->PR=4;IWDG->RLR=99;IWDG->WINR=0xfff;
    uint32_t start=HAL_GetTick();
    while(IWDG->SR!=0)if(HAL_GetTick()-start>50u)return false;
    IWDG->KR=0xaaaa;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0;DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    initialized=true;return true;
}
static bool transmit_pair(const DemoFrame *aux,const DemoFrame *state) {
    if(serial->gState!=HAL_UART_STATE_READY){
        if(HAL_GetTick()-tx_started>=20u){uart_fault=true;return false;}
        demo_tx_busy_skips++;return true; /* Drop telemetry, never block control. */
    }
    demo_encode(aux,tx_bytes);demo_encode(state,tx_bytes+64);
    tx_started=HAL_GetTick();
    return HAL_UART_Transmit_IT(serial,tx_bytes,sizeof(tx_bytes))==HAL_OK;
}
static uint32_t gpio_edges[4],gpio_previous;
static bool gpio_seen;
void demo_board_poll(void) {
    if(!initialized)return;
    uint32_t inputs=GPIOA->IDR;
    uint32_t levels=((inputs>>6)&3u)|((inputs&3u)<<2);
    if(gpio_seen){uint32_t changed=levels^gpio_previous;gpio_edges[0]+=changed&1u;gpio_edges[1]+=(changed>>1)&1u;gpio_edges[2]+=(changed>>2)&1u;gpio_edges[3]+=(changed>>3)&1u;}
    gpio_previous=levels;gpio_seen=true;
    uint32_t now=HAL_GetTick();
    if(uart_fault) {
        demo_core_stop(&core,8);output(0);used=0;
        HAL_NVIC_DisableIRQ(LPUART1_IRQn);HAL_UART_AbortTransmit(serial);HAL_UART_AbortReceive(serial);
        __HAL_UART_CLEAR_OREFLAG(serial);rx_head=rx_tail=0;uart_fault=false;
        if(HAL_UART_Receive_IT(serial,&rx_byte,1)!=HAL_OK)uart_fault=true;
        HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    }
    /* Bounded receive work prevents a noisy input from starving control. */
    uint32_t rx_start=DWT->CYCCNT;
    for(unsigned i=0;i<128 && rx_head!=rx_tail;i++) {
        uint8_t b=rx_queue[rx_tail&255u];rx_tail++;
        rx[used++]=b;
        if(used==64) {
            DemoFrame command;
            if(demo_decode(rx,&command)) {
                demo_core_receive(&core,&command,now);used=0;
                if(core.mode==0)output(0);
            } else { memmove(rx,rx+1,63);used=63; }
        }
    }
    record_peak(&demo_rx_peak_us,rx_start);
    now=HAL_GetTick();
    if(emergency) { demo_core_stop(&core,demo_encoder_fault?odometry_fault_code:9);output(0); }
    if(now-core.tick>=DEMO_PERIOD_MS) {
        demo_right_encoder_raw=(uint16_t)__HAL_TIM_GET_COUNTER(&right_enc);
        uint32_t left_count=__HAL_TIM_GET_COUNTER(enc);
        uint32_t cycle_start=DWT->CYCCNT;
        demo_cycle_interval_ms=now-core.tick;
        if(demo_cycle_interval_ms>12u)demo_cycle_missed_interval_ms=demo_cycle_interval_ms;
        float dt=(now-core.tick)*.001f;
        if(!demo_encoder_fault) {
            const uint32_t counts[2]={left_count,demo_right_encoder_raw};
            if(!rover_odometry_update(&odometry,counts,dt,DEMO_TRACK_WIDTH_M,.03f,&DEMO_CONFIG)) {
                demo_fault_dt=dt;
                for(unsigned j=0;j<2;j++){demo_fault_counts[j]=counts[j];demo_fault_previous[j]=odometry.wheel[j].previous;}
                RoverEncoder probe=odometry.wheel[0];
                if(dt>2*DEMO_CONFIG.sample_s)odometry_fault_code=21;
                else if(!rover_encoder_update(&probe,counts[0],dt,&DEMO_CONFIG))odometry_fault_code=22;
                else {probe=odometry.wheel[1];if(!rover_encoder_update(&probe,counts[1],dt,&DEMO_CONFIG))odometry_fault_code=23;}
                demo_encoder_fault=true;
                demo_emergency_stop();
            } else {
                for(unsigned j=0;j<2;j++) {
                    demo_side_position_m[j]=odometry.wheel[j].position_m;
                    demo_side_velocity_m_s[j]=odometry.velocity[j];
                }
                if(!demo_core_dual_feedback(&core,&odometry)){demo_encoder_fault=true;demo_emergency_stop();}
                demo_forward_position_m=odometry.position;
                demo_forward_velocity_m_s=odometry.speed;
                demo_heading_rad=odometry.heading;
                demo_yaw_rate_rad_s=odometry.yaw_rate;
            }
        }
        if(demo_encoder_fault)demo_core_stop(&core,odometry_fault_code);
        record_peak(&demo_odometry_peak_us,cycle_start);
        uint32_t core_start=DWT->CYCCNT;
        DemoFrame state;demo_core_tick(&core,left_count,now,&state);
        record_peak(&demo_core_peak_us,core_start);
        uint32_t telemetry_start=DWT->CYCCNT;
        const float left=output_side(0,core.mode==2 ? core.jog : (core.mode==7 || (core.mode==5 && core.stopping_source==7)) ? core.cmd.duty[0] : 0);
        const float right=output_side(1,core.mode==2 ? core.jog : (core.mode==7 || (core.mode==5 && core.stopping_source==7)) ? core.cmd.duty[1] : 0);
        static float peak[2]={0,0};static unsigned previous_mode=0;static uint32_t missed_count=0;
        if(core.mode && !previous_mode){peak[0]=peak[1]=0;missed_count=0;}
        previous_mode=core.mode;if(demo_cycle_interval_ms>12u)missed_count++;
        float actual[2]={left,right},amps[2],brake[2];
        for(unsigned j=0;j<2;j++){float emf=DEMO_CONFIG.ke_V_s_rad*odometry.wheel[j].velocity_m_s/DEMO_CONFIG.radius_m;brake[j]=-emf/DEMO_CONFIG.resistance_ohm;amps[j]=actual[j]*core.battery/DEMO_CONFIG.resistance_ohm+brake[j];if(core.mode && fabsf(amps[j])>peak[j])peak[j]=fabsf(amps[j]);}
        state.v[4]=left; /* legacy telemetry reports left output only */
        (void)right; /* Actual applied command, including reversal blank. */
        /* At 230400 baud, transmit at most TWO 64-byte frames per
           10-ms control period (about 5.56 ms on the wire).
           State: 100 Hz. Virtual state: 40 Hz during closed-loop operation. Trajectory,
           electrical and course diagnostics: 10 Hz each. Config once/second
           replaces an auxiliary packet; never adds a third frame. */
        /* Send the auxiliary frame FIRST. The dashboard consumes
           the state frame as the commit marker for a sample, so the
           virtual/trajectory/electrical frame must already be available.
           Start with virtual state on seq=1 to avoid an uninitialized
           state during the first controller cycle. */
        DemoFrame aux;
        if(core.seq%100u==0) {
            demo_core_config(&aux);
        } else {
            unsigned slot=core.seq%10u;
            /* Active control needs board state within the dashboard's 60 ms watchdog.
               Slots 1,3,7,9 give a maximum 40 ms scheduled gap; GPIO diagnostics
               remain available while stopped or commissioning. */
            if(core.mode==2 && slot%2u==0u){memset(&aux,0,sizeof(aux));aux.type=9;aux.seq=core.seq;aux.ms=core.tick;aux.count=left_count;aux.flags=demo_right_encoder_raw;aux.v[0]=odometry.wheel[0].position_m;aux.v[1]=odometry.wheel[1].position_m;aux.v[2]=odometry.velocity[0];aux.v[3]=odometry.velocity[1];aux.v[4]=left;aux.v[5]=right;aux.v[6]=amps[0];aux.v[7]=amps[1];aux.v[8]=core.dual_feedback?1:0;aux.v[9]=core.watchdog_events;}
            else if((core.mode==3 || core.mode==4 || core.mode==7 || core.mode==5) && (slot==1u || slot==3u))demo_core_state(&core,&aux);
            else if(slot==2u)demo_core_trajectory(&core,&aux);
            else if(slot==6u && (core.seq/10u)%3u==2u){memset(&aux,0,sizeof(aux));aux.type=14;aux.seq=core.seq;aux.ms=core.tick;aux.flags=core.mode;aux.v[0]=core.virtual_cmd.current_A[0];aux.v[1]=core.virtual_cmd.current_A[1];aux.v[2]=core.virtual_cmd.voltage_V[0];aux.v[3]=core.virtual_cmd.voltage_V[1];aux.v[4]=core.balance_assist_force_N;float rail=core.battery*DEMO_CONFIG.max_duty;float threshold=rail-.5f*DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.model_current_limit_A;aux.v[5]=threshold;aux.v[6]=fabsf(DEMO_CONFIG.ke_V_s_rad*odometry.velocity[0]/DEMO_CONFIG.radius_m);aux.v[7]=fabsf(DEMO_CONFIG.ke_V_s_rad*odometry.velocity[1]/DEMO_CONFIG.radius_m);aux.v[8]=rail;aux.v[9]=DEMO_CONFIG.model_current_limit_A;}
            else if(slot==6u && (core.seq/10u)%3u==1u){memset(&aux,0,sizeof(aux));aux.type=13;aux.seq=core.seq;aux.ms=core.tick;aux.flags=core.mode;aux.v[0]=peak[0];aux.v[1]=peak[1];aux.v[2]=brake[0];aux.v[3]=brake[1];aux.v[4]=odometry.wheel[0].position_m-core.side_origin[0];aux.v[5]=odometry.wheel[1].position_m-core.side_origin[1];aux.v[6]=core.modeled_current_sq[0];aux.v[7]=core.modeled_current_sq[1];aux.v[8]=DEMO_CONFIG.model_current_limit_A;aux.v[9]=core.watchdog_events;}
            else if(slot==6u){demo_core_electrical(&core,&aux);aux.v[6]=core.requested_duty[0];aux.v[7]=core.requested_duty[1];aux.v[8]=core.cmd.current_A[0];aux.v[9]=core.cmd.current_A[1];aux.flags|=256u; if(core.mode==7)aux.flags|=512u;}
            else if(slot==4u){memset(&aux,0,sizeof(aux));aux.type=8;aux.seq=core.seq;aux.ms=core.tick;aux.v[0]=demo_cycle_interval_ms;aux.v[1]=demo_cycle_compute_us;aux.v[2]=demo_cycle_peak_us;aux.v[3]=demo_cycle_missed_interval_ms;aux.v[4]=demo_tx_busy_skips;aux.v[5]=demo_odometry_peak_us;aux.v[6]=demo_core_peak_us;aux.v[7]=demo_telemetry_peak_us;aux.v[8]=demo_rx_peak_us;aux.v[9]=core.max_command_gap_ms;aux.flags=core.first_fault;aux.count=missed_count; /* watchdog count in type 9 */}
            else if(slot==0u){memset(&aux,0,sizeof(aux));aux.type=9;aux.seq=core.seq;aux.ms=core.tick;aux.count=left_count;aux.flags=demo_right_encoder_raw;aux.v[0]=odometry.wheel[0].position_m;aux.v[1]=odometry.wheel[1].position_m;aux.v[2]=odometry.velocity[0];aux.v[3]=odometry.velocity[1];aux.v[4]=left;aux.v[5]=right;aux.v[6]=core.side_error_s[0];aux.v[7]=core.side_error_s[1];aux.v[8]=core.dual_feedback?1:0;aux.v[9]=core.watchdog_events;}
            else if(slot==1u){memset(&aux,0,sizeof(aux));aux.type=10;aux.seq=core.seq;aux.ms=core.tick;aux.flags=gpio_previous&3u;aux.v[0]=(float)gpio_edges[0];aux.v[1]=(float)gpio_edges[1];aux.v[2]=(float)((GPIOA->MODER>>12)&15u);aux.v[3]=(float)((GPIOA->AFR[0]>>24)&255u);aux.v[4]=(float)TIM3->SMCR;aux.v[5]=(float)TIM3->CCMR1;aux.v[6]=(float)TIM3->CCER;aux.v[7]=(float)TIM3->CR1;aux.v[8]=(float)TIM3->ARR;}
            else if(slot==3u){memset(&aux,0,sizeof(aux));aux.type=11;aux.seq=core.seq;aux.ms=core.tick;aux.flags=(gpio_previous>>2)&3u;aux.v[0]=(float)gpio_edges[2];aux.v[1]=(float)gpio_edges[3];aux.v[2]=(float)(GPIOA->MODER&15u);aux.v[3]=(float)(GPIOA->AFR[0]&255u);aux.v[4]=(float)enc->Instance->SMCR;aux.v[5]=(float)enc->Instance->CCMR1;aux.v[6]=(float)enc->Instance->CCER;aux.v[7]=(float)enc->Instance->CR1;aux.v[8]=(float)enc->Instance->ARR;}
            else if(slot==5u && (core.seq/10u)%2u==0u){
                memset(&aux,0,sizeof(aux));aux.type=15;aux.seq=core.seq;aux.ms=core.tick;aux.flags=core.mode;
                for(unsigned j=0;j<2;j++){
                    aux.v[j]=core.virtual_cmd.current_A[j];
                    aux.v[2+j]=amps[j];
                    aux.v[4+j]=actual[j]*core.battery;
                    aux.v[6+j]=-brake[j]*DEMO_CONFIG.resistance_ohm;
                }
                aux.v[8]=odometry.position-.5f*(core.side_origin[0]+core.side_origin[1]);
                aux.v[9]=odometry.speed;
            }
            else if(slot==5u){memset(&aux,0,sizeof(aux));aux.type=12;aux.seq=core.seq;aux.ms=core.tick;aux.v[0]=core.modeled_current_sq[0];aux.v[1]=core.modeled_current_sq[1];aux.v[2]=core.tracking_target_m_s;aux.v[3]=core.tracking_speed_error_m_s;aux.v[4]=core.tracking_pos_error_m;aux.v[5]=core.pitch_velocity_correction;aux.v[6]=core.target_dynamics.x[2];aux.v[7]=core.target_dynamics.x[3];aux.v[8]=core.target_dynamics.x[0];aux.v[9]=core.target_dynamics.x[1];}
            else if(slot==8u){demo_core_course(&core,&aux);aux.flags|=64u;aux.v[4]=left;aux.v[5]=right;aux.v[6]=amps[0];aux.v[7]=amps[1];}
            else if(slot==7u && core.mode!=3 && core.mode!=4 && core.mode!=7 && core.mode!=5)demo_core_state(&core,&aux);
            else if(slot==7u)demo_core_state(&core,&aux);
            else demo_core_state(&core,&aux);
        }
        demo_cycle_compute_us=(uint32_t)(((uint64_t)(DWT->CYCCNT-cycle_start)*1000000u)/SystemCoreClock);
        if(demo_cycle_compute_us>demo_cycle_peak_us)demo_cycle_peak_us=demo_cycle_compute_us;
        bool sent=transmit_pair(&aux,&state);
        record_peak(&demo_telemetry_peak_us,telemetry_start);
        if(!sent) { demo_core_stop(&core,8);core.applied=output(0); }
    }
    IWDG->KR=0xaaaa;
}
