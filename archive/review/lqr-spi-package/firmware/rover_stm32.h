/* Board callbacks separate wiring and sensor acquisition from control scheduling.
   RoverApp owns persistent counters, reference, command diagnostics and arm/fault state.
   Use the same object on each call; do not recreate it every control period. */
#ifndef ROVER_STM32_H
#define ROVER_STM32_H
#include "main.h"
#include "rover_control.h"

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    int forward_sign; /* +1: DIR high produces mechanical forward; -1: low. */
} RoverMotorPort;
typedef struct {
    TIM_HandleTypeDef *encoder_timer[2];
    int encoder_sign[2];
    RoverMotorPort motor[2];
    /* Nonblocking snapshots. Timestamp is acquisition time in HAL_GetTick ms.
       Return false until calibrated valid data is available. No synthetic zero. */
    bool (*read_imu)(float *theta_rad,float *omega_rad_s,uint32_t *sample_ms);
    bool (*read_battery)(float *volts,uint32_t *sample_ms);
    /* Called on every poll, not just control ticks; external stop/fault input. */
    bool (*stop_requested)(void);
} RoverBoard;
typedef struct {
    RoverConfig config;
    RoverBoard board;
    RoverEncoder encoder[2];
    RoverState state, reference;
    RoverCommand command;
    RoverStatus status;
    uint32_t last_ms, period_ms, good_samples;
    bool initialized, armed, fault;
    bool pwm_started[2];
    int direction[2];
} RoverApp;

/* Zero-initialize app before init. Call after CubeMX peripheral initialization.
   Main-context only: do not call concurrently from interrupts. */
bool rover_app_init(RoverApp *a,const RoverConfig *c,const RoverBoard *b);
bool rover_app_arm(RoverApp *a); /* Explicit user action; never automatic. */
void rover_app_disarm(RoverApp *a);
void rover_app_poll(RoverApp *a); /* Call continuously, no HAL_Delay(10). */
/* External fault/error path: sets PWM to zero and stops PWM channels. */
void rover_app_fault(RoverApp *a);
#endif
