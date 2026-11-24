/* Connects selected CubeMX timer/GPIO handles and sensor callbacks to RoverApp.
   Compile-time binding flags keep unfinished wiring from being treated as valid.
   The battery and stop callbacks are deliberately incomplete integration points. */
#include "rover_board.h"
#include "rover_board_map.h"
#include <string.h>
#if ROVER_IMU_BOUND
#include "rover_bmi088.h"
extern SPI_HandleTypeDef ROVER_IMU_SPI;
static RoverBmi088 bmi;
#endif

#if ROVER_BOARD_BOUND
extern TIM_HandleTypeDef ROVER_LEFT_ENCODER_TIMER;
extern TIM_HandleTypeDef ROVER_RIGHT_ENCODER_TIMER;
extern TIM_HandleTypeDef ROVER_LEFT_PWM_TIMER;
extern TIM_HandleTypeDef ROVER_RIGHT_PWM_TIMER;

/* REQUIRED HARDWARE ADAPTER: configure BMI088 mapping and replace battery/stop.
   IMU mounting, battery sensing and stop input were not supplied.
   Never change a false return to true without writing valid output values.
   If data arrives in an ISR/DMA callback, copy a coherent snapshot here.
   theta is pendulum lean from upright, not necessarily chassis pitch.
   omega is bias-corrected angular velocity in the SAME sign convention. */
static bool read_imu(float *theta,float *omega,uint32_t *stamp) {
#if ROVER_IMU_BOUND
    return rover_bmi088_snapshot(&bmi,theta,omega,stamp);
#else
    (void)theta;(void)omega;(void)stamp;
    return false;
#endif
}
static bool read_battery(float *volts,uint32_t *stamp) {
    (void)volts;(void)stamp;
    return false;
}
static bool stop_requested(void) {
    /* Replace with actual stop input and driver fault logic if available. */
    return true;
}
#endif

bool rover_board_make(RoverBoard *b) {
    if(!b) return false;
    memset(b,0,sizeof(*b));
#if ROVER_BOARD_BOUND
#if ROVER_IMU_BOUND
    const RoverTiltConfig mount={ROVER_IMU_FORWARD_AXIS,ROVER_IMU_UP_AXIS,ROVER_IMU_GYRO_AXIS,
        ROVER_IMU_FORWARD_SIGN,ROVER_IMU_UP_SIGN,ROVER_IMU_GYRO_SIGN,0.5f};
    const RoverBmiEndpoint accel={&ROVER_IMU_SPI,ROVER_IMU_ACCEL_CS_PORT,ROVER_IMU_ACCEL_CS_PIN};
    const RoverBmiEndpoint gyro={&ROVER_IMU_SPI,ROVER_IMU_GYRO_CS_PORT,ROVER_IMU_GYRO_CS_PIN};
    if(!rover_bmi088_init(&bmi,&accel,&gyro,&mount))
        return false;
#endif
    b->encoder_timer[0]=&ROVER_LEFT_ENCODER_TIMER;
    b->encoder_timer[1]=&ROVER_RIGHT_ENCODER_TIMER;
    b->encoder_sign[0]=ROVER_LEFT_ENCODER_SIGN;
    b->encoder_sign[1]=ROVER_RIGHT_ENCODER_SIGN;
    b->motor[0]=(RoverMotorPort){&ROVER_LEFT_PWM_TIMER,ROVER_LEFT_PWM_CHANNEL,
        ROVER_LEFT_DIR_PORT,ROVER_LEFT_DIR_PIN,ROVER_LEFT_MOTOR_SIGN};
    b->motor[1]=(RoverMotorPort){&ROVER_RIGHT_PWM_TIMER,ROVER_RIGHT_PWM_CHANNEL,
        ROVER_RIGHT_DIR_PORT,ROVER_RIGHT_DIR_PIN,ROVER_RIGHT_MOTOR_SIGN};
    b->read_imu=read_imu;b->read_battery=read_battery;b->stop_requested=stop_requested;
    return true;
#else
    return false;
#endif
}
void rover_board_poll(void) {
#if ROVER_IMU_BOUND
    rover_bmi088_poll(&bmi);
#endif
}
