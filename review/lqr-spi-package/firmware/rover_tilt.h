/* Mount configuration and persistent complementary-filter state.
   correction_tau_s sets how quickly accelerometer tilt corrects gyro integration;
   it is not the control sample period. valid and calibrated must both be checked. */
#ifndef ROVER_TILT_H
#define ROVER_TILT_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    unsigned forward_axis,up_axis,gyro_axis; /* 0=X,1=Y,2=Z, sensor coordinates */
    int forward_sign,up_sign,gyro_sign;
    float correction_tau_s; /* e.g. 0.5 s, must be validated under acceleration */
} RoverTiltConfig;
typedef struct {
    RoverTiltConfig config;
    unsigned calibration_samples;
    float sum_g,sum_g2,sum_forward,sum_up,bias,zero_angle;
    float theta,omega;
    uint32_t last_ms;
    bool calibrated,valid;
} RoverTilt;
bool rover_tilt_init(RoverTilt *t,const RoverTiltConfig *c);
/* Inputs m/s^2 and rad/s. 400 stationary UPRIGHT samples calibrate bias/zero.
   Call only with new samples. A bad timing/data frame invalidates the snapshot. */
bool rover_tilt_update(RoverTilt *t,const float accel[3],const float gyro[3],uint32_t ms);
#endif
