#ifndef DEMO_CONFIG_H
#define DEMO_CONFIG_H
#include "rover_control.h"
/* First flash is encoder-monitor-only. After the README wiring/sign checks,
   set this to 1 and rebuild/reflash. Browser Run is still required to arm. */
#ifndef DEMO_MOTOR_ALLOWED
#define DEMO_MOTOR_ALLOWED 0
#endif
#define DEMO_ENCODER_SIGN 1
#define DEMO_MOTOR_SIGN 1
#define DEMO_JOG_BASIS_POINTS 1000u /* 10%; authoritative pulse setting sent to UI. */
#define DEMO_JOG_DUTY (DEMO_JOG_BASIS_POINTS / 10000.0f)
#define DEMO_PERIOD_MS 10u
#define DEMO_TIMEOUT_MS 60u
#include "../../shared/rover_config.h"
static const RoverConfig DEMO_CONFIG = ROVER_CONFIG_INITIALIZER;
#endif
