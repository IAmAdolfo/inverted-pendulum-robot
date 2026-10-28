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
#define DEMO_PERIOD_MS 10u
#define DEMO_TIMEOUT_MS 60u
/* Same nominal four-motor force allocator as the full rover. On this bench,
   only its LEFT voltage drives one representative motor. Force/current here
   are model estimates, NOT measurements of bench force/current. */
static const RoverConfig DEMO_CONFIG = {
    .K={-50.0f,-65.36449527f,-448.5639414f,-130.5907094f},
    .sample_s=.01f,.radius_m=.0485f,.counts_per_rev=1920.0f,
    .resistance_ohm=2.181818182f,.kt_Nm_A=.2496238182f,
    .ke_V_s_rad=.3346199795f,.viscous_Nm_s_rad=.001444685985f,
    .motors={2,2},.model_current_limit_A=1.375f,
    .max_force_N=10,.max_duty=.25f,.max_angle_rad=.2617993878f,
    .battery_min_V=10,.battery_max_V=12.7f,.max_wheel_rad_s=50,
    .hardware_reviewed=false
};
#endif
