#ifndef ROVER_SHARED_CONFIG_H
#define ROVER_SHARED_CONFIG_H
/* Single source for the PC simulation and STM32 controller.
 * Motor: Pololu 4752, 12 V, 5.5 A extrapolated stall current.
 * Model current ceiling uses Pololu's general 25%-of-stall guidance;
 * it is NOT measured current protection or the bench supply's current limit.
 * PWM is a separate commissioning constraint, not a motor current rating.
 * No independent force cap: the allocator derives force from current,
 * voltage, speed, torque constant and wheel radius.
 * Four modeled motors represent the rover; only one bench motor is driven.
 */
#define ROVER_STALL_CURRENT_A 5.5f
#define ROVER_MODEL_CURRENT_FRACTION 0.25f
#define ROVER_COMMISSIONING_DUTY 0.25f
#define ROVER_CONFIG_INITIALIZER { \
 .K={-50.0f,-65.36449527f,-448.5639414f,-130.5907094f}, \
 .sample_s=.01f,.radius_m=.0485f,.counts_per_rev=1920.0f, \
 .resistance_ohm=2.181818182f,.kt_Nm_A=.2496238182f, \
 .ke_V_s_rad=.3346199795f,.viscous_Nm_s_rad=.001444685985f, \
 .motors={2,2},.model_current_limit_A=ROVER_STALL_CURRENT_A*ROVER_MODEL_CURRENT_FRACTION, \
 .max_force_N=0,.max_duty=ROVER_COMMISSIONING_DUTY,.max_angle_rad=.2617993878f, \
 .battery_min_V=10,.battery_max_V=12.7f,.max_wheel_rad_s=50, \
 .hardware_reviewed=false }
#endif
