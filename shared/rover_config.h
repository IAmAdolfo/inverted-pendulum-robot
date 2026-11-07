#ifndef ROVER_SHARED_CONFIG_H
#define ROVER_SHARED_CONFIG_H
/* Single source for the PC simulation and STM32 controller.
 * Motor: Pololu 4752, 12 V, 5.5 A extrapolated stall current.
 * Model current ceiling uses Pololu's general 25%-of-stall guidance;
 * it is NOT measured current protection or the bench supply's current limit.
 * PWM has only its physical 100% ceiling; allowable duty is derived from
 * the modeled current bound, speed/back EMF and available supply voltage.
 * No independent force cap: the allocator derives force from current,
 * voltage, speed, torque constant and wheel radius.
 * max_angle_rad=0 disables the optional experiment tilt cutoff.
 * Four modeled motors represent the rover; only one bench motor is driven.
 */
#define ROVER_STALL_CURRENT_A 5.5f
#define ROVER_MODEL_CURRENT_FRACTION 0.25f
#define ROVER_PWM_PHYSICAL_MAX 1.0f
/* Hardware default stays 10 V. PC simulation may override before including this header. */
#ifndef ROVER_BATTERY_MIN_V
#define ROVER_BATTERY_MIN_V 10.0f
#endif
#define ROVER_BALANCE_FAILED_RAD 1.57079632679f /* Horizontal: experiment failed, not ground contact. */
#define ROVER_STOP_TIMEOUT_S 3.0f
#define ROVER_STOP_SETTLE_S 0.1f
#define ROVER_CONFIG_INITIALIZER { \
 .K={-50.0f,-65.36449527f,-448.5639414f,-130.5907094f}, \
 .sample_s=.01f,.radius_m=.0485f,.counts_per_rev=1920.0f, \
 .resistance_ohm=2.181818182f,.kt_Nm_A=.2496238182f, \
 .ke_V_s_rad=.3346199795f,.viscous_Nm_s_rad=.001444685985f, \
 .motors={2,2},.model_current_limit_A=ROVER_STALL_CURRENT_A*ROVER_MODEL_CURRENT_FRACTION, \
 .max_force_N=0,.max_duty=ROVER_PWM_PHYSICAL_MAX,.max_angle_rad=0, \
 .battery_min_V=ROVER_BATTERY_MIN_V,.battery_max_V=12.7f,.max_wheel_rad_s=50, \
 .hardware_reviewed=false }
#endif
