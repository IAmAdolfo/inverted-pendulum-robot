#ifndef PC_SIM_CONTROLLER_PARAMETERS_H
#define PC_SIM_CONTROLLER_PARAMETERS_H
#include "rover_control.h"
/* EDIT CONTROLLER SETTINGS HERE, then press Rebuild C controller in the app.
   These are simulation parameters, not an approved hardware configuration.
   The DLL compiles the actual rover_control.c used by the firmware review kit.
   Preserve this state order: position, speed, lean, lean rate (SI units).
   A future STM32 integration can use a reviewed copy of this RoverConfig;
   this file is NOT automatically installed in the encoder-test project. */
static const RoverConfig PC_SIM_CONFIG = {
    .K = {-50.0f, -65.36449527f, -448.5639414f, -130.5907094f},
    .sample_s = 0.01f,
    .radius_m = 0.0485f, .counts_per_rev = 1920.0f,
    .resistance_ohm = 2.181818182f,
    .kt_Nm_A = 0.2496238182f, .ke_V_s_rad = 0.3346199795f,
    .viscous_Nm_s_rad = 0.001444685985f,
    .motors = {2, 2}, .model_current_limit_A = 1.375f,
    .max_force_N = 10.0f, .max_duty = 0.25f,
    .max_angle_rad = 0.2617993878f,
    .battery_min_V = 10.0f, .battery_max_V = 12.7f,
    .max_wheel_rad_s = 50.0f,
    .hardware_reviewed = false
};
#endif
