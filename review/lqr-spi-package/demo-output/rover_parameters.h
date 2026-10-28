#ifndef ROVER_PARAMETERS_H
#define ROVER_PARAMETERS_H
#include "rover_control.h"
/* Exported 2026-10-27 13:25:11. Model assumptions only; hardware_reviewed remains false. */
#define ROVER_PARAMETERS_EXPORTED 1
static const RoverConfig ROVER_CONFIG = {
    .K = {-5.000000000e+01f, -6.536449527e+01f, -4.485639414e+02f, -1.305907094e+02f},
    .sample_s = 1.000000000e-02f,
    .radius_m = 4.850000000e-02f,
    .counts_per_rev = 1.920000000e+03f,
    .resistance_ohm = 2.181818182e+00f,
    .kt_Nm_A = 2.496238182e-01f,
    .ke_V_s_rad = 3.346199795e-01f,
    .viscous_Nm_s_rad = 1.444685985e-03f,
    .motors = {2, 2},
    .model_current_limit_A = 1.375000000e+00f,
    .max_force_N = 1.000000000e+01f,
    .max_duty = 2.500000000e-01f,
    .max_angle_rad = 2.617993878e-01f,
    .battery_min_V = 1.000000000e+01f,
    .battery_max_V = 1.270000000e+01f,
    .max_wheel_rad_s = 5.000000000e+01f,
    .hardware_reviewed = false
};
#endif
