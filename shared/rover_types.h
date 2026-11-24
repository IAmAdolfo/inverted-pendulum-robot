/* Shared units and data contracts used by MATLAB exports and the C controller.
   p/v/theta/omega mean m, m/s, rad, rad/s. Two-element arrays are left then right.
   A duty is signed terminal voltage / battery voltage, not a wheel-speed setpoint. */
#ifndef ROVER_TYPES_H
#define ROVER_TYPES_H
#include <stdbool.h>
#include <stdint.h>

/* SI units throughout. Wheel quantities are at gearbox OUTPUT, not rotor. */
typedef struct { float p, v, theta, omega; } RoverState;
typedef struct {
    float K[4], sample_s;
    float radius_m, counts_per_rev;
    float resistance_ohm, kt_Nm_A, ke_V_s_rad, viscous_Nm_s_rad;
    unsigned motors[2]; /* Number of parallel motors on LEFT/RIGHT channel. */
    float model_current_limit_A; /* Estimated per-motor limit; NOT protection. */
    float max_force_N, max_duty, max_angle_rad; /* Zero disables optional force/angle caps; duty remains bounded. */
    float battery_min_V, battery_max_V;
    float max_wheel_rad_s; /* Plausibility bound, not a rated speed. */
    bool hardware_reviewed; /* Must remain false until integration is checked. */
} RoverConfig;
typedef struct {
    float requested_force_N, limited_force_N, estimated_force_N;
    float feasible_min_N, feasible_max_N;
    float current_A[2], voltage_V[2], duty[2]; /* Signed, mechanical forward. */
    bool saturated;
} RoverCommand;
typedef enum {
    ROVER_OK=0, ROVER_BAD_CONFIG, ROVER_BAD_SAMPLE,
    ROVER_BAD_TIMING, ROVER_EXCESS_TILT, ROVER_NO_FEASIBLE_FORCE, ROVER_STOP_TIMEOUT
} RoverStatus;

bool rover_config_valid(const RoverConfig *c);
#endif
