/* Shared units and data contracts used by MATLAB exports and the C controller.
   p/v/theta/omega mean m, m/s, rad, rad/s. Two-element arrays are left then right.
   A duty is signed terminal voltage / battery voltage, not a wheel-speed setpoint. */
#ifndef ROVER_CONTROL_H
#define ROVER_CONTROL_H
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
    uint32_t previous;
    uint64_t modulus;
    int sign;
    int64_t total_counts;
    float position_m, velocity_m_s;
} RoverEncoder;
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
bool rover_encoder_init(RoverEncoder *e, uint32_t count, uint32_t arr, int sign);
bool rover_encoder_update(RoverEncoder *e, uint32_t count, float dt,
                          const RoverConfig *c);
float rover_lqr(const RoverConfig *c, const RoverState *x, const RoverState *ref);
RoverStatus rover_force_to_pwm(const RoverConfig *c, float force_N,
                              const float wheel_rad_s[2], float battery_V,
                              RoverCommand *out);
RoverStatus rover_step(const RoverConfig *c, const RoverState *x,
                      const RoverState *ref, const float wheel_rad_s[2],
                      float battery_V, float dt, RoverCommand *out);
/* Hardware-independent differential feedback; left then right. */
typedef struct {
    RoverEncoder wheel[2];
    float velocity[2], position, speed, heading, yaw_rate;
    float x_m, y_m;
} RoverOdometry;
bool rover_odometry_init(RoverOdometry *o,const uint32_t count[2],
                         const uint32_t arr[2],const int sign[2]);
bool rover_odometry_update(RoverOdometry *o,const uint32_t count[2],float dt,
                           float track,float tau,const RoverConfig *c);
#endif
