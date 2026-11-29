#ifndef DEMO_CORE_H
#define DEMO_CORE_H
#include "rover_control.h"
#include "rover_time_warp.h"
#include "rover_odometry.h"
#include "rover_yaw.h"
#include "rover_course.h"
#include "demo_config.h"
#include "demo_dynamics.h"
#include "rover_stop.h"
#include <stddef.h>
#define DEMO_FRAME_SIZE 64
/* Fixed-width little-endian wire format, never a packed native C struct.
   RV/version/type, seq, board_ms, flags, count, float[10], reserved, CRC16.
   CRC16-CCITT-FALSE covers bytes 0..61. See PROTOCOL.md. */
typedef struct {
    uint8_t type;
    uint32_t seq, ms, flags, count;
    float v[10];
} DemoFrame;
typedef struct {
    RoverEncoder enc;
    RoverCourse course;
    float course_origin;
    unsigned arm_trajectory_mode;
    float arm_distance, arm_duration;
    RoverOdometry odometry;
    bool dual_feedback;
    float heading_origin, forward_origin;
    double heading, yaw_rate, heading_target, heading_duration, heading_phase;
    bool yaw_enabled, yaw_limited;
    float virtual_duty[2];
    RoverCommand cmd, virtual_cmd;
    float virtual_applied;
    /* Unloaded-motor emulation: ideal rover supplies target wheel motion. */
    float side_origin[2], side_integral[2], side_error_s[2];
    float pitch_velocity_correction;
    float tracking_integral, tracking_error_s, tracking_target_m_s;
    bool disable_balance_assist;
    float encoder_heading_origin;
    float requested_duty[2]; /* pre-limit physical tracking request */
    uint32_t last_command_ms, max_command_gap_ms, watchdog_events, first_fault;
    bool command_seen;
    float modeled_current_sq[2]; /* EMA of modeled winding current squared, not temperature */
    float tracking_pos_error_m, tracking_speed_error_m_s;
    unsigned jog_side, jog_profile;
    uint32_t tick, seq, accepted_seq, echo_ms, jog_start, jog_duration_ms;
    float velocity, theta, omega, battery, reference, applied, jog, disturbance;
    /* PC Mode C-style balance-aware speed bias, active in board modes 3/4. */
    float balance_assist_force_N, balance_assist_reference_m;

    /* Trajectory configured at arm; 0 balance, 1 quintic, 2 warped. */
    unsigned trajectory_mode;
    RoverTimeWarp warp;
    float trajectory_distance_m, trajectory_duration_s, trajectory_phase_s;
    float trajectory_rate, trajectory_rate_dot, trajectory_ref_p, trajectory_ref_v;
    float trajectory_ref_accel, trajectory_nominal_p, trajectory_nominal_v, trajectory_nominal_accel;
    DemoDynamics dynamics;
    DemoDynamics target_dynamics; /* Mode 7 loaded reference, never displayed as measured motion. */
    RoverNormalStop normal_stop;
    unsigned stopping_source;
    unsigned mode, fault;
    bool have_reply, stop_seen, auto_stopping, balance_failed;
} DemoCore;
uint16_t demo_crc(const uint8_t *p,size_t n);
void demo_encode(const DemoFrame *f,uint8_t out[DEMO_FRAME_SIZE]);
bool demo_decode(const uint8_t in[DEMO_FRAME_SIZE],DemoFrame *f);
bool demo_core_init(DemoCore *s,uint32_t count,uint32_t ms);
void demo_core_stop(DemoCore *s,unsigned fault);
void demo_core_trajectory(const DemoCore *s,DemoFrame *out);
void demo_core_electrical(const DemoCore *s,DemoFrame *out);
void demo_core_receive(DemoCore *s,const DemoFrame *f,uint32_t now);
void demo_core_tick(DemoCore *s,uint32_t count,uint32_t now,DemoFrame *out);
bool demo_core_dual_feedback(DemoCore *s,const RoverOdometry *o);
bool demo_core_heading(DemoCore *s,double angle,double duration);
void demo_core_config(DemoFrame *out);
void demo_core_course(const DemoCore *s,DemoFrame *out);
void demo_core_state(const DemoCore *s,DemoFrame *out);
#endif
