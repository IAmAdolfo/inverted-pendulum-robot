/* Historical force-feedback skeleton, not the installed STM32 controller.
   Its zero gains, zero output limit and disabled flag are intentional placeholders.
   There is no encoder reader, IMU estimator, motor model or PWM output here. */
/*
 * Inverted Pendulum Rover — Controller
 *
 * State order: [position, velocity, angle, angular velocity]
 * Positive position is rightward.
 * Positive angle leans rightward; zero is upright.
 */

#include <stdbool.h>

/* 1. State supplied by the state-estimation subsystem */
typedef struct {
    float position;          // [m]
    float velocity;          // [m/s]
    float angle;             // [rad]
    float angular_velocity;  // [rad/s]
} RoverState;

/* 2. Controller settings */
typedef struct {
    float K[4];         // LQR gains calculated in MATLAB
    float output_limit; // Maximum magnitude of modeled control input
    bool enabled;       // Keep false until configured and ready
} ControllerConfig;

/* Placeholder settings — replace after modeling and simulation */
static const ControllerConfig controller = {
    .K = {0.0f, 0.0f, 0.0f, 0.0f},
    .output_limit = 0.0f,
    .enabled = false
};

/* 3. Limit a command to the permitted range */
static float clamp(float value, float minimum, float maximum)
{
    if (value > maximum) {
        return maximum;
    }

    if (value < minimum) {
        return minimum;
    }

    return value;
}

/* 4. Calculate one controller update */
float controller_step(const RoverState *state,
                      const RoverState *reference)
{
    if (!controller.enabled) {
        return 0.0f;
    }

    /* State error: measured/estimated state minus desired state */
    float error[4] = {
        state->position - reference->position,
        state->velocity - reference->velocity,
        state->angle - reference->angle,
        state->angular_velocity - reference->angular_velocity
    };

    /* LQR feedback: u = -K * error */
    float u = 0.0f;

    for (int i = 0; i < 4; i++) {
        u -= controller.K[i] * error[i];
    }

    return clamp(u, -controller.output_limit,
                    controller.output_limit);
}