# Shared C algorithms

- `rover_types.h`: common SI-unit types and configuration contract.
- `rover_control.c/.h`: LQR, configuration validation and control-step orchestration.
- `rover_motor.c/.h`: force-to-voltage/PWM allocation and modeled electrical limits.
- `rover_encoder.c/.h`: counter rollover, position and velocity.
- `rover_odometry.c/.h`: dual-wheel filtering, heading, yaw rate and planar pose.
- `rover_config.h`: parameters.
- `rover_stop.h`: controlled stopping.

The controller header remains an umbrella for existing callers. Both firmware and PC native builds compile the same four C modules. Future trajectory, time warp, yaw and dynamics modules will be added separately.
