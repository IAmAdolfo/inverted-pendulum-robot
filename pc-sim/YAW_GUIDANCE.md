# Simulation-only yaw controller (experimental)

This branch adds `pc-sim/yaw_guidance.py` and an offline experiment. **It
does not modify the existing 4-state balance LQR, the live dashboard
simulation, current/voltage C allocator, or STM32 firmware.** Do not interpret
the output as a hardware-ready four-motor turn controller.

## What is implemented

- Unwrapped, signed, rest-to-rest **quintic minimum-jerk heading reference**.
  Counterclockwise positive; a right 90° command uses `turn_rad=-pi/2`.
  Outputs heading [rad], yaw rate [rad/s], and yaw acceleration [rad/s²].
- Bounded yaw PD with inertia times angular-acceleration feedforward.
  Gains and yaw inertia are **illustrative** and require identification.
- Ideal differential left/right force allocation:
  `F_left=F/2-Mz/track_width` and `F_right=F/2+Mz/track_width`.
  For two motors per side, the current-to-wheel-force conversion uses the
  *assumed wheel-output torque constant* (which may already include gearing
  and efficiency; do not multiply gearing twice).
- Torque/current-budget allocation prioritizes preservation of requested
  balance force when feasible and reduces yaw first. If the balance request
  is infeasible, it reports the shortfall and sets yaw moment to zero.
- Offline 90-degree example with approximate yaw inertia, viscous damping,
  and speed-opposing tire-scrub moment, exporting CSV telemetry.

## Try the reference and yaw model

From the repository root:

```powershell
py -3 -m unittest discover -s pc-sim -p "test_yaw_guidance.py" -v
py -3 pc-sim/yaw_experiment.py --duration 5 --scrub 0.12
```

Open `pc-sim/results/yaw_turn.csv` in Excel. Compare desired vs actual
heading and yaw rate; inspect modeled current and whether yaw torque was
limited. The values in the experiment are **not actual chassis measurements**.

## Required before integration

1. Measure track width, effective wheel radius, chassis yaw inertia,
   motor/gearbox torque-per-amp, and the current sensor/driver limits.
2. Establish chassis heading and yaw-rate feedback (prefer chassis gyro;
   encoder-only heading drifts under four-wheel tire scrub).
3. Integrate the yaw kinematics and lateral/yaw forces into the **same
   nonlinear balancing simulation**, rather than running independent axes;
   experimentally identify skid-steer tire scrub and its effect on balance.
4. Feed a **feasible longitudinal force** from the existing LQR through the
   shared allocator. Replace the illustrative current budgets with
   **measured current** feedback, a validated thermal model, peak limits,
   driver-channel sum limits, and speed/back-EMF-aware per-side voltage
   feasibility. Zero PWM can electrically brake; model its transient current.
5. Introduce current-aware heading time-warp / pause / resume, ensuring
   heading references stop advancing when yaw is torque-limited. Add
   actual-versus-reference heading and left/right telemetry to the dashboard.
6. Validate failures and safe stop conditions on a restrained test stand
   before enabling any physical differential steering.

Do **not** use this offline allocator as a safety-certified motor limiter.
Force/torque current budgets are quasi-static and omit tire-slip nonlinearities,
inductance, current spikes, regeneration, driver switching and temperature.
The existing current cap in `shared/rover_config.h` is model-based, not
measured motor-current protection.
