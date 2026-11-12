# Offline encoder velocity estimator comparison

**Software-only experiment.** No STM32, motor driver, COM port or physical motor
is needed. This benchmark does not alter firmware, LQR gains, motor allocations,
PWM, fault handling, or the dashboard. It uses Python's standard library.

From the repository root:

```powershell
py -3 -m unittest discover -s pc-sim -p "test_encoder_estimators.py" -v
py -3 pc-sim/encoder_estimator_benchmark.py
```

Output is written to `pc-sim/results/encoder_estimators/`:
- `encoder_estimator_summary.csv` — scenario, estimator, RMSE, MAE and worst absolute error.
- `encoder_stationary.csv`, `encoder_creep.csv`, `encoder_accelerate.csv`,
  `encoder_reverse.csv`, `encoder_step.csv` — timestamps, true speed,
  encoder count and the estimator outputs. Plot these in Excel or MATLAB.

The estimator comparison includes:
1. Unfiltered count difference / measured dt.
2. Current STM32-equivalent first-order velocity filter, 30 ms.
3. The same filter with 15 ms time constant.
4. Sliding position difference over 3 intervals (up to 4 samples).
5. Sliding position difference over 5 intervals (up to 6 samples).
6. Alpha-beta observer (alpha=0.30, beta=0.05).
7. Alpha-beta observer (alpha=0.50, beta=0.10).

Each run integrates a *prescribed* true velocity, rounds travel to integer
counts using the current shared rover radius (0.0485 m) and count scale
(1920/output-shaft revolution), then estimates speed using actual elapsed
sample intervals (100 Hz nominal with deterministic +/-1 ms jitter).
These are synthetic traces, **not** a physically coupled motor/rover/pendulum
plant. The step scenario has abrupt velocity changes to reveal lag and transient
behavior; the jerk is not intended to describe feasible rover acceleration.

To inject artificial one-count glitches into individual counter snapshots:

```powershell
py -3 pc-sim/encoder_estimator_benchmark.py --glitch-probability 0.02 --seed 21
```

The model deliberately does not duplicate quadrature input hardware behavior,
STM32 encoder counter wraparound, serial packet loss or true drivetrain
mechanics. Counter wraparound is covered separately by the hardware dashboard
tests. A one-count glitch is a *test fault injection*, not a measured encoder
noise distribution.

## Selection criteria and next steps

Compare RMSE, worst-case error, transient lag, reversal response and
the speed-error contribution to LQR requested force. In the current gain
convention the approximate contribution is
`abs(K_velocity * velocity_error)`; the current gain is about 65.36 N/(m/s).
**Lowest RMSE is not proof of stability.** The benchmark prints the lowest-RMSE
candidate per synthetic scenario, not an approved motor controller setting.

Before firmware integration:
1. Validate encoder counts/revolution, wheel radius, sign and rate on hardware.
2. Replay a real encoder CSV through estimators with measured sample timestamps.
3. Integrate candidate estimates into the *nonlinear PC plant + shared C LQR*
   and compare tilt, commanded force, saturation, recovery and stopping.
4. Preserve an independent, appropriately conservative raw-speed safety guard;
   filtering can delay overspeed/headroom detection.
5. Review current model and protection separately. No modeled current is
   a substitute for a physical current measurement.

The benchmark is not a recommendation to flash a candidate filter.
