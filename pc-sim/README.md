# Selectable board feedback and shared limits

See [the feedback mode guide](../hardware-demo/FEEDBACK_MODES.md) for the new STM32 Ideal/Encoder selector, build profiles, and shared controller settings. The previously flashed pulse-only image cannot run these controller modes.

# Start here: live C rover simulator

**Today, use this folder. You do not need the STM32 connected.**

1. In File Explorer, open the repository root and double-click **OPEN_ROVER_DASHBOARD.cmd**. It starts in **Simulation**.
2. Leave its terminal open. In the browser, press **Run controller**. The rover starts leaning 1 degree and the C controller tries to balance it.
3. Set a signed horizontal force and duration, then press **Apply timed force**, or try **Start continuous wind**. Motion and plots keep updating until you pause or a limit stops the run; there is no fixed test duration.

To change the starting lean or battery, enter the values and press **Apply & reset**, then **Run controller**.

For **PC simulation only**, the configurable supply voltage spans **8.0–12.7 V** so you can explore low-voltage loss of motor authority. The PC controller builds the same C control logic with a simulation-only minimum-voltage setting; the **STM32 hardware configuration still rejects supply settings below 10 V**. Neither threshold validates a real battery's safe discharge range. At 8 V the controller may hit voltage/current feasibility limits or fail to balance; that is an experimental result, not a controller bug.

PC Simulation permits signed external **chassis disturbances of -100 to +100 N** for timed pushes or continuous wind. This is a testing-input range, not extra motor thrust and not a claim the modeled rover can recover. Motor force allocation and modeled current/voltage limits are unchanged. Hardware's virtual-pendulum disturbance input remains -20 to +20 N.


## Minimum-jerk and virtual-clock CSV telemetry

**Simulation** → **Download telemetry (CSV)** now appends the following
columns to `rover-simulation.csv`:

- `trajectory_enabled`, `trajectory_nominal_duration_s`,
  `trajectory_configured_distance_m`: settings for reproducible comparisons
- `trajectory_virtual_time_s`, `trajectory_clock_rate`:
  elapsed quintic phase and its virtual-clock multiplier
- `quintic_position_m`, `quintic_velocity_m_per_virtual_s`,
  `quintic_acceleration_m_per_virtual_s2`: **raw quintic curve evaluated
  at the current warped phase**; velocity and acceleration are derivatives
  with respect to *virtual* time, not physical seconds
- `effective_lqr_position_ref_m`, `effective_lqr_velocity_ref_m_s`,
  `effective_ref_acceleration_diagnostic_m_s2`: effective LQR reference
  and diagnostic acceleration from the currently checked-out simulation
  branch; no acceleration feedforward is applied
- `trajectory_completed`: virtual clock has reached nominal phase duration

The existing `time_s` column is actual **simulated time**, not the
time-warped phase. For physically timed comparison, use `time_s` on
the horizontal axis, and compare actual position `selected_travel_m`
to `effective_lqr_position_ref_m` and `quintic_position_m`.
The latter can differ intentionally when balance is prioritized.

**CSV sample rate** currently depends on dashboard polling, not every
100 Hz controller tick. Exported samples and requested/limited force
may miss short peaks; this is not a hardware current measurement.
Hardware-mode CSV includes the same column headers but leaves the
trajectory fields blank because this feature is PC simulation only.

## Effective trajectory reference derivative correction

**What was wrong?** The quintic itself is correct. In the original experimental
time warp, effective position was blended between the raw quintic target and
the rover's live position, but velocity ignored the derivative of that blend.
Acceleration omitted the changing virtual-clock rate and blending terms.

For raw quintic position `q(tau)`, rover position `x(t)`, clock rate
`a(t) = d(tau)/dt`, the **effective** position target is still

```text
p_eff = a*q + (1-a)*x
```

Its mathematically matching derivatives are

```text
v_eff = a^2*q_tau + (1-a)*x_dot + a_dot*(q-x)
a_eff = a^3*q_tautau + 3*a*a_dot*q_tau + (1-a)*x_ddot
        - 2*a_dot*x_dot + a_ddot*(q-x)
```

The new PC scheduler computes the derivatives analytically at each sample,
uses simulated plant acceleration for `x_ddot`, and gradually transitions
clock rate when lean/rate/saturation/headroom gates change. The dashboard
shows raw quintic target separately from effective position, velocity
and acceleration. At the virtual endpoint, healthy tracking retains the
destination target rather than relaxing it toward current position.

**Important:** The derivative equations are exact for a smooth, continuous
`a(t)` and `x(t)`; the scheduler runs discretely with finite-rate control
updates, so numerically estimated derivatives near abrupt threshold inputs
still have discretization error. The reported acceleration is diagnostic:
it does NOT become feedforward motor force or a fifth LQR state. During
balance-priority inhibiting, the effective target is intentionally *not*
the raw geometric path, so physical path-following accuracy can be sacrificed.
The blending strategy and transition constants still require nonlinear
closed-loop validation and final hardware-dependent tuning.

Run the 8 dedicated regression tests:

```powershell
py -3 -m unittest discover -s pc-sim -p "test_time_warp.py" -v
```

Restart `OPEN_ROVER_DASHBOARD.cmd` after pulling to reload the Python server.
Test Simulation with tracking OFF, then ON for a small 1 m movement and a
moderate initial lean; monitor effective vs raw target, actual travel and
saturation. No physical STM32 firmware or motor parameters changed.

## Optional balance-priority trajectory tracking — PC simulation experiment

**This is an experimental dashboard feature, not final trajectory guidance.**
Open `OPEN_ROVER_DASHBOARD.cmd` → **Simulation**. Under
**Position trajectory · Simulation only** check **Follow time-warped
minimum-jerk trajectory**, enter signed displacement and nominal duration,
then press **Apply trajectory & reset** and **Run controller**.

- **Unchecked (default):** existing stationary-position balance controller.
- **Checked:** the existing compiled C LQR receives a moving position/velocity
  reference (no feedforward motor force). Model limits remain unchanged.
- The virtual quintic clock normally progresses at up to one simulated
  second per second. Larger pendulum lean, lean rate, *previous-step*
  actuator saturation, or speed headroom warnings slow/freeze that clock,
  while the LQR continues running every control tick.
- Progress is not a deadline: an 8 s nominal trajectory can take longer
  or never complete. The dashboard shows phase time, clock rate and the
  effective reference. Tilt and rate thresholds are provisional.
- When progress is inhibited, the **effective position reference** moves
  toward the measured simulated position so that chasing a distant
  waypoint is deprioritized. Thus the effective position reference is
  NOT always the raw minimum-jerk path, and its displayed nominal
  acceleration is NOT the exact derivative of the blended reference.
- Applies to straight-line longitudinal position only. No yaw / wheel
  differential commands / hardware STM32 path tracking are implemented.
- Mode C's existing speed-opposing reference bias can coexist with this
  experiment, but interaction and long-duration safety are **unvalidated**.
- **STOP / PAUSE**, headroom policy, current feasibility checks and the
  existing motor allocator remain independent. The simulator still uses
  a simplified mass model, not the final rover configuration.

Validate from the repository root:

```powershell
py -3 -m unittest discover -s pc-sim -p "test_time_warp.py" -v
py -3 -m unittest discover -s pc-sim -p "test_minimum_jerk.py" -v
```

Compare checked versus unchecked at **small starting angles** initially
(e.g. 0–1 degree) and try 0 m then 1 m displacements before a 5 m test.
If the rover tilts excessively, saturates or leaves the model's safe
operating assumptions, stop the experiment and investigate. This option
does **not** automatically retune the LQR or validate the final hardware
configuration, and nothing is sent to a connected motor.

## Standalone minimum-jerk trajectory generator (not yet tracking)

From the **repository root**, double-click **RUN_MINIMUM_JERK.cmd** or run:

```powershell
py -3 pc-sim/minimum_jerk.py --start 0 --end 5 --duration 8 --step 0.01
```

This writes `pc-sim/results/minimum_jerk_5m.csv` (ignored by Git) with
`time_s`, `position_ref`, `velocity_ref`, `acceleration_ref`, and
`jerk_ref`. The default is a **5 m forward displacement over 8 s**,
rest-to-rest with zero endpoint velocity and acceleration. The duration is
an *illustration*, **not** a proven achievable/safe maneuver.

Mathematically, with `u = (t-start_time)/duration` clamped to 0..1,
the scalar displacement fraction is `s(u) = 10u³ - 15u⁴ + 6u⁵`. The
program computes the analytical velocity, acceleration and jerk, not
numerical differences. Outside the motion window it holds the relevant
endpoint and returns zero derivatives. Start/end positions may be negative;
for an angular experiment use consistent angular units (e.g. radians),
**but this does not implement differential steering**.

To experiment without changing the simulator:

```powershell
py -3 pc-sim/minimum_jerk.py --start 0 --end 3 --duration 10 --output pc-sim/results/traj_3m.csv
py -3 pc-sim/minimum_jerk.py --start 5 --end 0 --duration 6 --output pc-sim/results/return.csv
py -3 -m unittest discover -s pc-sim -p "test_minimum_jerk.py" -v
```

The reference generator uses only the standard Python library, and its
nine tests require no Windows C compiler or physical hardware. It does
**not** modify `Simulation.control_tick`, LQR reference inputs, the
dashboard, motor allocator, the STM32, or the live mission controller.
The CSV is for offline analysis and later integration. We have **not**
implemented trajectory tracking, feedforward force, yaw, or turn control.

You can plot the CSV in Excel or MATLAB; do **not** interpret the curve as
measured rover motion or a verified feasible command. The trajectory is
purely kinematic and independent of the unknown final chassis mass.
Before hardware tracking, use measured rover parameters and motor
constraints to check required acceleration/force, pendulum tilt,
wheel-slip and settling behavior.

## Automated controller evaluation — run before changing gains

From the **repository root**, double-click **RUN_CONTROLLER_SWEEP.cmd**. It uses
the same compiled C controller and nonlinear Python plant as the PC dashboard,
but executes simulation steps without waiting for the browser or wall clock.
It never sends PWM, opens serial ports, or connects to the STM32.

The default experiment matrix contains **150 cases**:
- Signed starting angles: -15, -11, -10, -5, -1, +1, +5, +10, +11, +15 degrees.
- Entered supply voltages: 8, 9, 10, 11.1, 12 V.
- Simulation headroom policies: `auto_stop` (A), `warn_only` (B),
  `balance_aware` (C).
- Each case ends at 10 simulated seconds or the first fault, fall boundary,
  or completed slowdown. No external force is applied in this baseline.

The output is **pc-sim/results/controller_sweep.csv** (ignored by Git).
Open this CSV in Excel or MATLAB. You can compare all three modes by filtering
`initial_angle_deg` and `battery_V`. It includes the C source fingerprint,
recovery outcome, opposite-direction overshoot, current and voltage-related
diagnostics, requested/applied force, run-current RMS approximation, and
zero-PWM-brake estimate. All currents are **model estimates**, not hardware
measurements, and the brake column is a *hypothetical brake-current magnitude*
at sampled rover speeds rather than actual PWM transients.

Outcomes are intentionally different:
- `recovered`: controller remained active through the horizon and was within
  all four final-state tolerances for the last second.
- `unsettled`: controller remained active but did not satisfy the final hold.
  This is not equivalent to a physical fall.
- `balancing_disengaged`: the auto-stop policy turned balancing off.
- `controller_fault`: the C controller returned a nonzero status.
- `fall`: the pendulum reached the configured balance-failure angle.
- `incomplete`: control failed to advance time normally.

Provisional recovery criteria: absolute position <= 0.02 m, speed <= 0.03 m/s,
lean <= 0.5 degrees, lean rate <= 2 deg/s, continuously over the **final one
second**. They are *test thresholds*, not yet approved capstone requirements.
The separate `settling_time_s` column marks the **first complete one-second
in-tolerance interval**, which may occur before a later disturbance or
oscillation. Use `settled_1s` for the actual end-of-run acceptance flag.
`peak_opposite_lean_deg` measures worst lean across the upright position,
not position overshoot. `saturated_sample_fraction` measures allocator
saturation flags over completed modeled control intervals.

For a quick inspection of one condition, run this from the repo root:

```powershell
py -3 pc-sim/controller_sweep.py --angles 11 --voltages 12 --duration 10 --trace-dir pc-sim/results/traces
```

For an asymmetric test: `--angles -11 11 --voltages 8 12`. The Python CLI
supports `--policies auto_stop warn_only balance_aware`, `--output PATH`,
and `--trace-dir PATH`. Without a trace directory, only the concise summary
CSV is written. With one, a **per-step** CSV is saved for each case.
The suite does not tune gains automatically: it establishes a reproducible
baseline before any optimization. Its outcomes are PC-model results, **not
proof of stable hardware operation or validated winding-current protection**.

Validate the new runner on a Windows machine with the required C++ Build Tools:

```powershell
py -3 -m unittest discover -s pc-sim -p "test_controller_sweep.py" -v
```

The batch runner uses its compiled source fingerprint; run it again after
merging and pulling controller changes. No STM32 reflashing is necessary for
PC-only testing.

## Next engineering step: explain why modes differ

To **compare the motor force, balancing response, and braking estimates over
time**, double-click **RUN_CONTROLLER_COMPARISON.cmd** at the repository root.
The default experiment starts at **+11 degrees and 12 V** and runs Modes
A/B/C under identical initial conditions, for at most 10 simulated seconds.
It uses the same compiled C controller and Python nonlinear plant as the
dashboard. No motor/STM32 connection is opened and nothing is uploaded.

It creates **pc-sim/results/comparison/** containing:

- **comparison.html** — open in your browser. Eight overlaid graphs show
  pendulum lean, rover speed, requested and delivered force, modeled commanded
  current, hypothetical zero-PWM brake current, force clipping, and Mode C
  assist. Traces stop at each experiment's actual balance termination.
- **comparison_summary.csv** — one summary row for each selected mode.
- **auto_stop_trace.csv**, **warn_only_trace.csv**, and
  **balance_aware_trace.csv** — detailed 100 Hz CSV logs including the
  signed force shortfall, fractional modeled current utilization, modeled
  brake-current guideline comparison, and Mode C correction.

To change the initial conditions, use a PowerShell or VS Code terminal at
the repository root:

```powershell
py -3 pc-sim/compare_controllers.py --angle 15 --voltage 12
py -3 pc-sim/compare_controllers.py --angle -11 --voltage 9 --policies warn_only balance_aware
```

Or from the launcher: `.\RUN_CONTROLLER_COMPARISON.cmd --angle 11 --voltage 12`.
The generator uses only the Python standard library; **no Matplotlib or
extra pip packages** are required. It overwrites files in the chosen
comparison output directory each run. Use `--output-dir PATH` to preserve
separate conditions, for example `--output-dir pc-sim/results/comparison_15deg`.

**How to interpret the graphs:**

1. Compare the signed pendulum angle and rover speed to see whether the
   controller arrests the fall and how much opposite lean it creates.
2. Compare `requested_force_N` to `limited_force_N`. A gap means the
   allocator could not deliver the full force requested by the C controller.
   The shortfall plot is the absolute difference; it does **not** uniquely
   identify which physical constraint was active.
3. Check modeled current against the **1.375 A command guideline**. This
   is **not measured current**, and the model's sampled current can differ
   from the command during motion between controller updates.
4. The zero-PWM brake-current curve uses `|Ke * wheel_speed / R|`.
   It is a **hypothetical** estimate calculated at each sample speed,
   whether or not zero-PWM braking is actually applied. Exceeding 1.375 A
   is a diagnostic **guideline crossing, not confirmed motor damage**.
5. The Mode C assist plot shows its additional speed-opposing request.
   Correlate it with angle and force shortfall before concluding it helps.

The original `RUN_CONTROLLER_SWEEP.cmd` remains available for broad
150-case testing. Its optional `--trace-dir` export now also includes
force-shortfall and braking-guideline diagnostics. The comparison graphs are
a **diagnostic tool, not an approved hardware protection strategy**.
No LQR gains, motor electrical limits, or firmware were changed by this step.

## Change your controller

Edit **../shared/rover_config.h** for LQR gains, sample period, motor constants, and PWM/current constraints. Available force is calculated; there is no additional active 10 N cap. The gain order is position, velocity, lean angle, lean rate, in SI units. The modeled current ceiling is 25% of 5.5 A = 1.375 A per motor. PWM has only its physical 100% ceiling; allowable duty is calculated from current, speed/back EMF and supply voltage. This is not measured-current regulation.

Edit **../review/lqr-spi-package/firmware/rover_control.c** for the controller calculations. This is the actual C source compiled by this simulator, not a JavaScript imitation. Save, press **Rebuild C controller**, then **Run controller**. Source edits automatically pause simulation; a failed build cannot silently resume the old controller. Rebuilding resets the simulated state.

These C sources and their headers, including shared/rover_config.h, are watched. Changes to Python or the browser page require closing and relaunching the app. The separate copies outside this repository are not used.

## What is the lqr-spi-package?

It is a **firmware integration kit**: controller calculations, encoder processing, BMI088 SPI support, and motor-output integration examples. It is not automatically installed on your board. Your existing `Microcontroller/encoder_test` firmware remains separate.

For now, use only its controller calculations through this simulator. Later, the board integration connects measured encoder/IMU states to those calculations and sends the resulting commands to timer PWM outputs. Do not copy the whole kit over your STM32 project. PC parameter changes do not automatically change or flash the board.

## What runs where?

`C controller -> motor voltages/PWM -> Python rover physics -> ideal position/velocity/lean -> C controller`

The browser draws that live state and displays the requested force, modeled force, and signed PWM. It does not compute LQR. Negative PWM means the opposite motor direction. Encoder counts are inferred from simulated travel; they are not sensor measurements.

The physics uses the nominal MATLAB model: 5 kg chassis, 2 kg pendulum, 0.875 m center-of-mass distance, 5/3 kg m² pendulum inertia about the pivot, 97 mm wheels, and four motors. These are assumptions to validate against your built rover. The model includes motor back EMF and voltage held between controller samples. Estimated current is displayed; it is not hardware current protection.

This tests the reusable C LQR and force-to-PWM calculations. It does not test BMI088 SPI communication, encoder quantization, sensor estimation, slip, motor-driver switching, or STM32 interrupt timing. PC pacing targets wall-clock speed; it is not hard real time. A large scheduling delay or disconnected browser pauses the simulation. Plots show the last 15 seconds; CSV retains up to 6,000 displayed samples (typically about five minutes at 20 Hz).

## Setup and troubleshooting

Windows x64, Python 3.10+, and Visual Studio C++ build tools are required. No Python packages or internet connection are needed at runtime. Both runtimes were found on the development PC. The launcher also recognizes its bundled Codex Python as a fallback.

- Keep the entire repository folder structure: the simulator builds the C files in `review/lqr-spi-package/firmware`.
- If the compiler is missing, install Visual Studio Build Tools with the **Desktop development with C++** workload.
- If a build fails, read the browser message or `build/last-build.txt`, fix the source, and rebuild.
- The fixed tilt cutoff is disabled (max_angle_rad=0). Motion may continue after the pendulum falls; judge recovery by lean, lean rate, speed and travel, not by whether the run stopped. Other invalid-state, speed and allocation checks still apply.
- After updating server.py or plant.py, close the launcher terminal and reopen OPEN_ROVER_DASHBOARD.cmd; Rebuild C controller alone does not reload Python server code.
- Close the launcher terminal to stop the local server. Start the launcher again next time; opening `hardware-demo/web/index.html` directly will not run the simulator.

For checks, run `python -m unittest -v test_live_sim.py` from this folder. Build outputs remain in ignored `build/`.

## One dashboard, two sources

The root launcher serves `hardware-demo/web` through `pc-sim/server.py`. Use the mode selector to switch. Simulation never requests a serial port or transmits PWM; Hardware starts disconnected and does not substitute predicted travel when encoder samples disappear. Hardware pages need Python but do not compile the PC controller until Simulation is selected.

Simulation uses the existing compiled `rover_control.c`, its C force/voltage/PWM allocator, and the existing nonlinear Python motor/pendulum plant. JavaScript only adapts telemetry and draws it. Requested PWM is the C allocator's bounded output, not a second browser calculation. Last applied model PWM is the voltage held over the last simulated interval (identical to the requested duty in this ideal driver model). Pausing freezes that interval and its telemetry; it does not imply a physical output. Both side voltages, currents, requested PWM, limited/requested force, predicted wheel force, lean, acceleration, and encoder-equivalent counts are shown. Physical output is explicitly None.

Simulation disturbances act on the chassis; Hardware disturbances act at the virtual pendulum center of mass. These are different experiments, labeled in the page. Force/current are predictions, not sensor readings. Hardware supply voltage is entered, not measured. Hardware's existing protocol reports applied left PWM and estimated left current; unreported requested/right values remain labeled unavailable.

Additional checks from the repository root:

```text
python -m unittest discover -s pc-sim -v
python hardware-demo/tests/run_host_tests.py
node hardware-demo/tests/test_model.mjs
node --experimental-vm-modules hardware-demo/tests/test_dashboard.mjs
```

The HTTP test starts a temporary loopback server. Dashboard interaction tests use a mock DOM/serial input, not a physical board or browser bench test.

## Current and stopping diagnostics

See [failed-run analysis and driver behavior](../docs/MDD20A_CURRENT_AND_STOP.md).
MDD20A zero PWM means brake, not coast. The 1.375 A shared value constrains the
modeled command; it is not hardware current regulation. Simulation now preserves
the last applied sample at a fault and separately reports the zero-PWM braking
estimate, interval/run current peaks and limit violations. Measured current is
unavailable without a sensor. Restart the launcher and refresh the page to load
these Python/dashboard changes; Rebuild C alone does not reload the server.

## Model-based normal stopping (no added sensor)

Both modes now support a separate **Slow & stop** action. **STOP / PAUSE** remains
immediate. The physical output allocator uses real encoder speed even in Ideal
mode. See [behavior, shared settings and validation](../docs/MODEL_BASED_NORMAL_STOP.md).
Restart the launcher for PC changes; flash is separate for the board. This improves
normal stopping estimates but is not guaranteed hardware current protection.

## Motion after controller shutdown

PC Simulation continues the fall and modeled zero-PWM braking after balancing
ends. At floor contact it uses a non-bouncing, frictionless sliding-tip model,
not a full collision simulator. Geometry and limitations are documented in
../docs/FEEDBACK_MODE_VALIDATION.md. Pause freezes the view explicitly; Reset
starts a new controlled run. Restart the launcher and refresh the page to load
this Python change; Rebuild C alone is insufficient. STM32 behavior is unchanged.

## Compare automatic slowdown against warning-only balancing

The **Simulation voltage-headroom policy** selector is available only in PC
Simulation. Stop/pause the run before changing the selector; a policy change
resets simulation state and the experiment must be started again.

- **Automatic slowdown (existing behavior, default):** at the shared
  voltage-headroom threshold, disengage LQR and initiate the model-based normal
  stop. This is intentionally conservative about high motor speed but can
  cause an otherwise recoverable lean to fall.
- **Warning only — continue balancing (diagnostic):** log the identical
  threshold crossing without changing the C LQR/force-to-PWM allocation.
  The same 1.375 A nominal model-command limit, voltage feasibility test,
  physical duty ceiling and 90-degree failed-balance boundary remain active.
  This mode **does not** remove the possibility of an infeasible-voltage fault,
  excessive between-sample current or zero-PWM braking current. It is not a
  safe hardware mode and is never sent to the STM32.

For a fair A/B comparison, hold starting lean, supply voltage, model and
disturbance constant. Use **Apply & reset** and **Run controller** for each
policy. The dashboard displays the threshold event and includes
`headroom_policy`, `headroom_warning`, `headroom_warning_time_s` and
`headroom_warning_speed_m_s` in newly exported simulation CSVs. The compact
**Event log** alongside the status message retains up to 60 distinct recent
messages with wall-clock timestamps. **Clear** empties that display.

Restart OPEN_ROVER_DASHBOARD.cmd after pulling Python or dashboard changes.
These policies compare model outcomes; neither guarantees motor current stays
below 1.375 A in actual hardware. Hardware firmware is deliberately unchanged
by this diagnostic selector.

## Experimental Mode C — balance-aware slowdown (simulation only)

**Mode C** preserves active LQR balancing rather than switching to a braking
state at the conservative headroom warning. It adds a *gradual velocity-opposing
force request* by changing the position reference supplied to the same compiled
C LQR. It does **not** bypass the existing motor/current/voltage allocator.

The assist begins when estimated rover speed exceeds 70% of the voltage-headroom
warning speed, with a signed requested correction based on 40 N per (m/s) of
excess speed, capped at 20 N before tilt gating. It smoothly ramps with a
0.15 s time constant. The request fades linearly to zero if |lean| reaches
12 degrees or |angular rate| reaches 120 degrees/s, prioritizing balancing.
The constants are experimental design parameters and have not been tuned
or shown to stabilize the rover.

The dashboard displays Mode C assist magnitude and activation status and
exports `balance_assist_force_N` and `balance_assist_active` in CSV. Compare
positive/negative 5, 11, and 15 degree tests with identical supply settings.
Check angle recovery, wheel speed, current estimates and voltage feasibility.
A successful balance is not guaranteed. Falling, allocator faults, post-control
braking and real-driver risks remain modeled as before. **Do not use this mode
on the STM32 or infer physical electrical safety from it.**
