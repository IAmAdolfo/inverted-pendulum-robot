# Implementing your rover controller

## 1. What the controller sends to the motors

Your states are `[position_m, velocity_m_s, pendulum_angle_rad, pendulum_rate_rad_s]`. Positive position is forward; positive angle leans forward; zero angle is upright. Use the SAME conventions in MATLAB, encoders, IMU, and motor wiring.

The existing LQR computes a total requested horizontal force:

`F_requested = -K * (state - reference)`

It does not request RPM. Wheels rotate as the result of applied voltage, load, and feedback. The balance loop adjusts force repeatedly to control rover motion and pendulum lean. Adding an arbitrary wheel-speed PID underneath this force-designed LQR changes the actuator dynamics and requires a new model.

For four equally loaded motors with wheel radius r = 0.0485 m:

1. Per-motor wheel torque: `tau = F / 4 * r`.
2. Output-shaft angular speed on each side: `w = side_velocity / r`.
3. Model current: `I = (tau + b*w) / Kt`.
4. Model voltage: `V = R*I + Ke*w`.
5. Signed duty: `d = V / measured_battery_voltage`.
6. The sign of **voltage**, after mounting correction, controls DIR. Duty magnitude controls PWM compare.

The gearbox is already included in your model's Kt, Ke, b and output speed. Do not multiply by 30 again in these equations.

For example, a 10 N total request at zero speed produces about 0.12125 Nm and 0.486 A per motor in the model. At 11.1 V that is about 9.55% duty. At nonzero speed, back EMF changes the required duty. A negative force at positive speed does not always require negative voltage: it can require a lower positive voltage that produces braking current.

### What "available force" means here

For each side, with `Vmax = battery * max_duty`, the estimated feasible current interval is:

`I_low = max(-I_limit, (-Vmax - Ke*w)/R)`

`I_high = min(+I_limit, (+Vmax - Ke*w)/R)`

The code translates each side's current interval to a total-force interval, intersects the intervals, and limits the LQR force to that common interval. This preserves equal requested torque per motor rather than silently saturating one side. It also applies your configured total-force cap.

If no interval exists (for example excessive back EMF for the allowed voltage and current), the code reports a fault. A zero-PWM shutdown is not a guarantee of zero physical current at speed: the bridge/motor can brake or regenerate. Resolve battery absorption and stop behavior with the real driver and supply.

There is no traction estimator or measured force feedback. Current sharing between the two parallel motors on each channel is assumed equal; real motors can differ. The driver gives both motors the same voltage and cannot regulate their individual torque or speed independently. A current sensor measuring a channel sees the sum, not each motor's current.

## 2. Review MATLAB before copying firmware

Keep this package outside your repository while reviewing. In MATLAB, add ONLY the package `matlab` folder, your repo root, and your repo `model` folder to the path. Do not use `genpath` on your repo; it includes conflicting legacy functions.

Run the included demonstration:

```matlab
addpath('C:/your/path/lqr-spi-package/matlab');
run_review_demo('C:/your/path/inverted-pendulum-robot');
```

The generated header is placed in `demo-output/rover_parameters.h`. It does not overwrite the firmware placeholder. The demo explicitly selects Pololu 4752 because `rover_setup` itself otherwise defaults to goBILDA.

For your selected design, use the EXACT `setup` and `K` from its saved run rather than recalculating a different nominal gain. Your repository's `runs/run_*.mat` records should be inspected with `whos -file` to identify the saved structure. Pass the selected setup and K explicitly:

```matlab
% s and K must be the selected, reviewed setup and gain.
% Below are EXAMPLE test limits, not approved balance limits.
L = struct('motors',[2 2], 'max_force_N',10, 'max_duty',0.25, ...
    'max_angle_rad',15*pi/180, 'battery_min_V',10, ...
    'battery_max_V',12.7, 'max_wheel_rad_s',50);
c = rover_export_config(s,K,L,'C:/your/output/rover_parameters.h');
result = simulate_voltage_hold(s,K,c);
```

Review the voltage-hold simulation before enabling hardware. The previous current-hold simulation assumes an inner current regulator that this PWM feedforward implementation does not have. The new simulation uses the original nonlinear mechanics and recomputes current continuously from the held voltage as wheel speed changes. It reports, rather than hides, any between-sample current-limit exceedance.

The 15 degree stop, 10 N cap, 25% duty cap, 10–12.7 V battery interval and 50 rad/s plausibility bound are explicit examples. The 1.375 A per-motor model current limit comes from your repository's provisional 25% stall-current assumption. None establishes hardware safety or successful balance. A duty cap that is suitable for a restrained motor test can be too weak to catch a pendulum.

`rover_export_config` always writes `hardware_reviewed=false`. Keep it that way through signal and shadow tests. It exports units and motor parameters together with gains to reduce mismatches.

## 3. Where each file goes

All paths below are relative to your repository's `Microcontroller/encoder_test` folder.

| Package file | Destination |
|---|---|
| `firmware/*.h` | `Core/Inc/` |
| `firmware/*.c` | `Core/Src/` |
| Your reviewed exported `rover_parameters.h` | Replace the placeholder in `Core/Inc/` |
| `vendor/bosch/*` | New folder `Drivers/BMI08x/`, retaining LICENSE |
| `main_insertions.c.txt` | Do not compile; copy its snippets into the specified USER CODE regions |
| `matlab/*` | Keep as review tools; not part of the STM32 build |
| `tests/*` | Host-only tests; never add to STM32 sources |

Add the source files and Bosch include directory to the top-level CMakeLists as shown in `main_insertions.c.txt`. Do not edit HAL/vendor drivers. The C standard remains C11; do not enable fast-math. Your generated Core/Inc path already exists.

## 4. CubeMX peripheral configuration

### Encoders

- Keep TIM2 channel 1/2 on PA0/PA1 in encoder TI12 mode. Preserve ARR = 4294967295, prescaler 0 and full quadrature counting. Your `.ioc` did not explicitly save this ARR: verify it before regeneration.
- Add a different encoder-capable timer with channel 1/2 for the other side. Select actual available pins in CubeMX, considering SPI/PWM/debug conflicts. The code reads ARR and supports 16-bit and 32-bit counter wrap.
- One A/B pair represents one motor encoder. This implementation uses one encoder per side; with two parallel motors per side it assumes the unsensed motor follows the same side speed. It does not independently monitor all four motors. If you want four encoders, add two more inputs and decide how to combine side measurements and detect disagreement.
- Verify divider levels and edge quality. Start without additional filter delay only if signals are clean; select a timer input filter from measured noise and maximum edge rate. At the nominal 330 RPM output speed, 1920 CPR is about 10,560 counts/s per encoder.
- Confirm both software signs so pushing the rover forward makes both accumulated positions increase. Do not use mirrored motor wiring as a reason to accept one negative speed.

### Motor PWM and DIR

- Use a PWM timer distinct from all encoder timers; two PWM channels on one timer can serve left/right driver channels.
- Use edge-aligned up-counting PWM mode 1, active high, initial pulse 0. Enable compare preload; disable one-pulse mode. Use normal PWM channels, not complementary CHxN outputs.
- With a verified timer clock of 170 MHz, PSC = 0 and ARR = 8499 give 20 kHz: `170000000/(1*8500)`. If the clock changes, recalculate. MDD20A supports input PWM up to 20 kHz.
- Code computes `CCR = round(abs(duty)*(ARR+1))`. A 50% request at ARR 8499 gives CCR 4250. Full duty gives CCR 8500; the adapter requires ARR < 65535.
- Configure two distinct push-pull direction GPIO outputs. Use board labels so their port/pin macros are clear. STM32 ground and driver signal ground must be common.
- During reset/startup, the physical PWM inputs must have a defined inactive level. Verify external pull-downs or driver input behavior, including what happens when HAL disables a timer channel. Zero PWM may brake rather than coast; inspect actual behavior.
- Scope frequency, duty, and direction before connecting a freely moving rover. Direction changes briefly stop the PWM channel before updating DIR; the bridge handles transistor deadtime. That short blank is not represented in the averaged simulation.

### BMI088 SPI

- Enable one SPI peripheral as master, full duplex, 8-bit, MSB first, software NSS, mode 0 (CPOL low/first edge) or mode 3 (CPOL high/second edge). Disable TI mode and CRC. Start near 1 MHz; calculate the prescaler from the actual SPI source clock and stay at or below 10 MHz. Verify the clock with a scope/logic analyzer.
- The accelerometer and gyro share SCK/MOSI/MISO but have independent active-low CS signals: CSB1 for acceleration and CSB2 for gyro. Configure both CS GPIOs as push-pull outputs initially HIGH. Never select both at once. Follow the actual breakout schematic for SDO1/SDO2 routing to MISO and its PS/interface strap (PS low selects SPI on the sensor); its regulator and level-shifter details are still unknown. Use 3.3 V-compatible logic. There are no I2C addresses in this SPI adapter. See the [Bosch datasheet, sections 3 and 6](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf).
- Put the actual SPI handle and separate CS port/pin macros in `rover_board_map.h`. Select available pins in CubeMX. PA5 is already the original LED pin: resolve that conflict before assigning SPI1 SCK there.
- Copy Bosch's `bmi08a.c`, `bmi08g.c`, `bmi08xa.c` and their three headers. Do not compile the anymotion/MM variants or COINES example code. Enable the HAL SPI module by generating SPI in CubeMX.
- The adapter performs chip identification, reset, Bosch configuration upload, power setup and measurement setup. It uses ±6 g acceleration and ±500 deg/s gyro at 200 Hz, with gyro bandwidth 64 Hz. These initial settings need dynamic validation.
- Data-ready status is polled. Sensor INT1 and INT3 are configured as active-high outputs following Bosch's example; they can remain unconnected. Do not drive these lines from STM32 outputs. The STM32 does not need EXTI for this polling version.
- `rover_board_make` performs blocking initialization only while motors are off. `rover_board_poll` performs bounded SPI reads outside the controller, roughly every 5 ms. Transport errors invalidate data. If an SPI stall delays the control loop beyond its limit, the controller faults on its next poll.
- Acquisition uses sequential reads, not Bosch hardware data synchronization. Timestamps represent acquisition time; sample-period age and sensor filter delay are additional. This is not a hardware-synchronized sensor fusion implementation.
- Bosch sets the register read bit and handles the accelerometer's extra dummy byte. Our transport discards only the address-phase response; it preserves the accel dummy for Bosch to remove. Accel XYZ reads occupy 8 wire bytes; gyro XYZ reads occupy 7. CS stays low through each complete transaction and is released even after a timeout. Bosch initialization performs accel SPI selection again after reset.
- Keep this SPI bus under one main-loop owner. The adapter uses blocking 2 ms timeouts per HAL transaction, not DMA. Measure normal and fault-path timing against the control deadline; a stall can cause a latched fault on the next poll.

## 5. Sensor calibration and what the encoder number means

At 1920 counts per wheel revolution and 0.097 m diameter:

`meters_per_count = pi*0.097/1920 = 0.0001587158796`

Position accumulates signed count changes. Velocity is distance change divided by elapsed time. One count in a 10 ms window corresponds to about 0.01587 m/s, so low-speed measurements will be quantized. No hidden velocity filter is included; if you add one, include its lag in simulation.

The code's modular difference handles forward/reverse wrap without unsafe unsigned-to-signed casts. Motion between reads must be less than half a timer range. Speed plausibility checks reject large jumps but cannot distinguish a physically stationary wheel from a disconnected encoder stuck at one count. Add actuator/sensor consistency diagnostics during hardware validation.

Hand-turn each wheel one revolution: expect magnitude 1920 counts and about 0.304735 m inferred rolling travel. This is the travel it would make on the ground without slipping, not actual motion when a wheel is lifted. Calibrate effective circumference over a measured ground distance under rover load because soft rubber compresses.

For the BMI088, define forward, up and pitch axes/signs in `rover_board_map.h`. With sensor X forward and Z up, pitch uses Y, but YOUR board's mounting must be measured. The estimator uses `atan2(-forward_accel, up_accel)` and integrates the mapped gyro pitch rate. A forward hand tilt should give positive angle and positive rate while moving forward into the tilt.

Hold the pendulum physically upright and stationary during startup. The estimator collects 400 new stationary samples (about 2 seconds at 200 Hz) to estimate gyro bias and upright offset. Movement resets calibration. It does not know whether a stationary mount is truly vertical; check mechanically. Recalibration requires deliberate reinitialization while disarmed.

The complementary estimator is a starting implementation. Horizontal acceleration and the pendulum's own rotational acceleration can contaminate accelerometer tilt even when acceleration magnitude is near g. The norm gate reduces some errors but does not solve them. The simulation presently receives true states and does not validate this estimator. Use measured recordings and known-angle tests before closed-loop trials; consider pivot-angle sensing or an acceleration-aware observer if needed.

## 6. Board callbacks still requiring your wiring

Fill `rover_board_map.h`, then set its `ROVER_BOARD_BOUND` and `ROVER_IMU_BOUND` to 1. The exact timer handles, direction pins, SPI chip-selects and mounting are not guessed.

In `rover_board.c`, replace:

- `read_battery`: return the measured bus voltage and its acquisition timestamp. Use your actual ADC/divider calibration or a documented, measured bench-supply setup. Do not label a fixed nominal 11.1 V as a fresh battery measurement.
- `stop_requested`: return the actual stop/driver-fault state. The supplied function returns true deliberately.

The BMI088 `read_imu` callback is already wired when `ROVER_IMU_BOUND=1`; it remains false until sensor initialization and calibration succeed. No additional imaginary IMU values are needed.

## 7. Control timing, arming and stopping

The current integration uses HAL's millisecond clock with a phase reset at each actual update, targeting the exported 10 ms period. It is a cooperative main-loop scheduler, not a hard-real-time timer interrupt. The loop must remain nonblocking except for bounded sensor polling. No `HAL_Delay(10)` or blocking serial printing belongs in the loop. Log at a lower rate with DMA/buffering.

The core checks elapsed time against ±20% of the selected sample period. The adapter faults on overdue control polls and if sensor snapshot callbacks take over 1 ms. Those are initial timing choices to verify on the actual board. For stronger guarantees, use a dedicated periodic timer/event and budget the whole pipeline, including SPI, rather than moving blocking SPI calls into an ISR.

Startup is disarmed. Valid state calculations can be inspected without PWM. Arming requires:

- Reviewed exported configuration with `hardware_reviewed=true`.
- Filled hardware mappings and valid calibrated sensor snapshots.
- At least 10 good frames, near-upright angle, low speed and angular rate.
- No stop/fault request and an explicit operator arm action.

Arming captures the current rover position as its stationary reference. Tilt, stale sensor data, invalid values, timing errors and infeasible actuator commands latch a fault while armed. External stop and deadline faults also latch while disarmed. Faults never automatically rearm.

Calling `rover_app_fault` zeroes compare values and stops PWM channels. Call it before the existing Error_Handler disables interrupts. This cannot cover CPU lockup, power loss or a fault before software executes: add an independent watchdog and an electrical stop arrangement that removes motor drive. A debugger halt can leave hardware PWM running. Do not use debugger pause as a stop mechanism.

## 8. Verification order

1. Run `test_review_package(repo_root)` with a supported MATLAB host C compiler. Review the simulation results, including failures, rather than only checking that code compiles.
2. Generate STM32 peripherals and build all sources with the ARM toolchain. Check flash/RAM/stack usage; Bosch code uses stack arrays. No final ARM build has been performed here.
3. Motor power disconnected: verify encoder count signs, rollover, known travel, sensor IDs, IMU units/calibration/tilt, battery reading, timing and stop input.
4. Inspect `rover.command` in disarmed shadow mode with real measurements. Compare selected logged frames against `force_to_pwm` and the LQR in MATLAB.
5. With the mechanism restrained/wheels clear, verify zero PWM, low-duty commands, voltage polarity, current and mechanical direction on each side. Determine real driver zero-command/braking behavior and model mismatch.
6. Revisit the voltage-hold model using measured response, sensor delay, effective wheel diameter and actuator limits. Do not assume higher PWM is the correct fix for every recovery failure.
7. Only then perform supported, small-angle balance trials with a real stop control. Expand conditions gradually based on logs.

Log: time/dt, raw/delta counts, both wheel speeds, p/v/theta/omega, requested and limited force, feasible force bounds, predicted currents, battery voltage, both voltages/duties, saturation, arming and fault status. The estimated force/current fields are model outputs, not measurements.
