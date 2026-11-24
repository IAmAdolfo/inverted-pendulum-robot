# Simulation-to-STM32 review package — SPI edition

This is a separate review package. Nothing has been inserted into your repository or flashed to your board.

Confirmed hardware: four Pololu 4752 motors, 97 mm wheels, one Cytron MDD20A with two parallel motors on each channel, and Bosch BMI088 over SPI. The two channels are assumed to drive the left and right sides. This package implements straight-line pendulum balance, not steering or navigation.

**Start with [IMPLEMENTATION_GUIDE.md](IMPLEMENTATION_GUIDE.md).** It explains the equations, each file's destination, CubeMX requirements, and the order of tests. [main_insertions.c.txt](main_insertions.c.txt) contains the exact integration snippets to review and copy.

## What is supplied

- `matlab/`: parameter export, a matching force-to-PWM reference, voltage-hold simulation, comparison runs, and C/MATLAB tests.
- `firmware/rover_control.*`: four-state LQR, 16/32-bit encoder rollover processing, force allocation, estimated current/voltage constraints, and signed PWM duty calculation.
- `firmware/rover_stm32.*`: HAL encoder reads, timed control polling, arming gate, fault latching, PWM compare values, and direction GPIO handling.
- `firmware/rover_bmi088.*`: SPI adapter using Bosch's official API; checks sensor initialization, scales raw data, and publishes fresh measurements.
- `firmware/rover_tilt.*`: stationary gyro-bias/upright calibration and a starting complementary tilt estimator.
- `firmware/rover_board.*`, `rover_board_map.h`: explicit wiring integration points. No guessed timer, GPIO, chip-select pins, or sensor mounting.
- `vendor/bosch/`: unmodified Bosch driver sources and BSD license.
- `demo-output/`: example gains/header, simulation data, and reports. This is a nominal demonstration, not your final selected hardware configuration.
- `test-results-spi.txt`: fresh native host C test output for this SPI edition.
- `test-results-matlab-spi.txt`: fresh MATLAB MEX tests, 500 C/MATLAB comparisons, and five voltage-hold cases.
- `VISUALIZER_GUIDE.md`: meanings of the interactive controls, model assumptions, and matching equations.
- `visualizer-test-results.json`: browser model comparison and interaction checks.

## What remains board-specific

The package deliberately cannot drive motors as delivered. You must fill in timer/pin mappings, the BMI088 SPI handle and two chip-select pins, its mounting axes/signs, a battery-voltage reading, and a stop input. `hardware_reviewed` remains false. The firmware parameter header is invalid until you replace it with an explicit MATLAB export.

The IMU driver is provided, but the exact breakout and mounting are unknown. The battery ADC circuit and stop switch wiring are also unknown; those two callbacks are left unimplemented rather than returning made-up measurements. Final pin choices belong in CubeMX and `rover_board_map.h`.

**Estimated force is not measured force.** The command converter uses a steady-state motor model, not current feedback. Its current bounds are predictions at each update, not hardware current protection. The MDD20A's own protection is not a per-motor 1.375 A regulator.

## Verification and limitations

Read `test-results-spi.txt` and `test-results-matlab-spi.txt` for this edition's completed runs. MATLAB initially failed to start in the restricted environment, then ran successfully outside it. Host compilation/tests exercise our controller, HAL adapter with simulated timers, and BMI088 adapter with a mocked Bosch API/transport. They do not verify electrical wiring or Bosch register transactions on hardware. The unmodified Bosch sources have not been compiled as part of a final ARM firmware image here. No STM32 hardware test or flashing was performed. The older `test-results.txt` is historical output from the earlier I2C package.

The voltage-hold comparison uses your repository's nominal 7 kg geometry and existing continuous-LQR design sampled at 100 Hz. A small 1 degree lean recovered in the example 25% duty / 10 N envelope; both signs of 5 degrees reached the 15 degree simulation stop under those caps. With a larger modeled actuator envelope, both signs of 5 degrees recovered in the ideal simulation. This does not validate those larger limits for hardware. See `demo-output/voltage_case_comparison.csv`.

The simulation does not yet model the provided IMU estimator, its calibration, sensor filtering/delay, encoder quantization, SPI timing, motor inductance, wheel slip, gearbox backlash, driver deadtime, or battery regeneration dynamics. Measured sensor and actuator behavior must be brought back into the model before treating gains as deployment-ready.

## Sources

- Your repository snapshot: `IAmAdolfo/inverted-pendulum-robot`, commit `ac5714639f2564b71e6edd14d11c676f5322fe97`.
- [Pololu 4752](https://www.pololu.com/product/4752): 30:1, 64 counts per rotor revolution with quadrature, 1920 per output revolution.
- [Cytron MDD20A](https://my.cytron.io/p-20amp-6v-30v-dc-motor-driver-2-channels): PWM/DIR, 3.3 V compatible input, PWM up to 20 kHz.
- [Bosch BMI088 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf).
- [Bosch BMI08x SensorAPI](https://github.com/boschsensortec/BMI08x_SensorAPI), pinned commit `c1ed227e7bb7da1fa600bbd4e5c82d0da1eb416a`; vendor files remain unmodified with their license.
