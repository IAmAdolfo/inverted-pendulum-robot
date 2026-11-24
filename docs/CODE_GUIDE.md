# Reading the rover repository

See the [repository map](REPOSITORY_MAP.md) for the current folder layout. All
MATLAB paths in the MATLAB/model/legacy sections below are relative to `matlab/`.
Firmware and review-package paths are relative to the repository root.

The comments explain purpose, units, data flow and model assumptions. They do
not change controller gains, equations, pins, timing, arming or motor outputs.
Project MATLAB, custom C headers/sources, host tests and simulator functions
have inline explanations. CubeMX application explanations stay inside its
`USER CODE` regions. Binary results, configuration formats and vendor code are
explained here instead of inserting invalid comments or editing dependencies.

## Start with the correct path

1. [Hardware demo](../hardware-demo/README.md): current encoder-driven motor demonstration.
2. [PC-only simulator](../pc-sim/README.md): run compiled C against simulated mechanics.
3. `matlab/START_HERE.m` and `matlab/lab_config.m`: choose a simulation experiment and criteria.
4. `matlab/model/rover_setup.m`: understand hardware assumptions and derived parameters.
5. `matlab/model/rover_plant.m` and `matlab/lab_gain.m`: connect the mechanics to the LQR gain.
6. `archive/review/lqr-spi-package/IMPLEMENTATION_GUIDE.md`: understand direct PWM drive.
7. `Microcontroller/encoder_test/Core/Src/main.c`: inspect the original encoder-only target.

The original STM32 target only reads one encoder counter. The separate
`hardware-demo/firmware/main.c` adds the new demo's control/communication adapter;
it requires a separate build and flash. The review package is
separate code awaiting manual integration; putting it on GitHub does not add it
to the STM32 build. The offline visualizer runs on the PC, not the robot.

## State and actuator conventions

| Quantity | Meaning |
|---|---|
| State 1 / `p` | Rover position, meters |
| State 2 / `v` | Rover velocity, meters/second |
| State 3 / `theta` | Pendulum lean from upright, radians |
| State 4 / `omega` | Pendulum angular rate, radians/second |
| `F = -K*(x-reference)` | Total requested horizontal force, newtons |
| Motor angular speed | Gearbox output/wheel speed, radians/second |
| Signed duty | Motor terminal voltage divided by battery voltage |

Positive lean is toward positive travel. Hardware signs depend on mounting and
wiring and must be checked independently. A counter becomes useful by taking
signed differences over time: at 1920 counts per revolution and 97 mm wheel
diameter, one count represents approximately 0.000158716 m of rolling travel.
Velocity is that travel divided by elapsed seconds. This assumes no slip.

## MATLAB lab files (`matlab/`)

| File | Role |
|---|---|
| `START_HERE.m` | Editable experiment launcher; currently selects noise |
| `lab_start.m` | Adds only active folders to the MATLAB search path |
| `lab_config.m` | Presets, sweep axes, criteria, random seed and output location |
| `lab_cases.m` | Cartesian combinations and deterministic case IDs |
| `lab_build.m` | Applies one row and rebuilds derived setup values |
| `lab_gain.m` | Continuous force-input LQR through the Hamiltonian/Riccati solution |
| `lab_run.m` | Runs cases and saves configuration, source snapshots and results |
| `lab_candidate.m` | Reuses the exact selected design and gain for robustness trials |
| `lab_metrics.m` | Settling, time-weighted current, travel and failure metrics |
| `lab_table.m` | Collects checkpoints into a table, retaining errors/pending cases |
| `lab_inspect.m` | Detailed plots for one saved run |
| `lab_plot.m` | Exact two-axis slice with filters for remaining axes |
| `lab_rank.m` | Groups designs across scenarios and ranks worst-case results |

`lab_run` compares source text when resuming an experiment. Even comment-only
changes cause old experiment snapshots to fail that check. Start a new output
folder with the commented code; existing result records remain available for
inspection. Do not remove the source check to combine different snapshots.

## Models, tests and legacy files

| File or group | Role |
|---|---|
| `model/rover_setup.m` | Input validation, mass/COM/inertia, wheel and driver calculations, Q/R |
| `model/rover_plant.m` | Linearization, nonlinear mechanics, motor/traction allocation, fall events |
| `model/motor_pololu4752.m` | Confirmed motor's effective output-shaft electrical/mechanical model |
| `model/motor_gobilda.m` | Alternative motor model; default of bare `rover_setup` calls |
| `model/digital_lqr_sim.m` | Sampled LQR with ideal current-target hold and optional synthetic noise/delay |
| `tests/test_lab.m` | Metrics, geometry, regression, resume and candidate-transfer checks |
| `tests/test_presets.m` | Short preset runs and reproducible synthetic noise/delay checks |
| `legacy/digital_lqr_sim.m` | Historical current-hold baseline used by regression tests |
| `legacy/motor_*.m`, `rover_plant.m`, `rover_setup.m` | Historical model copies, excluded from active path |
| `legacy/continuous_lqr_sim.m` | Earlier continuous force-cap experiment; expects a now-absent `F_max` field |
| `legacy/sample.m` | Self-contained early mechanics/LQR example with different assumptions |
| `legacy/controller.c` | Disabled force-feedback skeleton without sensing or PWM |

The active `lab_config` explicitly selects Pololu. Avoid `addpath(genpath(...))`:
duplicated legacy names can otherwise change which model MATLAB calls.

## STM32 encoder-test project

Paths in this table are relative to `Microcontroller/encoder_test/`.

| File or group | Role / editing guidance |
|---|---|
| `Core/Src/main.c` | Clock/peripheral initialization, TIM2 start and counter snapshot loop |
| `Core/Src/stm32g4xx_hal_msp.c` | TIM2 clock and PA0/PA1 AF1 routing; GPIO has no internal pulls |
| `Core/Src/stm32g4xx_it.c` | HAL tick, Nucleo button dispatch and fault handlers |
| `Core/Inc/main.h` | Application includes, error-handler declaration and generated pin labels |
| `Core/Inc/stm32g4xx_it.h` | Interrupt function declarations |
| `Core/Inc/stm32g4xx_hal_conf.h` | HAL modules and constants; SPI is not enabled in the original target |
| `Core/Inc/stm32g4xx_nucleo_conf.h` | Nucleo board features and button priority; vendor template |
| `Core/Src/syscalls.c`, `sysmem.c` | Generated C-library syscall and heap support, not controller logic |
| `Core/Src/system_stm32g4xx.c` | ST startup/system support; separate from application clock setup |
| `startup_stm32g431xx.s` | Reset startup and interrupt vector table |
| `STM32G431xx_FLASH.ld` | Linker placement of flash, RAM and sections |
| `CMakeLists.txt` | Project-owned source/include/library integration points |
| `cmake/stm32cubemx/CMakeLists.txt` | Generated HAL/BSP/MCU source definitions |
| `cmake/gcc-arm-none-eabi.cmake`, `starm-clang.cmake` | Compiler, target and linker toolchain selection |
| `CMakePresets.json` | Build configurations; JSON does not accept comments |
| `encoder_test.ioc` | CubeMX pin/clock/peripheral source configuration; edit using CubeMX |
| `.mxproject`, `.settings/*`, `.clangd` | Generated IDE/device/indexing metadata |
| `Drivers/BSP/*` | ST board support for LEDs, button and serial port |
| `Drivers/CMSIS/*` | Arm/ST core, device registers and startup definitions |
| `Drivers/STM32G4xx_HAL_Driver/*` | ST peripheral implementation; keep vendor sources intact |

## Separate SPI review package

Paths below are relative to `archive/review/lqr-spi-package/`.

| File or group | Role |
|---|---|
| `firmware/rover_control.c/.h` | Counter rollover, state feedback, feasible force and duty calculations |
| `firmware/rover_stm32.c/.h` | HAL snapshots, scheduling, explicit arming, fault latch and PWM/DIR |
| `firmware/rover_board.c/.h` | Board callbacks; battery/stop wiring still needs implementation |
| `firmware/rover_board_map.h` | Actual peripheral, pin and sign assignments go here |
| `firmware/rover_parameters.h` | Deliberately invalid placeholder until a reviewed export is supplied |
| `firmware/rover_bmi088.c/.h` | Bosch SPI callbacks, separate CS signals and scaled measurements |
| `firmware/rover_tilt.c/.h` | Upright calibration, gyro integration and complementary correction |
| `matlab/force_to_pwm.m` | Reference force/voltage/duty calculation matching the C core |
| `matlab/rover_export_config.m` | Exports selected gains, geometry and limits with arming disabled |
| `matlab/simulate_voltage_hold.m` | Nonlinear plant under sampled voltage; current changes between ticks |
| `matlab/run_review_demo.m` | Regenerates example parameters, traces and report |
| `matlab/compare_voltage_cases.m` | Five lean/actuator-envelope comparisons including failures |
| `matlab/test_review_package.m` | Host MEX build and 500 C/MATLAB comparisons |
| `tests/rover_mex.c` | MATLAB/native test gateway |
| `tests/stm32_adapter_test.c` | Fake HAL timer, GPIO and clock tests |
| `tests/bmi_adapter_test.c` | Mock Bosch/SPI framing, calibration and error-path tests |
| `tests/stubs/main.h` | Fake HAL declarations; never part of an STM32 build |
| `tests/native/main.c`, `mex.h` | PC entry point and minimal MATLAB API shim |
| `tests/run_native.cmd` | Builds/runs PC tests from a Visual Studio tools prompt |
| `vendor/bosch/*` | Pinned unmodified SensorAPI and license |
| `main_insertions.c.txt` | Reviewed snippets and destinations; not a standalone C source |

The original lab assumes ideal current regulation. The PWM review model holds
voltage and recomputes current from back EMF; the MDD20A does not implement the
ideal current loop assumed by the original simulations. The explicit example
duty cap is distinct from the model's provisional stall-current fraction.

## Visualizer, documents and result files

`archive/visualizer/rover-visualizer.html` bundles an offline browser wrapper, D3, the
rover equations and the controls. Added comments explain the authored command,
motor, integration, playback and chart functions. The bundled library/runtime
remain unchanged. Its displayed encoder counts are inferred from ideal travel;
they are not quantized sensor feedback or a connection to the robot.

README files and `VISUALIZER_GUIDE.md` explain operation; `VERIFICATION.md` and
the review package's test-result files record earlier validation scope. Existing
reports are not rewritten to imply fresh hardware tests.

CSV files are numeric data with headers, MAT files are MATLAB binary records,
and JSON files are structured settings/test results. They are left unchanged:
inserting source comments would corrupt their format or alter saved evidence.
This includes `matlab/examples/angle_results.csv` and `matlab/examples/example_experiment.mat`, and review
`demo-output/*`, `test-results*.txt` and `visualizer-test-results.json`.
`.gitignore` files control which generated outputs Git tracks; LICENSE files
state third-party terms and remain intact.
