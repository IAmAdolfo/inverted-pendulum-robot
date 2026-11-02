# Inverted-pendulum rover — controls subsystem

Texas A&M capstone: LQR control, motor commands, encoder feedback, and simulation for an inverted-pendulum rover.

**Unified dashboard:** double-click **OPEN_ROVER_DASHBOARD.cmd** in the repository root. It starts in **Simulation**; select **Hardware** in the dashboard when you want to connect the STM32. Switching stops/pauses the current session and opens the other mode disconnected.

The older `pc-sim/START_LIVE_SIM.cmd` and `hardware-demo/OPEN_ENCODER_DEMO.cmd` remain compatibility shortcuts for Simulation and Hardware respectively. Both open the same dashboard; new instructions and shortcuts should use `OPEN_ROVER_DASHBOARD.cmd`.

**Hardware workflow: [encoder-driven motor + virtual pendulum](hardware-demo/README.md).** The NUCLEO-G431RB runs the C controller and drives a motor through the MDD20A. Real encoder readings determine the displayed rover movement; the PC simulates the pendulum in place of a physical IMU.

## Start with one workflow

| What you want to do | Open this | Hardware needed? |
|---|---|---|
| Demo the real motor, encoder, and STM32 controller | **[Hardware demo guide](hardware-demo/README.md)** | NUCLEO-G431RB, motor/encoder, MDD20A, supply |
| Try the C controller against a simulated rover on your PC | [PC simulator guide](pc-sim/README.md) | No |
| Design gains, sweep parameters, and compare experiments | [MATLAB lab guide](matlab/README.md) | No |
| Integrate the physical BMI088 over SPI later | [SPI integration reference](review/README.md) | Full rover setup, when ready |

For the hardware demo, begin with **motor power off and monitor-only firmware**. Turn the shaft by hand and verify that the visualized travel follows the encoder. The hardware guide then walks through direction checks and enabling one motor. Do not start by copying the entire SPI package into your STM32 project.

## Repository map

```text
hardware-demo/    Current encoder-driven STM32 + motor demonstration
pc-sim/           PC-only simulator that compiles the shared C controller
matlab/           MATLAB lab scripts, models, tests, examples, and legacy originals
Microcontroller/  Original STM32 encoder-test project and its ST drivers
review/           Shared C controller and full-rover SPI integration reference
visualizer/       Earlier standalone visualizer; no hardware connection
docs/             Detailed code guide, repository map, and verification records
```

The two live demos reuse [rover_control.c](review/lqr-spi-package/firmware/rover_control.c). The hardware demo's settings are in [demo_config.h](hardware-demo/firmware/demo_config.h); the PC-only simulator uses [controller_parameters.h](pc-sim/controller_parameters.h). Changing one settings file does not automatically update the other. Firmware changes must be rebuilt and flashed to affect the board.

## Validation status

The hardware demo has passed STM32 compilation and software tests; **physical motor operation and closed-loop stability still require bench validation**. The original encoder-test project remains separate and unchanged. Simulated or modeled force/current values are not physical measurements.

See [the repository map](docs/REPOSITORY_MAP.md) for file locations, [the code guide](docs/CODE_GUIDE.md) for explanations, and each demo's README for its checks and limitations. The [older MATLAB verification record](docs/VERIFICATION.md) is historical evidence, not hardware validation.
