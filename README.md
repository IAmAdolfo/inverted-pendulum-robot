# Selectable board feedback and shared limits

See [the feedback mode guide](hardware-demo/FEEDBACK_MODES.md) for the new STM32 Ideal/Encoder selector, build profiles, and shared controller settings. The previously flashed pulse-only image cannot run these controller modes.

# Inverted-pendulum rover — controls subsystem

Texas A&M capstone: LQR control, motor commands, encoder feedback, and simulation for an inverted-pendulum rover.

**Unified dashboard:** double-click **OPEN_ROVER_DASHBOARD.cmd** in the repository root. It starts in **Simulation**; select **Hardware** in the dashboard when you want to connect the STM32. Switching stops/pauses the current session and opens the other mode disconnected.

Use this single launcher for both modes.

**Hardware workflow: [encoder-driven motor + virtual pendulum](hardware-demo/README.md).** The NUCLEO-G431RB runs the C controller and drives a motor through the MDD20A. Choose encoder-derived or ideal predicted rover state; the STM32 simulates the pendulum in place of a physical IMU.

## What features exist right now?

Read the **[Feature Inventory](docs/FEATURE_INVENTORY.md)** before deciding what to
test or code next. It lists every major control, simulation, hardware, sensor
and dashboard capability; how to run it; whether it is PC-only, available
in demo firmware, independently validated, or still planned; and what's
required for the finished four-motor rover. Update the inventory with every
future feature PR so new capabilities and their limitations aren't missed.

## Start with one workflow

| What you want to do | Open this | Hardware needed? |
|---|---|---|
| Demo the real motor, encoder, and STM32 controller | **[Hardware demo guide](hardware-demo/README.md)** | NUCLEO-G431RB, motor/encoder, MDD20A, supply |
| Try the C controller against a simulated rover on your PC | [PC simulator guide](pc-sim/README.md) | No |
| Design gains, sweep parameters, and compare experiments | [MATLAB lab guide](matlab/README.md) | No |
| Integrate the physical BMI088 over SPI later | [SPI integration reference](review/README.md) | Full rover setup, when ready |

For the hardware demo, begin with **motor power off and monitor-only firmware**. Do not force the gearbox by hand; use the bounded pulse procedure to verify encoder direction after the power/wiring checks. The hardware guide then walks through direction checks and enabling one motor. Do not start by copying the entire SPI package into your STM32 project.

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

The two live demos reuse [rover_control.c](review/lqr-spi-package/firmware/rover_control.c). Both use [shared/rover_config.h](shared/rover_config.h) for controller gains, motor constants and limits. Board-specific pin signs and pulse settings remain in demo_config.h. Firmware changes must be rebuilt and flashed to affect the board.

## Validation status

The hardware demo has passed STM32 compilation and software tests; **physical motor operation and closed-loop stability still require bench validation**. The original encoder-test project remains separate and unchanged. Simulated or modeled force/current values are not physical measurements.

See [the repository map](docs/REPOSITORY_MAP.md) for file locations, [the code guide](docs/CODE_GUIDE.md) for explanations, and each demo's README for its checks and limitations. The [older MATLAB verification record](docs/VERIFICATION.md) is historical evidence, not hardware validation.
