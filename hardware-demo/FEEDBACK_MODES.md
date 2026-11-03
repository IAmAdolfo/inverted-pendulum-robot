# Board controller with selectable feedback

Use OPEN_ROVER_DASHBOARD.cmd from controls_lab. Select **STM32**, then choose:

- **Encoder:** real counts determine travel and filtered speed; the STM32 uses
  derived base acceleration to update the virtual pendulum and runs LQR.
- **Ideal:** the STM32 predicts full-rover travel, speed, lean and lean rate with
  a nonlinear model and runs LQR on that state. The physical motor receives the
  command but its measured movement does not correct the ideal model.

One physical Pololu 4752 is driven on MDD20A channel 1: D9/PC7 = TIM3 CH2 PWM,
D8/PA9 = direction. Four modeled motors represent the full rover. A free-running
bench motor is not the full rover load and need not track the ideal wheel speed.
Measured travel/speed and raw encoder count remain separately visible.

Choose initial lean and supply voltage, connect the STM32 and check commissioning
conditions, then explicitly Run. Reset stops first and establishes a new origin.
Stop before changing feedback; changing the selector clears commissioning and
requires a new Run. Physical position is never erased on the board.
Force and shaft torque are estimates, not sensor readings. Voltage is commanded
PWM times the entered supply voltage, not a measured terminal voltage.

## Shared controller settings

Edit **shared/rover_config.h** for gains, motor constants and independent limits.
Both board and PC profiles use the same initializer. The former arbitrary 10 N
cap is disabled. The C allocator derives feasible force from battery voltage,
PWM bound, back EMF, motor resistance, current ceiling, torque constant, drag and
wheel radius. PWM remains 25% as a commissioning bound. Modeled current remains
25% of the Pololu motor's 5.5 A stall extrapolation = 1.375 A per motor, based on
the manufacturer's general guidance, not a measured-current protection guarantee.
The supply's 1 A input-current limit is not the motor winding-current limit.

PC Rebuild notices edits to the shared header. Board settings only change after
rebuilding and flashing. Changing gains/limits for simulation therefore changes
the source for the NEXT board build; it never changes an already flashed board.

## Build without flashing

From hardware-demo run PowerShell with build.ps1 -Profile monitor, scope, or
controller. For example:

    powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1 -Profile controller

Outputs are in build/monitor, build/scope and build/controller respectively.
Monitor is the default. Scope only permits bounded 10% / 200 ms jog commands.
Controller permits the two controller modes (ideal physical motion is open-loop).
The dashboard disables Run when connected to older pulse-only firmware.
Build does not flash or start motors.

## Bench status

The controller profile was flashed and eight powered direction-check pulses passed
on 2026-11-03. The user also reported successful dashboard operation. See
../docs/FEEDBACK_MODE_VALIDATION.md for results and remaining checks. The original
intermittent reverse-pulse cause remains unresolved. Before further powered
controller run, compare positive/negative PWM bursts, DIR levels, serial faults,
encoder direction and supply behavior. Verify that STOP, communication loss and
the blue button stop output. Measure the 10 ms tick timing and UART load on the
actual board. No physical controller stability or timing validation is claimed.
Keep motor supply off for any flash and first verify outputs with the scope.

The no-board **Simulation** mode remains available; it uses compiled C LQR plus
the existing Python plant and never opens serial or sends physical PWM. Its force
disturbance acts on the chassis; the STM32 modes apply virtual force at pendulum
COM, so disturbance comparisons are different experiments.

Motor reference: https://www.pololu.com/product/4752 (12 V, 5.5 A stall extrapolation; manufacturer recommends generally staying at or below 25% stall current).
