# Unified dashboard validation — 2026-11-02

Scope: common `hardware-demo/web` dashboard, simulation adapter/API, launchers and documentation. Shared controller, nonlinear plant and hardware firmware source are unchanged. `DEMO_MOTOR_ALLOWED` remains 0.

Passed on Windows x64:

- `python -m unittest discover -s pc-sim -v`: 5 tests. Compiled C recovery, continuous duration, tilt stop, invalid inputs, changed-source detection/rebuild/failure; shared HTTP page/assets in both modes, loopback Host guard, session-token protection, force controls and predicted telemetry.
- `python hardware-demo/tests/run_host_tests.py`: C host tests with motor permission compiled as both 0 and 1. Protocol, count wrap, interlocks, command freshness, bounded pulses and faults.
- `node hardware-demo/tests/test_model.mjs`: C/JS packet compatibility, CRC/resynchronization, pendulum forcing and gap handling.
- `node --experimental-vm-modules hardware-demo/tests/test_dashboard.mjs`: mock-DOM interaction tests for simulation Run/Pause, predictions, no automatic serial, disconnected hardware, encoder-authoritative samples, arm checks, telemetry-gap STOP, mode switching and clearing disconnected values.
- `git diff --check`: clean.

Limitations: the STM32 build script was attempted but the environment could not find `arm-none-eabi-gcc`; no fresh target binary was built. Host C tests are not target timing validation. No physical STM32, motor, encoder, driver, power supply or IMU was connected or tested. No physical closed-loop stability or current protection is claimed. Browser rendering/real Web Serial interaction still needs a manual Chrome/Edge check; the JavaScript interaction tests use mocks.

Manual follow-up: launch `OPEN_ROVER_DASHBOARD.cmd`, Run/Reset/apply forces in Simulation, then switch to Hardware and verify disconnected controls. With the motor power off and monitor-only firmware, connect and rotate the encoder manually. Follow the existing hardware commissioning guide before any powered motor run.
