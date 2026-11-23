# Experimental unloaded-motor loaded-rover emulation (branch: unloaded-motor-emulation)

This branch adds a third **Hardware → State feedback** setting called
**Unloaded motor · emulate loaded rover motion**. It is separate from Ideal
and Encoder. The virtual coupled-rover model and LQR generate target wheel
position/velocity; a provisional onboard PI motor tracker adjusts PWM using
the *actual encoder*. The displayed virtual rover is a model prediction;
measured encoder travel and speed remain visible separately. The physical
motor's winding current and loaded mechanical torque are NOT reproduced.

**Do not flash or power-test this experimental firmware yet without validating
the new host tests, a successful MCU build, motor direction, a current-limited
bench supply and an independently accessible power cutoff.** These changes
were authored remotely and have not been compiled or bench validated. Model
current estimates do not enforce an actual physical current bound, and
MDD20A PWM=0 is braking.

For review and software-only validation from the repository root:

```powershell
git switch unloaded-motor-emulation
py -3 hardware-demo/tests/run_host_tests.py
node hardware-demo/tests/test_dashboard.mjs
node hardware-demo/tests/test_model.mjs
powershell -NoProfile -ExecutionPolicy Bypass -File .\hardware-demo\build.ps1 -Profile controller
```

The firmware advertises capability bit 64 in configuration and selects
protocol command mode 7 only when that capability is present. The provisional
motor tracker uses a model-derived current-voltage envelope and the shared
physical PWM ceiling (no arbitrary 20% duty cap), slews duty at 0.35/s when
feasible, and faults after
0.25 s of excessive tracking error (>0.25 m position or >0.50 m/s speed).
Those are uncalibrated preliminary values and do **not** ensure safe current
or stability. The STM32 retains heartbeat, encoder plausibility, physical
headroom stop, tilt cutoff, and USER button STOP logic.

---
# Mode C STM32 TA bench demonstration (one physical motor)

For the new **Mode C speed-opposing balance reference** and one-click
controller build (not flashing), follow **[MODE_C_DEMO.md](MODE_C_DEMO.md)**.
From the repository root run `BUILD_STM32_MODE_C_DEMO.cmd`. Use its
**controller** build output with STM32CubeProgrammer while **motor supply
is disconnected**. The existing encoder/virtual-pendulum demo remains
one motor on MDD20A channel 1; four motors, real IMU balancing and
trajectory tracking are *not* added by this bench change.

# Selectable board feedback and shared limits

See [the feedback mode guide](FEEDBACK_MODES.md) for the new STM32 Ideal/Encoder selector, build profiles, and shared controller settings. The previously flashed pulse-only image cannot run these controller modes.

# Unified dashboard: Hardware mode

Open **OPEN_ROVER_DASHBOARD.cmd** in the repository root, then select **Hardware** in the dashboard. Hardware starts disconnected. The mode selector switches to **Simulation** without a board. Switching away from Hardware requests STOP and disconnects; switching back requires a new explicit connection and commissioning checkbox. The board's independent freshness watchdog remains the fallback if the final STOP cannot be delivered.

The STM32 controller modes use additive Web Serial capability/state packets. Encoder mode uses real position/velocity; Ideal uses the board's predicted rover state. The STM32 computes the virtual pendulum, shared C LQR and PWM. It never replaces missing encoder data with simulation. `DEMO_MOTOR_ALLOWED` remains **0** by default, and no launcher flashes or arms the board. Serial connection does not prove motor power or encoder wiring is present; verify these with the commissioning procedure below.

The common server loads the PC compiler only on a Simulation request, so Hardware remains usable without host C build tools. Simulation requires the [PC prerequisites](../pc-sim/README.md). Keep the full repository structure. The root launcher prints the URL and records it in `pc-sim/build/url.txt`.

# Start here: your encoder-driven hardware demo

**Use this folder for the new demo.** The older `pc-sim` is the motor-free simulation; this page waits for a real STM32 and never invents encoder motion.

Your demonstration loop is:

**Motor encoder → measured wheel travel/speed → STM32 virtual pendulum → STM32 C LQR → PWM/direction → motor.**

The rover drawing follows the encoder even while the controller is stopped. The pendulum is virtual and evolves while Run is active. One stationary bench motor represents equivalent no-slip rover travel; it does not physically translate the bench. A timed force or wind acts at the virtual pendulum's center of mass. No physical IMU is needed.

## Do only this first

1. Keep motor-driver power disconnected. Build and flash the **monitor-only** demo described below.
2. Double-click **OPEN_ROVER_DASHBOARD.cmd** in the repository root. Open its page in desktop **Chrome or Edge**, then select **Hardware**. Leave the launcher window open.
3. Click **Connect STM32** and select the ST-LINK virtual COM port. Verify stopped telemetry. Do not force the gearbox by hand. Use the bounded pulse procedure below to check encoder motion, with the encoder's logic supply and common ground connected.

Stop here until counts, distance, and direction are correct. This proves the encoder-to-visualizer link before tuning LQR.

## Wiring for this exact demo

These are the demo's chosen pins, not a claim that your existing wires already use them. Use the board's MCU pin labels/ST Morpho pinout to locate them.

| Connection | Destination / function |
|---|---|
| Encoder A, through your divider | PA0, TIM2 CH1 |
| Encoder B, through your divider | PA1, TIM2 CH2 |
| Nucleo D9 / PC7 | MDD20A PWM1, TIM3 CH2 at 20 kHz |
| Nucleo D8 / PA9 | MDD20A DIR1 |
| STM32 GND | Driver signal GND and encoder ground; common supply reference |
| MDD20A M1A / M1B | The single bench motor's two power leads |
| DC supply + / − | Driver VB+ / VB−, respectively |
| Unused PWM2 and DIR2 | Ground; leave channel 2 motor terminals unused |
| ST-LINK USB connector | PC; default LPUART1 PA2/PA3 VCP routing |

Fit a **10 kΩ pulldown from PWM1 to signal GND** so MCU reset/disconnection leaves that input low. Keep the encoder on its specified regulated logic supply; never connect motor supply directly to encoder logic or STM32 inputs. Verify both divided encoder signals stay within the STM32 input limits and still produce clean high/low edges. Preserve your existing A/B divider if it passes those checks.

The MDD20A accepts 3.3 V control signals (specified logic HIGH threshold 1.5 V) and standard PWM up to 20 kHz. Its PWM-low behavior is **braking**, not guaranteed coasting. The DC supply must tolerate the motor/driver's braking and transient behavior; use a suitable current limit and an accessible power cutoff. Do not use the driver's full-speed test buttons during controller setup.

Sources: [ST board manual, VCP and header tables](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf), [STM32G431 pin alternate functions](https://www.st.com/resource/en/datasheet/stm32g431rb.pdf), [Cytron MDD20A datasheet](https://cdn.robotshop.com/media/c/cyt/rb-cyt-287/pdf/cytron-20a-6v-30v-dual-dc-motor-driver-datasheet.pdf).

## Build and flash the separate demo

The original `Microcontroller/encoder_test` files are unchanged. This is a separate CMake target that reuses their startup, HAL, BSP, and encoder setup. It does not install the whole SPI kit.

From PowerShell inside this `hardware-demo` folder:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1
```

The script locates the STM32 VS Code tool bundles already installed on this PC, or uses tools on PATH. It creates `build/monitor/encoder_demo.elf` and `.bin`. It **does not flash anything**.

With motor power disconnected, use STM32CubeProgrammer over ST-LINK to program and verify the ELF, then reset the board. A BIN needs flash address `0x08000000`. Close serial monitors before connecting the browser. The serial protocol is binary at **230400 baud, 8N1**, not printable text. If your board's VCP solder bridges were changed, restore the default LPUART1 routing described in ST's manual.

`firmware/main.c` is a separate, commented derivative of your original main file. It changes COM baud rate to 230400, initializes `demo_board` after COM setup, and calls `demo_board_poll()` without the old 10 ms delay. Do not copy this file over your project blindly. You can keep this demo as its own build, which is the recommended route.

If integrating manually later: put `demo_core.c/.h`, `demo_board.c/.h`, `demo_config.h`, `demo_dynamics.h`, `shared/rover_config.h`, and `rover_control.c/.h` in your project's source/header paths; add their `.c` files to its build; reproduce the three main-file changes above. `demo_board.c` owns LPUART1 IRQ/HAL UART callbacks and the BSP button callback, so merge any existing definitions instead of defining them twice. The hand-written PWM setup is not represented in your original `.ioc` and would need to be reconciled before CubeMX regeneration.

## Then enable one motor

1. In `../shared/rover_config.h`, verify `counts_per_rev` by counting one full **gearbox output-shaft** revolution. The current nominal value is 1920; wheel diameter is 97 mm. Positive travel must mean your chosen forward direction. Change `DEMO_ENCODER_SIGN` to −1 if needed, then rebuild/reflash.
2. After wiring and current-limit checks, set `DEMO_MOTOR_ALLOWED` from **0 to 1**, rebuild and reflash with motor power off. Reconnect the visualizer and wait for its compiled settings.
3. Secure the motor, turn on the correctly set supply, enter the actual supply setting in the page (default 11.1 V), and check the commissioning checkbox.
4. Use one **+10% / 200 ms pulse**. Positive PWM must produce positive encoder travel. If it moves backward, stop and change `DEMO_MOTOR_SIGN`, or reverse the motor power leads with power off. Do not tune LQR around an incorrect sign. A low-duty pulse might not overcome friction; no motion alone does not prove a wiring fault.
5. Start at **1° lean** and press **Run controller**. Then try a small timed force, such as **0.25 N for 0.1 s**. Observe saturation and stop before changing limits. The prepared gains are a starting point, not verified stable gains for an unloaded bench motor.

The browser's STOP button, loss of fresh PC state for about 60–70 ms, an enabled optional tilt cutoff, implausible encoder speed, timing errors, or UART faults stop PWM. The blue USER button latches a stop until board reset. An independent approximately 200 ms watchdog resets a stalled firmware loop. An external power cutoff is still needed; a software stop is not an emergency-rated power disconnect. Do not halt/debug the CPU with motor power enabled.

## What to edit, and what each number means

| Desired change | Where |
|---|---|
| Initial angle, entered supply voltage, virtual push/wind | Page controls; reset applies initial settings |
| LQR gains, wheel size/counts, PWM/current constraints | `../shared/rover_config.h`; rebuild/reflash |
| Encoder/motor signs and jog duty | `firmware/demo_config.h`; rebuild/reflash |
| LQR or force-to-PWM calculation | `../review/lqr-spi-package/firmware/rover_control.c`; rebuild/reflash |
| Board virtual pendulum / ideal plant mechanics | `firmware/demo_dynamics.h`; rebuild/reflash |

The page reads compiled gains and limits from the board, so it reflects firmware changes after reflash/reconnect. The PC and board share configuration source, but changes do not affect an already flashed board.

Travel is `signed_counts × 2π × 0.0485 / 1920` meters. Raw TIM2 wraps; firmware accumulates signed changes correctly. Speed uses elapsed board time and a 30 ms low-pass filter. The STM32 derives base acceleration from that speed with an additional 20 ms filter; this reduces noise but adds delay. The virtual pendulum uses 2 kg mass, 0.875 m center-of-mass distance, and 5/3 kg m² inertia about the pivot.

Requested/limited force and current are **model estimates**, not measurements. An asterisk beside force means the C allocator saturated. The nominal four-motor model still allocates a full-rover force; this demo applies its left-channel voltage to **one representative motor**. The same encoder speed represents both virtual sides; yaw/differential motion is not modeled. No simulated rover physics overrides the measured travel. The physical motor/load determines the bench response, so the original full-rover LQR gains may require substantial retuning.

The page keeps 60 seconds of numeric history and plots the latest 15 seconds. CSV includes board timestamps, counts, motion, virtual state, force, PWM, and faults. Hiding the tab stops the run. Browser/USB timing is not hard real time: missed deadlines stop rather than silently replaying stale commands.

## Verification completed / remaining

The separate STM32 image was compiled and linked for Cortex-M4/G431 using your installed GNU toolchain. Host C tests cover both motor-locked and motor-enabled state machines, packet CRC, wraparound, stale/replayed commands, stop/rearm, finite inputs, encoder rejection, and bounded jog pulses. JavaScript tests check C/JS packet compatibility and virtual dynamics. Browser tests use explicitly mocked serial data to verify travel, force controls, STOP, stale telemetry and layout.

**No board was flashed or motor operated during software development.** Actual COM latency, divider signals, PWM waveform, direction, supply behavior, stop timing and closed-loop stability must be checked on the bench before claiming the hardware demo works.

Test commands from this folder (host C runner currently locates VS2022 Community):

```text
python tests/run_host_tests.py
node tests/test_model.mjs
```
