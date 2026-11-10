# STM32 Mode C bench demo — NUCLEO-G431RB + **one** Pololu 4752 motor

**Purpose:** Reproduce the earlier TA demonstration using the STM32, an
encoder-equipped real motor and a **virtual** inverted pendulum. Mode C
adds a gradual speed-opposing LQR position-reference bias when virtual
rover speed is high, without changing the independent motor-safety
allocator. There is **no physical pendulum IMU**, no autonomous
trajectory tracking, and no four-motor differential drive on this image.

**This is a review/bench build, not a claim of hardware certification.**
Code has not been physically flashed or exercised by ChatGPT. Use a
secured **single** motor and current-limited, appropriately rated power
supply only after verifying wiring. Do not attach four motors in
parallel to the one-motor demo wiring or assume the four modeled motors
are physically connected.

## What the controller does

- Modes **Ideal** and **Encoder** calculate virtual pendulum dynamics
  and run the unchanged shared **100 Hz C LQR**. Ideal uses predicted
  rover p/v for LQR and actual encoder speed for physical force
  allocation; Encoder uses measured motor p/v to drive the virtual
  pendulum. Neither mode measures an actual pendulum angle.
- **Mode C speed bias:** above approximately 70% of the speed where
  current-limit voltage headroom would vanish (computed from entered
  battery V and motor parameters), request up to **20 N equivalent
  four-motor-model** speed-opposing LQR force. Scale down by virtual
  lean (12-degree scale) and virtual angular rate (120 deg/s scale),
  filter with a 0.15-second constant, and express as a **position
  reference shift**, not an extra unbounded motor PWM command.
- **Independent physical headroom stop stays enabled.** It uses the
  real encoder speed, not the virtual model speed. At the headroom
  threshold, it disengages balance and attempts modeled-current
  slowdown. Mode C cannot override this.
- New **30-degree VIRTUAL lean cutoff** in Ideal/Encoder modes requests
  failed-balance slowdown. The underlying horizontal 90-degree cutoff
  also remains. This is a demonstration stop condition, **not** an
  actual physical lean sensor or proof of motor safety.
- Existing shared force-to-PWM allocator uses the **1.375 A/motor
  nominal modeled-current guideline**, motor speed/back EMF and entered
  supply voltage; physical PWM is never allowed above 100%. No
  current sensor, battery sensor, back-EMF sensor or hardware current
  regulator has been added. Actual current may exceed this guideline,
  especially during fast braking, reversals and transients.
- Physical STOP/PAUSE, blue USER-button latch, stale-serial/encoder
  checks, invalid-state faults, 200 ms watchdog, and the 10-ms PWM
  reversal blanking remain active. **MDD20A PWM=0 means BRAKE,
  NOT COAST.** Fault stopping can itself create large current: an
  accessible *physical power cutoff* is essential.
- *No time-warp, minimum-jerk trajectory, or PC dashboard Mode C
  selection is forwarded to the physical board.* This firmware
  implements the Mode C **speed-reduction bias**, not the trajectory
  scheduler. The PC Mode C menu is hidden in Hardware mode because
  the board's policy is compiled in.

## Build the explicitly motor-capable demo (no automatic flash)

From the repository root on your Windows PC, with your original
STM32Cube/arm-none-eabi GCC tools installed:

```powershell
git switch stm32-bench-mode-c-demo
.\BUILD_STM32_MODE_C_DEMO.cmd
```

Equivalent manual command:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\hardware-demo\build.ps1 -Profile controller
```

The **controller** profile defines `DEMO_MOTOR_ALLOWED=1`. The
default `build.ps1` profile without this argument is **monitor-only**
and cannot run the physical motor. None of these commands flash the
board, open a port, or arm a driver.

Check for a successful build, then inspect:
`hardware-demo/build/controller/encoder_demo.elf` and
`hardware-demo/build/controller/encoder_demo.bin`.

Before connecting motor power, run available software tests:

```powershell
py -3 hardware-demo/tests/run_host_tests.py
node hardware-demo/tests/test_model.mjs
```

If tests fail, **do not flash the new controller image**. Host tests
must also be repeated after any config/source changes.

## Flash explicitly with motor power DISCONNECTED

1. Disconnect the MDD20A motor **power input** (do not rely on 0% PWM)
   and ensure the motor is physically secured. Leave the STM32 ST-LINK
   USB available.
2. Open **STM32CubeProgrammer** and select **ST-LINK**.
3. Connect to **NUCLEO-G431RB**; verify the chip is STM32G431.
4. Open `hardware-demo/build/controller/encoder_demo.elf`, select
   **Download / Program** with verification, and reset the STM32.
   If using the .bin instead, specify flash base **0x08000000**.
   Do not select an old image from `build/monitor` or `build/scope`.
5. Leave driver power off. Launch `OPEN_ROVER_DASHBOARD.cmd`, select
   **Hardware**, and **Connect STM32** (Chrome/Edge Web Serial).
   The board should report controller capabilities, four **modeled**
   motors and **one physical** bench motor.
6. Verify stopped telemetry, board button stop and encoder signals.
   Use the previously checked wiring: D9/PC7 -> PWM1, D8/PA9 -> DIR1,
   PA0/PA1 -> encoder A/B through suitable level shifting/dividers,
   common signal ground, power motor on M1A/M1B only. Provide
   **10 kΩ pulldown from PWM1 to signal ground**. Do not energize the
   driver until the wiring and cutoff are independently confirmed.
7. With an appropriately rated, current-limited supply and accessible
   cutoff, enable motor power. Check the commissioning box; perform
   one **10%-duty, 200-ms** pulse and check positive/negative encoder
   sign. Incorrect direction or wiring: **power off** and correct it
   before Run. A stationary, unburdened motor is not a full-rover test.
8. Set the entered supply voltage to the actual supply (normally
   **11.1–12 V**, within the compiled 10–12.7 V limits). Choose
   **Ideal** first for predictable virtual-state demonstration, initial
   virtual lean **1 degree**, press **Apply & reset**, then **Run**.
   Watch displayed virtual lean, actual encoder speed, modeled motor
   current, requested/limited force, applied PWM, and any stops.
   Try Encoder mode only after first verifying signs and model response.
9. Test the blue board button and browser STOP with the motor safely
   secured and at low speed. Be prepared to cut physical power. Stop
   immediately for binding, heat, abnormal noise, large current,
   unexpected direction or unstable movement. Allow cooling between
   trials; never claim the 1.375 A model is a physical current limit.

## Known limitations and commissioning blockers

The firmware never measures motor winding current or battery terminal
voltage. Zero-PWM braking and reversal blanking may exceed the modeled
command-current target, particularly when the motor is spinning fast.
The driver is a **dual 20-A board**, not a current-regulated 1.375-A
motor protector. Do not assume a 1-A bench supply setting directly
limits instantaneous motor winding current.

This image is intended for the **same one-motor, encoder + virtual
pendulum bench demo** as the previous TA demonstration. Four physical
motors in parallel and a real pendulum IMU require a separate
integration and safety review, wiring validation, drive characterization,
current/thermal testing, and controller calibration.

If the old demonstration had intermittent reverse pulses, do not treat
that fault as resolved by this update. It must be separately checked
with motor power limited, including DIR, reverse PWM, encoder signs,
motor supply and driver braking behavior.

Build tools and local hardware remain user-controlled. This repository
update does not itself compile, flash, or verify the actual board.
