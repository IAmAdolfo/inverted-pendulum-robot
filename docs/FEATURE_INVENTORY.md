# Rover feature inventory

**Repository:** `IAmAdolfo/inverted-pendulum-robot`  
**Baseline:** `main`, reviewed November 7, 2026  
**Scope:** Functional overview, not a claim that every source file has been tested. See [repository map](REPOSITORY_MAP.md), [code guide](CODE_GUIDE.md), and [verification record](VERIFICATION.md) for file-by-file details and evidence.

This is the **first stop when asking "what can our rover software actually do?"** Every new PR that changes user-visible behavior should update this file and its validation evidence. A feature is not physically demonstrated just because firmware or a simulator exists.

## New bench-mode development — pending verification (Mode C)

The `stm32-bench-mode-c-demo` branch adds a **PC Mode C-style,
filtered speed-opposing LQR reference bias** to the existing STM32
Ideal/Encoder **virtual-pendulum, single-motor** demonstration.
Includes a 30-degree virtual-lean experimental stop, board capability
and active-bias indication, a controller-profile build launcher
(`BUILD_STM32_MODE_C_DEMO.cmd`) and new host tests. Existing physical
encoder speed/headroom guard, modeled current allocator, fault braking,
watchdog, STOP and reversal blanking remain.

**Status: implemented in source, not compiled/flashed/physically tested on
the user's board.** This is not physical-pendulum balancing, four-motor
integration or measured-current protection. Follow
[Mode C bench guide](../hardware-demo/MODE_C_DEMO.md); perform host
regressions, compile, review wiring, flash with motor power off and
commission one motor with accessible cutoff before any demonstration.

## Status vocabulary

| Status | Meaning |
|---|---|
| **Implemented — PC** | Code is present and usable with a simulated rover; it does not command physical motors. |
| **Implemented — firmware/demo** | Source code is present for STM32 use; requires the correct profile, build, flash, wiring, and commissioning. |
| **Partially validated** | Some tests or bench work exist, but the full intended hardware behavior is not verified. |
| **Reference / historical** | Example, older alternative, or integration code that is not the active production path. |
| **Planned / not integrated** | Required for the complete four-motor autonomous rover but not a demonstrated end-to-end feature. |

**Safety convention:** The 1.375 A value used in some motor allocations is a **modeled current guideline**, not closed-loop measured current or an independently established pulse/thermal rating. MDD20A zero PWM means **brake**, not coast. Do not equate a passing simulation with safety certification.

## Entry points: what to run

| Action | Entry point | Hardware needed | Results / warnings |
|---|---|---|---|
| Launch unified PC dashboard | `OPEN_ROVER_DASHBOARD.cmd` → **Simulation** | No | Compiled shared C controller + Python nonlinear rover plant. |
| Launch board dashboard | Same launcher → **Hardware** | STM32, properly commissioned motor/encoder/driver | Starts disconnected. Browser connection does not flash or automatically arm board. |
| Run 150 baseline controller scenarios | `RUN_CONTROLLER_SWEEP.cmd` | No | `pc-sim/results/controller_sweep.csv`; 10 angles × 5 voltages × 3 headroom policies, no external force. |
| Export a standalone minimum-jerk trajectory | `RUN_MINIMUM_JERK.cmd` or `py -3 pc-sim/minimum_jerk.py --start 0 --end 5 --duration 8` | No | `pc-sim/results/minimum_jerk_5m.csv`; position, velocity, acceleration and jerk references only. **Not connected to LQR or motors.** |
| Compare controller modes over time | `RUN_CONTROLLER_COMPARISON.cmd` | No | `pc-sim/results/comparison/comparison.html`, summary CSV and three per-mode trace CSVs; default **+11° at 12 V**. |
| Customized mode comparison | `py -3 pc-sim/compare_controllers.py --angle 15 --voltage 12` | No | Overwrites default comparison output unless you set `--output-dir`. |
| MATLAB experiment | In `matlab/`: `lab_start`; `c=lab_config('smoke'); [T,folder]=lab_run(c); lab_inspect(folder,2)` | No | `matlab/results/` ignored by Git. |
| Board build / scope checks | Follow `hardware-demo/README.md`, `hardware-demo/SCOPE_TEST.md` | Yes for board validation | Building is **not flashing**; use monitor-only/scope procedures before motor power. |
| PC controller test suite | `py -3 -m unittest discover -s pc-sim -p "test_controller_sweep.py" -v` | No motor; Windows C compiler required | Validates sweep/report behaviors, **not** the entire rover or hardware. |

## Feature register

### Controls and motor allocation

| Feature | Current status | Where to look | What it does / limitations |
|---|---|---|---|
| Linearized upright 4-state LQR | **Implemented — PC and shared C** | `review/lqr-spi-package/firmware/rover_control.c`, `shared/rover_config.h` | State `[position, velocity, lean angle, lean rate]`; requests longitudinal force. Not a full yaw/path controller. |
| Controller force → motor voltage/duty allocation | **Implemented — PC and demo firmware** | Shared C core, `hardware-demo/firmware/` | Uses motor model, supply voltage and constrained modeled current/force; reported current is **not measured**. |
| Signed direction and PWM on single demo channel | **Implemented — firmware/demo; partially validated** | `hardware-demo/firmware/`, `hardware-demo/README.md` | NUCLEO-G431RB D9/PC7 PWM1 and D8/PA9 DIR1, one bench motor. Requires physical wiring, flashing, direction checks and power commissioning. |
| Headroom modes A/B/C | **Implemented — PC** | `pc-sim/server.py`, `pc-sim/controller_sweep.py` | A auto-stops, B warns while balancing, C applies experimental balance-aware assist. **Not three deployed physical firmware policies.** |
| Model-based normal slowdown | **Implemented — PC/demo firmware; physical safety unverified** | `docs/MODEL_BASED_NORMAL_STOP.md`, `hardware-demo/firmware/` | Distinct from immediate STOP; retains modeled current/voltage feasibility. Balancing may disengage; no measured current guarantee. |
| Emergency STOP, stale command and fault handling | **Implemented — firmware/demo; partially validated** | `hardware-demo/PROTOCOL.md`, `hardware-demo/README.md` | STOP/PAUSE, command freshness watchdog, encoder plausibility, timing/fault handling; real-world bench verification still required. |
| Actual winding-current feedback/current regulation | **Not implemented** | `docs/MDD20A_CURRENT_REGULATION_PLAN.md` | No motor-current sensor in current demo. Motor-current numbers in telemetry are estimates. |
| Four-motor differential steering control | **Planned / not integrated** | Four-motor mission architecture | Current bench demo drives **one motor** through MDD20A channel 1. Do not confuse modeled four-motor straight motion with physically driving four motors. |
| LQR gain optimization with hardware safety evidence | **Not validated** | `matlab/lab_config.m`, sweep reports | MATLAB can vary Q/R and models; no optimized gain set has yet been approved with measured system constraints. |

### State estimation, hardware and sensors

| Feature | Current status | Where to look | What it does / limitations |
|---|---|---|---|
| One quadrature encoder counter on STM32 | **Implemented — firmware/demo; partially validated** | `Microcontroller/encoder_test/Core/Src/main.c`, `hardware-demo/firmware/` | TIM2 PA0/PA1, signed count changes → measured travel and speed. Hardware sign, counts/rev, slip and filtering need verification. |
| Hardware encoder diagnostics (dashboard / CSV) | **Implemented — software-only; pending test execution and bench validation** | `hardware-demo/web/app.js`, `hardware-demo/tests/test_dashboard.mjs` | Reconstructs signed TIM2 counter delta and instantaneous velocity from consecutive 100 Hz board frames, displays raw speed and raw-minus-filtered difference, and appends diagnostic columns to hardware CSV. Missing/out-of-order samples are marked invalid, not interpolated. Board firmware, LQR, PWM, safety behavior and serial protocol are unchanged. This reconstruction assumes `DEMO_ENCODER_SIGN=+1`; if board sign is changed, raw timer speed must be sign-adjusted before comparing with filtered board speed. |
| Board encoder feedback mode | **Implemented — firmware/demo** | `hardware-demo/FEEDBACK_MODES.md`, `hardware-demo/PROTOCOL.md` | Uses **real encoder position/velocity** for the virtual-pendulum control exercise; does not invent missing encoder readings. |
| Board ideal feedback mode | **Implemented — firmware/demo** | Same files | Uses **predicted** rover position/velocity instead of measured feedback for control; physical motor PWM is still allocated using measured encoder speed. Not evidence of actual rover motion. |
| Virtual pendulum state on board | **Implemented — firmware/demo** | `hardware-demo/firmware/`, `hardware-demo/README.md` | STM32 simulates lean and lean rate. Current demo does **not** measure a physical pendulum angle. |
| Physical BMI088 IMU integration | **Reference / not integrated** | `review/README.md`, `review/lqr-spi-package/` | SPI integration reference exists; not the active encoder demo and not proof of an operational physical pendulum. |
| Fused physical state estimate (IMU + encoders) | **Planned / not integrated** | Subsystems integration | Needed for actual pendulum balancing; no end-to-end physical estimation validation yet. |
| Battery voltage measurement and compensation | **Not physically verified** | `shared/rover_config.h`, `hardware-demo/PROTOCOL.md` | User-entered/model supply voltage supports simulations and allocation; this is not an installed, calibrated pack-voltage sensor. |
| Obstacle detection (e.g., LiDAR) | **Planned / not integrated** | Mission / sensor subsystem | No proven sensor-driven obstacle avoidance in the currently demonstrated controller. |

### Simulations and analysis

| Feature | Current status | Entry point / evidence | Notes |
|---|---|---|---|
| Nonlinear PC balance simulator | **Implemented — PC** | `pc-sim/plant.py`, `pc-sim/server.py` | Uses compiled C control; no physical PWM/serial output in Simulation mode. |
| Initial lean and supply sweeps | **Implemented — PC; user-executed baseline** | `RUN_CONTROLLER_SWEEP.cmd`, `pc-sim/controller_sweep.py` | 150-case matrix; recovery/settling criteria are provisional. |
| A/B/C comparison and overlaid charts | **Implemented — PC; user-generated report** | `RUN_CONTROLLER_COMPARISON.cmd`, `pc-sim/compare_controllers.py` | Eight offline SVG graphs: lean, velocity, force request/delivery, modeled commanded current, hypothetical brake estimate, force shortfall, Mode C assist. |
| Effective time-warp reference derivative correction | **Implemented — PC experimental, pending tests** | `pc-sim/time_warp.py`, `pc-sim/test_time_warp.py`, `pc-sim/server.py` | Separates a smoothed quintic phase clock from tracking weight and integrates an acceleration/jerk-limited effective LQR position/velocity reference; reports raw quintic and effective signals separately. Provisional speed/acceleration/jerk bounds are not motor safety limits; unvalidated closed-loop, no feedforward or hardware integration. |
| Optional balance-priority time-warped longitudinal tracking | **Implemented — experimental PC dashboard; not validated** | `pc-sim/time_warp.py`, `pc-sim/server.py`, `hardware-demo/web/`, `pc-sim/test_time_warp.py` | Checkbox enables moving position/velocity references through the same C feedback controller; virtual time slows/freezes when lean, angular rate, saturation, or headroom is concerning. No feedforward motor force, steering, IMU integration, or hardware path actuation. |
| Time-warp and quintic telemetry in simulation CSV | **Implemented — PC export, awaiting validation** | `hardware-demo/web/app.js`, `pc-sim/server.py` | Appends virtual phase/clock rate, raw minimum-jerk position and derivatives with respect to virtual time, effective LQR references and trajectory settings. Dashboard polling may miss fast events; no hardware current measurements. |
| Rest-to-rest quintic minimum-jerk trajectory reference | **Implemented — PC, standalone only; not yet user-validated** | `pc-sim/minimum_jerk.py`, `pc-sim/test_minimum_jerk.py`, `RUN_MINIMUM_JERK.cmd` | Generates smooth scalar position/velocity/acceleration/jerk reference CSV for configurable endpoints and duration. **No LQR tracking, feedforward, yaw, physical actuation, or known rover feasibility.** |
| Per-step current, saturation and force diagnostics | **Implemented — PC** | Trace CSVs in `pc-sim/results/comparison/` | Includes force clipping and modeled current utilization. Brake estimate is hypothetical at sampled wheel speed, **not actual applied braking current**. |
| Timed/continuous external disturbances | **Implemented — PC/virtual demo, different models** | Dashboard and `pc-sim/README.md` | PC chassis disturbance −100..+100 N; hardware virtual-pendulum disturbance has a different location/range. Do not directly equate the experiments. |
| MATLAB gain, payload, battery, geometry, wheel and robustness studies | **Implemented — PC MATLAB** | `matlab/README.md`, `matlab/lab_config.m` | Deterministic cases/checkpoints and optional noise/delay. Code availability does **not** imply every preset's full sweep was executed. |
| Automated PC tests | **Implemented; limited scope** | `pc-sim/test_controller_sweep.py`, other `pc-sim/test_*.py` | Sweep's initial four tests passed previously; later diagnostics expanded coverage. Rerun on current branch before claiming all tests pass. |
| Board-host software tests | **Implemented; historic software checks** | `hardware-demo/tests/`, `docs/FEEDBACK_MODE_VALIDATION.md` | Useful regression evidence; distinct from powered-motor commissioning and physical stability. |

### Dashboard and integration

| Feature | Current status | Where to look | What to expect |
|---|---|---|---|
| One unified Simulation/Hardware UI | **Implemented** | `OPEN_ROVER_DASHBOARD.cmd`, `hardware-demo/web/` | Simulation does not drive motors; Hardware requires explicit COM connection and commissioning. |
| Live telemetry and data-rich plots | **Implemented** | `hardware-demo/web/`, `hardware-demo/PROTOCOL.md` | Shows encoder, model, control/duty/fault data; modeled values must not be mistaken for sensor measurements. |
| Browser ↔ board serial protocol | **Implemented — firmware/demo; partially validated** | `hardware-demo/PROTOCOL.md`, `hardware-demo/launch.py` | Web Serial, CRC, freshness and state/config packets. Refresh and reflashing requirements apply to changed versions. |
| Historical standalone visualizer | **Reference / historical** | `visualizer/` | Older simulated visualizer; **not** a live encoder viewer. |
| Full-robot STM32 SPI integration package | **Reference / not active in demo** | `review/lqr-spi-package/` | Reusable source and integration guidance; does not become flashed firmware by residing in the repository. |

## Outstanding end-to-end capstone milestones

These are project requirements/design intentions, **not achievements demonstrated by current software**:

1. Commission all four Pololu motors and encoder channels with wiring, signs and MDD20A electrical/thermal loading verified; validate any parallel motor arrangement before use.
2. Read a **physical pendulum IMU**, calibrate axes and timing, fuse it with wheel measurements, and balance the actual structure/payload.
3. Implement steering/yaw control and a mission manager for **5 m forward → 90° right → 5 m forward → 90° right → 3 m forward**, with path reference and balance maintained.
4. Integrate obstacle sensing and safe cone navigation while remaining balanced.
5. Verify battery and motor protections with measured supply/current/temperature or a documented conservative test process; explicitly validate normal and emergency stopping.
6. Test disturbances, uncertainty, varying payload/voltage, repeatability, watchdog behavior and the final **30-second physical 1.5 kg payload balance** requirement.

Mission distances are the most recent working plan; confirm with the team before freezing acceptance criteria. Existing PC recovery thresholds (position ±0.02 m, speed ±0.03 m/s, lean ±0.5°, rate ±2°/s for the final second) are **provisional experiment thresholds**, not substitute mission requirements.

## Pull request / validation ledger

| Milestone | GitHub change | What we know | What we do **not** claim |
|---|---|---|---|
| Headroom Mode C and policy infrastructure | PR #8 | Code merged into `main`. | Physical recovery and thermal safety established. |
| Dashboard mode selector visibility | PR #9 | Fix merged. | All browsers/hardware configurations verified. |
| Expanded simulated disturbances | PR #10 | Feature merged. | Actual chassis survived equivalent force. |
| PC voltage exploration down to 8 V | PR #12 | Simulation-only range merged. | 8 V is a safe real pack cutoff. |
| 150-case sweep framework | PR #13 | Four Windows regression tests passed; user ran the baseline 150-case sweep. | Every model condition or hardware behavior certified. |
| A/B/C diagnostic report | PR #14 | Merged; user generated an 11°, 12 V report, summary, three traces. | Full physical motor current limits or braking validated. |
| Standalone minimum-jerk trajectory generator | PR #16 (draft until review) | Quintic reference, CSV export, one-click launcher and 9 independent unit tests added. | Motion tracking, commanded motor motion, real-robot timing or safety verified. |
| This feature inventory | New documentation PR | Inventory reviewed against repo docs/source layout. | Controller or firmware behavior altered. |


## Encoder diagnostic PR (software-only, November 12, 2026)

`feature/encoder-feedback-diagnostics` adds browser-side read-only diagnostics: count delta, raw count-derived speed, speed residual versus the STM32's reported filtered speed, and the already transmitted board virtual-base acceleration. The existing 52 CSV columns remain in their original order, with five new columns appended. Missing or skipped samples yield blank numerical diagnostics with a reason rather than a fabricated measurement. This change does not tune the controller, change the STM32 firmware or flash a board. The tests are committed but must be run locally with Node.js; no physical encoder behavior has been validated.

## How we keep this inventory honest

Whenever a PR adds, removes, or changes a capability, its author should update the relevant table **in the same PR**, recording (1) feature and status, (2) entry point, (3) what the user can do, (4) evidence/tests actually performed, and (5) open hardware/model limitations. Leave items **planned** until integration is independently verified. When commissioning is completed, record test date, board build/commit, hardware configuration, measurements and result in the appropriate validation document.

Generated results (such as `pc-sim/results/` and `matlab/results/`) are normally ignored by Git; they stay on your computer unless you deliberately archive an approved report. Pull requests sync **tracked code and documentation**, not automatically those local experiment outputs.

**Inventory itself changes documentation only**: no C controller, LQR gains, STM32 code, current limits, Python plant, tests, or dashboard behavior.

## Three-cone slalom (November 30, 2026)

The dashboard full-course selection now follows 5 m → right → 5 m → right,
then passes cones centered at 3/4/5 m along the last straight, left–right–left.
It approaches sideways before cone 1, returns to the centerline with the rear
edge 0.5 m beyond cone 3, balances for 30 seconds, then continues holding.
Stage labels, metre-scaled cone graphics and safety-state bar colors are updated.
Shared controller gains and protections remain unchanged. Linux host builds
are supported. See [course geometry, software test results and limitations](THREE_CONE_SLALOM.md).
Status: implemented and tested in nonlinear simulation and firmware host models;
not flashed or physically validated, and not sensor-based cone navigation.

Slalom dashboard startup correction: the HTTP server now serves the new status
module. A real-launcher script-dependency regression catches missing imports;
the previous disk-only UI tests did not catch this 404. Dashboard-only fix;
no board rebuild or flash required.

Current traversal stage is now displayed prominently above the main pendulum
in Simulation and Hardware, with explicit paused/stopped/stale states. This
reuses live telemetry and does not alter firmware or course progression.
Stage transitions additionally receive a timed visual highlight, explicit
change cue and large stage number; no flashing or controller changes.

### December 1, 2026 — slalom intermediate-stage settling

Stages 1–20 use 0.3-degree heading entry / 0.5-degree exit hysteresis for the
existing 0.5 s settling timer. All other readiness guards remain; final hold
still requires the original continuous 30 s and 0.1-degree heading gate.
Shared C defines the rule for firmware and simulator. Three full-course PC
simulations are about 47 s faster (~9%) with minimum modeled gap 0.170110 m;
firmware host traces retain >=0.167290 m. This is software validation, not proof
of faster physical operation or elimination of motor hunting. Firmware changes
require rebuild/flash; see THREE_CONE_SLALOM.md for evidence and limitations.
