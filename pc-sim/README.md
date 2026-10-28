# Start here: live C rover simulator

**Today, use this folder. You do not need the STM32 connected.**

1. In File Explorer, open `pc-sim` and double-click **START_LIVE_SIM.cmd**.
2. Leave its terminal open. In the browser, press **Run**. The rover starts leaning 1 degree and the C controller tries to balance it.
3. Try **Push left** or **Push right**. Motion and plots keep updating until you pause or a limit stops the run; there is no fixed test duration.

To change the starting lean or battery, enter the values and press **Apply & reset**, then **Run**.

## Change your controller

Edit **controller_parameters.h** in this folder for LQR gains, sample period, and force/PWM limits. The gain order is position, velocity, lean angle, lean rate, in SI units. The existing 25% duty cap is a configurable commissioning choice, not an industry requirement.

Edit **../review/lqr-spi-package/firmware/rover_control.c** for the controller calculations. This is the actual C source compiled by this simulator, not a JavaScript imitation. Save, press **Rebuild C controller**, then **Run**. Source edits automatically pause simulation; a failed build cannot silently resume the old controller. Rebuilding resets the simulated state.

Only these C sources and their headers are watched. Changes to Python or the browser page require closing and relaunching the app. The separate copies outside this repository are not used.

## What is the lqr-spi-package?

It is a **firmware integration kit**: controller calculations, encoder processing, BMI088 SPI support, and motor-output integration examples. It is not automatically installed on your board. Your existing `Microcontroller/encoder_test` firmware remains separate.

For now, use only its controller calculations through this simulator. Later, the board integration connects measured encoder/IMU states to those calculations and sends the resulting commands to timer PWM outputs. Do not copy the whole kit over your STM32 project. PC parameter changes do not automatically change or flash the board.

## What runs where?

`C controller -> motor voltages/PWM -> Python rover physics -> ideal position/velocity/lean -> C controller`

The browser draws that live state and displays the requested force, modeled force, and signed PWM. It does not compute LQR. Negative PWM means the opposite motor direction. Encoder counts are inferred from simulated travel; they are not sensor measurements.

The physics uses the nominal MATLAB model: 5 kg chassis, 2 kg pendulum, 0.875 m center-of-mass distance, 5/3 kg m² pendulum inertia about the pivot, 97 mm wheels, and four motors. These are assumptions to validate against your built rover. The model includes motor back EMF and voltage held between controller samples. Estimated current is displayed; it is not hardware current protection.

This tests the reusable C LQR and force-to-PWM calculations. It does not test BMI088 SPI communication, encoder quantization, sensor estimation, slip, motor-driver switching, or STM32 interrupt timing. PC pacing targets wall-clock speed; it is not hard real time. A large scheduling delay or disconnected browser pauses the simulation. The last 30 seconds of plots are retained.

## Setup and troubleshooting

Windows x64, Python 3.10+, and Visual Studio C++ build tools are required. No Python packages or internet connection are needed at runtime. Both runtimes were found on the development PC. The launcher also recognizes its bundled Codex Python as a fallback.

- Keep the entire repository folder structure: the simulator builds the C files in `review/lqr-spi-package/firmware`.
- If the compiler is missing, install Visual Studio Build Tools with the **Desktop development with C++** workload.
- If a build fails, read the browser message or `build/last-build.txt`, fix the source, and rebuild.
- A tilt stop means the chosen controller and limits did not recover that initial condition or push. Reset to 1 degree to start again.
- Close the launcher terminal to stop the local server. Start the launcher again next time; opening `index.html` directly will not run the simulator.

For checks, run `python -m unittest -v test_live_sim.py` from this folder. Build outputs remain in ignored `build/`.
