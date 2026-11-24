# Your next step

For the **real motor / encoder-driven demonstration**, start with [hardware-demo/README.md](hardware-demo/README.md). Begin with the wiring checks and bounded pulse procedure; do not force the gearbox by hand. The controller runs on the STM32; the pendulum is virtual.

Open **OPEN_ROVER_DASHBOARD.cmd** in the repository root for either mode. It starts in **Simulation**, which needs no board or motor. Press **Run controller** to simulate, or select **Hardware** and follow the hardware guide before connecting the STM32.

Both controller profiles use shared/rover_config.h. See hardware-demo/FEEDBACK_MODES.md for the STM32 Ideal/Encoder options; source edits require a new board build and flash before hardware settings change.

The `archive/review/lqr-spi-package` is the full-rover firmware integration kit. Both demos now use the canonical C controller in `shared/`. The encoder-driven demo does not use its physical BMI088 driver.

The older `archive/visualizer/rover-visualizer.html` is the standalone test visualizer; it does not read your encoder.
