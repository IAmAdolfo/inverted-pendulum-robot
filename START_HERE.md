# Your next step

Open **pc-sim/START_LIVE_SIM.cmd** in File Explorer, then press **Run** in the browser.

This runs your C controller against a live simulated rover on the PC. Start with 1 degree of lean, then try a push.

Read [the short simulator guide](pc-sim/README.md) when you want to change gains or controller logic.

The `review/lqr-spi-package` is a separate firmware integration kit. The simulator uses its C controller calculations, but the kit is not installed on your STM32. Leave hardware integration for the next step.

The older `visualizer/rover-visualizer.html` is the standalone test visualizer. Use the new launcher above for the live compiled-C simulator.
