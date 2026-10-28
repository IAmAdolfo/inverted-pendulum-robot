# Your next step

For the **real motor / encoder-driven demonstration**, start with [hardware-demo/README.md](hardware-demo/README.md). Its first step is monitor-only firmware: turn the shaft by hand and watch the rover follow the encoder. The controller runs on the STM32; the pendulum is virtual.

For the earlier **PC-only simulation**, open **pc-sim/START_LIVE_SIM.cmd** in File Explorer, then press **Run**. That version needs no board or motor.

The two demos have separate parameter files. Follow the guide for the version you are running.

The `review/lqr-spi-package` is the full-rover firmware integration kit. Both demos reuse its C controller calculations. The encoder-driven demo does not use its physical BMI088 driver.

The older `visualizer/rover-visualizer.html` is the standalone test visualizer; it does not read your encoder.
