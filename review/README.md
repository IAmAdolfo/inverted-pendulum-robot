# SPI firmware review package

For the current **real motor / virtual pendulum demo**, use
[hardware-demo](../hardware-demo/README.md). This SPI package is the full-rover
integration reference for later physical IMU work. Both live demos reuse its
`firmware/rover_control.c` calculations; keep that shared source in one place.

Start with [the package overview](lqr-spi-package/READ_ME_FIRST.md), then
[the implementation guide](lqr-spi-package/IMPLEMENTATION_GUIDE.md).

This folder contains separate, commented code for review and manual integration.
It has not been inserted into `Microcontroller/encoder_test` and cannot drive
motors as delivered. Pin mappings, sensor mounting, battery sensing, stop input,
and reviewed controller parameters still need to be supplied.

The package targets four Pololu 4752 motors, 97 mm wheels, one Cytron MDD20A,
and a Bosch BMI088 over SPI. It includes MATLAB reference code and host tests.
The host tests simulate HAL/Bosch interactions; they are not an ARM build or a
hardware verification.

See [the offline visualizer](../visualizer/README.md) to explore the nominal
controller without connecting the robot.

For continuous PC-only operation driven by compiled C instead, use
[pc-sim](../pc-sim/README.md). The active MATLAB lab is in [matlab](../matlab/README.md).
