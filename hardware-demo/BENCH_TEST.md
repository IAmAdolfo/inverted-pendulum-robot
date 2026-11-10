# Single-motor bench preparation

Build with `powershell -File hardware-demo/build.ps1 -Profile bench`.
Output: `hardware-demo/build/bench/encoder_demo.elf` (and `.bin`).
This uses the existing pulse-only firmware gate; controller modes 1, 3, 4 and 5 are rejected on the board.
No LQR gains or motor-count assumptions are used to generate test pulses.
The permitted command is at most +/-10% PWM for 200 ms, with a 60 ms heartbeat timeout and STOP-before-rearm.
This is a duty/time bound, NOT measured current regulation. Zero PWM is braking, not coast.

## First check — motor power physically disconnected
After programming and verifying this bench image, connect USB and the dashboard.
Leave Run controller disabled. Do not click either pulse button.
Record the raw counter, turn the gearbox output shaft exactly one revolution by hand, and record the counter again.
Expected nominal change: 1920 counts (signed, allowing 32-bit wrap). Record actual count and chosen forward direction.
The configured wheel radius is 48.5 mm; displayed meters are equivalent wheel travel, not bench translation.

Powered pulse tests require a separate supervised setup with secured motor, clear shaft, independently limited supply and a physical power disconnect.
Do not start balancing. Neither this build nor passing host tests establishes motor current or closed-loop stability.
