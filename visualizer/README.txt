ROVER BALANCE VISUALIZER — OFFLINE EDITION

Double-click rover-visualizer.html to open it in Chrome or Edge.
No installation, internet connection, MATLAB, or STM32 connection is needed.

Choose an experiment and press Play. Open "Controller gains & actuator limits"
to change initial lean, K gains, duty/force caps, battery voltage, sample rate,
and predicted per-motor current cap. Press Apply & rewind, then Play.

The downloadable file starts with the original nominal defaults. Changes made
in the chat visualizer are not automatically transferred to this copy.

This is the nominal nonlinear rover model with sampled voltage commands and
ideal state feedback. It is not live hardware telemetry or proof of balance.
Initial position, velocity, and angular velocity are zero. Initial lean is
adjustable. The run ends at 8 seconds or a 15-degree lean stop.

The HTML contains the simulator source and D3 7.9.0, with its license embedded.
Keep or copy the single HTML file wherever you want. The ZIP also includes the
full visualizer guide and D3 license as separate files.
