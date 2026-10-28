# Offline rover balance visualizer

Download the repository using GitHub's **Code → Download ZIP**, extract it,
and double-click `visualizer/rover-visualizer.html` in Chrome or Edge. If you
already cloned the repository, open that same file in your local checkout.
GitHub's normal file page shows source rather than running the simulator.

The HTML is self-contained: motion, charts, and controls work without internet,
MATLAB, installation, or a connection to the STM32. You may copy the single HTML
file to another folder or computer. The D3 license is embedded in the file.

Choose an experiment and press **Play**. Open **Controller gains & actuator
limits**, change **Initial lean (°)** or the gains/limits, then press
**Apply & rewind**. The exported file starts with the nominal defaults; settings
from a separate chat instance do not transfer automatically.

Read [the model and control guide](VISUALIZER_GUIDE.md) for equations and limits.
This is a simulation with ideal state feedback, not hardware telemetry or a
validated deployment configuration. The separate
[SPI firmware review package](../review/README.md) explains hardware integration.
