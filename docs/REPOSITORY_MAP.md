# Where everything belongs

Start at the [repository homepage](../README.md). Use one workflow at a time.

| Folder | Purpose | Entry point |
|---|---|---|
| `hardware-demo/` | Current real-encoder / virtual-pendulum demo | [README](../hardware-demo/README.md), then root `OPEN_ROVER_DASHBOARD.cmd` → Hardware |
| `hardware-demo/firmware/` | Board adapter, protocol, configuration, and separate main | `demo_config.h` for gains and motor enable |
| `hardware-demo/web/` | Shared Simulation/Hardware dashboard and virtual pendulum | Root `OPEN_ROVER_DASHBOARD.cmd` |
| `hardware-demo/tests/` | Host C and browser-model tests | Commands in its README |
| `pc-sim/` | Entirely simulated rover driven by compiled C | [README](../pc-sim/README.md), then root `OPEN_ROVER_DASHBOARD.cmd` → Simulation |
| `matlab/` | Active MATLAB experiment framework | [README](../matlab/README.md), `lab_start`, then a small `smoke` run |
| `matlab/model/` | Active mechanics, motor models, and sampled controller simulation | `rover_setup.m`, `rover_plant.m` |
| `matlab/tests/` | MATLAB regression and preset checks | `test_lab`, `test_presets` |
| `matlab/examples/` | Existing saved example CSV/MAT files, preserved byte-for-byte | [Example notes](../matlab/examples/README.md) |
| `matlab/legacy/` | Supplied original models, preserved for comparison | Do not add this folder to the active MATLAB path |
| `Microcontroller/encoder_test/` | Original STM32 encoder bring-up project and vendor drivers | `.ioc`, `Core/Src/main.c` |
| `review/lqr-spi-package/` | Full-rover integration reference and shared C controller | [Overview](../review/README.md) |
| `visualizer/` | Earlier standalone simulated visualizer | [README](../visualizer/README.md) |
| `docs/` | Explanations and verification records | [Code guide](CODE_GUIDE.md) |

## What changed during organization

The root `lab_*.m`, `START_HERE.m`, `model/`, `tests/`, and `legacy/` moved together into `matlab/`. Their relative layout and MATLAB source contents were preserved. The two review-package MATLAB entry points now add `matlab/` and `matlab/model/` to the path instead of the repository root. Continue passing the **repository root** to `run_review_demo(repo_root)` and `compare_voltage_cases(repo_root)`.

The old MATLAB-focused root README is now `matlab/README.md`. `CODE_GUIDE.md` and `VERIFICATION.md` moved to `docs/`. The loose root CSV/MAT examples moved to `matlab/examples/`. Firmware, vendor sources, and both live demo folder paths were preserved.

## Existing MATLAB results and local copies

Set MATLAB's Current Folder to **`matlab`**, then run `lab_start`. Do not use `addpath(genpath(...))`, which would include duplicate legacy and result-snapshot functions.

New experiments default to `matlab/results/`. Existing local `results/` directories were not deleted or moved, and are ignored by Git. Use an existing result folder's full path to inspect it. Resuming still requires the exact stored configuration and source snapshot; a changed default output-root path can make a newly generated config differ from an old manifest. Do not edit old manifests or bypass resume checks to force a match.

After this change is merged, `git pull --ff-only origin main` updates an actual clone, including these tracked moves. A downloaded ZIP is a separate copy and will not update through Git. Commit or save local edits before pulling; resolve any conflicts instead of overwriting your work.

## Keep future work easy to find

- Put current demo firmware/UI changes under `hardware-demo/`, and PC-only simulation changes under `pc-sim/`.
- Keep the shared controller calculation in its existing `review/lqr-spi-package/firmware/rover_control.c`; do not create another divergent copy.
- Put MATLAB experiments/models/tests under `matlab/`; generated output stays in ignored results folders.
- Keep historical/reference material labeled as such. Do not mix generated binaries or build directories into the source tree committed to Git.
- Put user-facing instructions next to the workflow, and update the homepage if an entry point changes.
