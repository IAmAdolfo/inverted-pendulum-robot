# Repository organization checks — October 27, 2026

- MATLAB lab scripts, active models, tests, legacy originals, and saved CSV/MAT examples were checked byte-for-byte against their pre-move Git versions.
- `test_lab` passed from the new `matlab/` working folder: original-model equivalence, parameter construction, metrics, checkpoint/resume, candidate transfer, and expected error recording.
- `test_presets` passed for all 13 presets, including repeatability with delay and noise. This is not a full parameter-sweep validation.
- `run_review_demo(repo_root)` and `compare_voltage_cases(repo_root)` ran with their updated MATLAB paths. Their outputs were written to an isolated scratch package, preserving committed example outputs. All five comparison cases completed; expected tilt failures remained visible.
- Relative links in the homepage, start guide, MATLAB guide, review overview, and `docs/` were checked against actual paths.
- The firmware, shared C controller, PC simulator, hardware dashboard, and vendor files were not relocated or changed by this organization step. Their earlier software-test scope remains described in their READMEs.

No board was flashed or motor operated. These checks establish repository/path integrity and software regression results, not physical rover stability.
