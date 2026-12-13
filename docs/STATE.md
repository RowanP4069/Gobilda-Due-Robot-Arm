# State

## Current state
- Controller V3 (July 2024) restored to the repo, unchanged. Compiles against current libraries (43,028 bytes, 8% of flash) on both development machines.
- Toolchain and library versions: see DECISIONS.md.
- Physical arm not yet inspected since the pause: shield, wiring and servo supply unconfirmed.

## Known issues
Tracked as GitHub issues (label `hardware-risk` = fix before any powered motion).
- Fix before powered motion: #1 start-up nextStepPose, #2 joint ticks int8_t, #3 joint index bounds, #5 start-up full-speed move.
- Latent: #4 incrementStep overshoot (STEP_SIZE > 1).
- Minor: #6 printPose() const char* warning.

## Next actions
1. Fix #1–#3 (clamp in setJoint() is part of #1).
2. Inspect the arm hardware and servo supply before powering it.
3. Compare editors: IDE 2 / VS Code + arduino-cli / PyCharm, including SWD debug support.

## Open questions
- Pin core and library versions with arduino-cli sketch.yaml profiles?
- Keep the PCA9685, or drive servo PWM directly from the Due?
- Move Sample_0 (pre-PCB prototype) into the current-sensor shield repo?
- Update the Black Magic Probe firmware to v2.1 (project moved to Codeberg; `swdp_scan` → `swd_scan`) before SWD debugging? Check `monitor version` first.

## Where things live
- Main sketch: RTP_Gobilda_Robot_Arm_Due_Controller/
- PCA9685 calibration and test sketches: tools/pca9685/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- Build history and write-ups: see README links

## Last session
- Changed: known bugs moved to GitHub issues #1–#6; sketch TODO tags removed (bugs → issues, ideas → PARKED.md).
- Decided: bugs tracked as GitHub issues, ideas in PARKED.md (DECISIONS.md).
- Next: fix #1–#3 (#1 first).
