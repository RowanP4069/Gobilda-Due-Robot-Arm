# State

## Current state
- Controller V3 (July 2024) restored to the repo, unchanged. Compiles against the pinned libraries (42,828 bytes, 8% of flash).
- Toolchain: see DECISIONS.md. Install with arduino-cli: `lib install --no-deps "<name>@<version>"` for each pinned library.
- Physical arm not yet inspected since the pause: shield, wiring and servo supply unconfirmed.

## Known issues in V3 (fix before any powered motion)
1. **Start-up bug (hardware risk):** setStartPose() doesn't initialise nextStepPose, so the first
   pose/joint command steps every joint up from tick 0. This drives the HS-788HB shoulder below its 0.6 ms minimum.
2. `joint` command: `ticks` is int8_t and overflows above 127, so no valid position can be set.
3. setNextJoint(): no bounds check on the joint index.
4. incrementStep(): the negative-direction test overshoots the target when STEP_SIZE > 1 (latent at STEP_SIZE 1).
5. Startup moves all joints to centre at full speed (blocking). Stay clear of the arm at power-on.

## Next actions
1. Set up the second development machine (clone, IDE, core, pinned libraries) and confirm the same baseline compile.
2. Fix issues 1–3, and add a min/max clamp in setJoint() as a backstop.
3. Inspect the arm hardware and servo supply before powering it.
4. Compare editors: IDE 2 / VS Code + arduino-cli / PyCharm, including SWD debug support.

## Open questions
- Pin core and library versions with arduino-cli sketch.yaml profiles?
- Keep the PCA9685, or drive servo PWM directly from the Due?
- Move Sample_0 (pre-PCB prototype) into the current-sensor shield repo?

## Where things live
- Main sketch: RTP_Gobilda_Robot_Arm_Due_Controller/
- PCA9685 calibration and test sketches: tools/pca9685/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- Build history and write-ups: see README links

## Last session
- Changed: history rebuilt (V1 archive, V2 Jul 2024, V3), repo restructured, docs added, libraries installed.
- Decided: see DECISIONS.md, 2026-12-12 entries (incl. pinned libraries).
- Next: second machine setup, then bug fixes 1–3.
