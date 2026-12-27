# State

## Current state
- Controller V3 (July 2024) restored to the repo, with fixes since. Compiles against current libraries on both development machines.
- Toolchain and library versions: see DECISIONS.md.

## Next actions
1. On the arm: confirm `jointDirection` for each joint, and measure degrees per tick to check `degPerTick`. On the scope, with servo power off: measure the PCA9685 PWM period.
2. Fix #5, then tag v3.0.1. Includes a minimal `start` and `park` sequence with a duration per step; the poses are in `recordedPose`. #10 needs the same all-or-nothing pose check.
3. Parking station: on the parked card prototype, measure the sizes listed in `hardware/parking-station/README.md`. Update the model, then print.
4. Finger skins V2: cut and fit, then remeasure joint 6 closed (214 ticks with V1).
5. CAD: base, Links 1–4 and gripper modelled as built, and assembled in `cad/arm.FCStd` with adjustable joint angles (no limits yet). Next: link masses and centres of mass for the URDF; fill in the blank Link 4 quantities in `parts-list.csv`. Measured so far: idle finger (gear, hub, V1 skins, screws) 45 g, centre of mass about 25 mm from its shaft axis; its shaft and collar 17.5 g; flanged bearings 6.7 g the pair.

## Open questions
- #5, proposed and not yet agreed: (a) no servo pulses at boot, wait for a typed `start`; (b) only `start` and `park` move slowly, about 20 degrees/s; (c) `start` asks whether the arm is parked and waits for `y`, until the bucket switch replaces it.
- Are the servos on joints 1, 3, 4 and 5 clamped short of their rated travel, like joint 6? Not tested. The park pose needs about 95 degrees at the elbow.
- Pin core and library versions with arduino-cli sketch.yaml profiles?

## Where things live
- Bugs and fixes: GitHub issues. Label `hardware-risk` = fix before any powered motion.
- Main sketch: RTP_Gobilda_Robot_Arm_Due_Controller/
- PCA9685 calibration and test sketches: tools/pca9685/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- Gripper finger skin template (foam core, V2): hardware/finger-skins/
- Parking station (3D print, draft): hardware/parking-station/
- Park pose and bucket design: docs/park-pose.md
- CAD model, parts list and build scripts: cad/ (goBILDA's STEP files in cad/vendor/gobilda/; converted and modified parts are regenerated locally, not committed)
- Build history and write-ups: see README links

## Last session
- Changed: new centres and limits in the sketch; symmetry check removed; four recorded poses and the conversions in degrees; host tests updated and extended.
- Decided: poses in degrees, ticks internally; vertical is pose 0; keep the PCA9685 until the GIGA.
- Opened: #10 (`pose` command validation). Parked: trajectories, `speed`, `stop`.
- Not done: joint directions, and the range test on joints 1, 3, 4 and 5. The new sketch compiles and passes the host tests, but hasn't been run on the arm.
- Next: finish and check the park bucket prototype, then action 1.
