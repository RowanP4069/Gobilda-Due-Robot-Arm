# State

## Current state
- Controller V3 (July 2024) restored to the repo, with fixes since. Compiles against current libraries on both development machines.
- Toolchain and library versions: see DECISIONS.md.

## Next actions
1. Put the new centres, limits and trims in the sketch (see DECISIONS.md). Joints 1–5 are zeroed at 308, 301, 309, 317 and 308 ticks: trims 0, -7, +1, +9 and 0 from 308. Two host tests use ticks below the new minimum of 103 and need new values: `joint 1,95` and `joint 3,100`.
2. Fix #5, then tag v3.0.1. Poses are drafted in park-pose.md.
3. Park bucket: finish the card prototype, then check the servo gap, the seat heights and whether the unpowered arm stays put. Then choose the material.
4. Finger skins V2: cut and fit, then remeasure joint 6 closed (214 ticks with V1).
5. CAD: base, Links 1–4 and gripper modelled as built, and assembled in `cad/arm.FCStd` with adjustable joint angles (no limits yet). Next: link masses and centres of mass for the URDF; fill in the blank Link 4 quantities in `parts-list.csv`. Measured so far: idle finger (gear, hub, V1 skins, screws) 45 g, centre of mass about 25 mm from its shaft axis; its shaft and collar 17.5 g; flanged bearings 6.7 g the pair.

## Open questions
- #5, proposed and not yet agreed: (a) no servo pulses at boot, wait for a typed `start`; (b) only `start` and `park` move slowly, about 20 degrees/s; (c) `start` asks whether the arm is parked and waits for `y`, until the bucket switch replaces it.
- Are the servos on joints 1, 3, 4 and 5 clamped short of their rated travel, like joint 6? Not tested. The park pose needs about 95 degrees at the elbow.
- Pin core and library versions with arduino-cli sketch.yaml profiles?
- Keep the PCA9685, or drive servo PWM directly from the Due?

## Where things live
- Bugs and fixes: GitHub issues. Label `hardware-risk` = fix before any powered motion.
- Main sketch: RTP_Gobilda_Robot_Arm_Due_Controller/
- PCA9685 calibration and test sketches: tools/pca9685/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- Gripper finger skin template (foam core, V2): hardware/finger-skins/
- Park pose and bucket design: docs/park-pose.md
- CAD model, parts list and build scripts: cad/ (goBILDA's STEP files in cad/vendor/gobilda/; converted and modified parts are regenerated locally, not committed)
- Build history and write-ups: see README links

## Last session
- Changed: joints 1–5 zeroed at the zero pose in kinematics.md and rechecked with the support slack (joint 5 re-clamped after that). Joints 1 and 5 clamp on round shafts, so need no trim.
- Learned: joint 5's zero must have the gripper gears facing the arm's front. Facing right, parking would need 180 degrees, beyond the servo's 150.
- Parked: `off` command.
- Not done: joint directions, and the range test on joints 1, 3, 4 and 5.
- Next: the sketch changes in action 1. Until then the sketch still starts at the old centres, at full speed (#5).
