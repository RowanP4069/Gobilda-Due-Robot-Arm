# State

## Current state
- Controller V3 (July 2024) restored to the repo, with fixes since. Compiles against current libraries on both development machines.
- Toolchain and library versions: see DECISIONS.md.

## Next actions
1. Fix #5, then tag v3.0.1.
2. CAD: base, Links 1–4 and gripper modelled as built, and assembled in `cad/arm.FCStd` with adjustable joint angles (no limits yet). Next: link masses and centres of mass for the URDF; fill in the blank Link 4 quantities in `parts-list.csv`.
3. Park bucket: finish and test the card prototype, then make it in aluminium. See park-pose.md.

## Open questions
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
- Changed: joint 6 limits set to the gripper servo's measured travel; #9 opened (MPU6050 pointers).
- Decided: park pose #1, sequenced lift, no general speed cap, keep the joint 6 servo.
- In progress: card prototype of the park bucket; gripper finger refit.
- Next: confirm the #5 design, then write it; test the bucket.
