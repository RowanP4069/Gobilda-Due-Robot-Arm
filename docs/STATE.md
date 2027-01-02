# State

## Current state
- Controller V3 (July 2024) restored to the repo, with fixes since. Compiles against current libraries on both development machines.
- Toolchain and library versions: see DECISIONS.md.

## Next actions
1. On the scope, with servo power off: measure the PCA9685 PWM period.
2. Bench test #5 and #9, which are fixed in code. First with the servo supply off: diagnostics print without hanging (#9), and `start` reports an unparking failure. Then with the supply on: `start` runs to vertical (#5). Then tag v3.0.1 and add a `park` command, allowing time for the arm to settle before the park switch is read.
3. Parking station: card prototype measured and model updated. Do the two checks left in `hardware/parking-station/README.md`, then print.
4. Finger skins V2 (fitted): remeasure joint 6 closed (214 ticks with V1).
5. CAD: base, Links 1–4 and gripper modelled as built, and assembled in `cad/arm.FCStd` with adjustable joint angles (no limits yet). Next: link masses and centres of mass for the URDF; fill in the blank Link 4 quantities in `parts-list.csv`. Measured so far: idle finger (gear, hub, V1 skins, screws) 45 g, centre of mass about 25 mm from its shaft axis; its shaft and collar 17.5 g; flanged bearings 6.7 g the pair.

## Open questions
- Are the servos on joints 1, 3, 4 and 5 clamped short of their rated travel, like joint 6? The park pose and the route from it are within reach; full travel is not tested.
- Pin core and library versions with arduino-cli sketch.yaml profiles?

## Where things live
- Bugs and fixes: GitHub issues. Label `hardware-risk` = fix before any powered motion.
- Main sketch, with its call tree and state diagrams: RTP_Gobilda_Robot_Arm_Due_Controller/
- Host tests, which run the main sketch on a PC: test/host/
- PCA9685 calibration and test sketches: tools/pca9685/
- Park to vertical test sketch, with tilt and current readings: tools/Joint_Angle_Test/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- Gripper finger skin template (foam core, V2): hardware/finger-skins/
- Parking station (3D print, draft): hardware/parking-station/
- Park pose and bucket design: docs/park-pose.md
- CAD model, parts list and build scripts: cad/ (goBILDA's STEP files in cad/vendor/gobilda/; converted and modified parts are regenerated locally, not committed)
- Build history and write-ups: see README links

## Last session
- Changed: the main sketch now stays off at boot, and `start` runs the recorded poses from park to vertical with overload, park switch and alarm handling (#5). MPU6050 sensor pointers set (#9). Host tests rebuilt.
- Tested: host tests pass and the sketch compiles for the Due. Buzzer tested on a breadboard.
- Decided: start and park are lists of poses in `recordedPose`; on an unrecoverable error, sound the alarm and turn the servos off.
- Not done: the controller sketch still hasn't been run on the arm. No `park` command yet. Joint 6 closed with the V2 skins.
- Next: bench test #5 and #9.
