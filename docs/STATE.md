# State

## Current state
- Controller V3 (July 2024) restored to the repo, unchanged. Compiles against current libraries (43,028 bytes, 8% of flash) on both development machines.
- Toolchain and library versions: see DECISIONS.md.
- Physical arm not yet inspected since the pause: shield, wiring and servo supply unconfirmed.

## Next actions
1. Fix #5, then tag v3.0.1.
2. Inspect the arm hardware and servo supply before powering it.
3. Compare editors: IDE 2 / VS Code + arduino-cli / PyCharm, including SWD debug support.
4. CAD: model the remaining links in FreeCAD as built (base and Links 1–4 done; gripper next), measuring the arm; then link masses and centres of mass for the URDF.

## Open questions
- Pin core and library versions with arduino-cli sketch.yaml profiles?
- Keep the PCA9685, or drive servo PWM directly from the Due?
- Move Sample_0 (pre-PCB prototype) into the current-sensor shield repo?
- Update the Black Magic Probe firmware to v2.1 (project moved to Codeberg; `swdp_scan` → `swd_scan`) before SWD debugging? Check `monitor version` first.

## Where things live
- Bugs and fixes: GitHub issues. Label `hardware-risk` = fix before any powered motion.
- Main sketch: RTP_Gobilda_Robot_Arm_Due_Controller/
- PCA9685 calibration and test sketches: tools/pca9685/
- IMU and reflectance-array tests: experiments/
- Gray-code base encoder disc design: hardware/gray-encoder/
- CAD model, parts list and build scripts: cad/ (goBILDA parts converted locally into cad/vendor/, not committed)
- Build history and write-ups: see README links

## Last session
- Changed: base modelled (steel plate, standoffs, baseplate, hub, shortened servo shaft, thrust bearing), with renders; parts list and CAD README updated.
- Checked: baseplate to shoulder axis re-measured at about 163.7 mm (model 163.0); base servo position in Link 1 confirmed by photo.
- Next: fix #5; model the gripper; recalibrate base zero (PARKED.md).
