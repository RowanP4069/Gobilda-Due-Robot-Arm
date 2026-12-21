# State

## Current state
- Controller V3 (July 2024) restored to the repo, unchanged. Compiles against current libraries (43,028 bytes, 8% of flash) on both development machines.
- Toolchain and library versions: see DECISIONS.md.
- Physical arm not yet inspected since the pause: shield, wiring and servo supply unconfirmed.

## Next actions
1. Fix #5, then tag v3.0.1.
2. Inspect the arm hardware and servo supply before powering it.
3. Compare editors: IDE 2 / VS Code + arduino-cli / PyCharm, including SWD debug support.
4. CAD: base, Links 1–4 and gripper modelled as built, and assembled in `cad/arm.FCStd` with adjustable joint angles (no limits yet). Next: link masses and centres of mass for the URDF.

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
- Changed: gripper modelled as three sub-assemblies (body, driven finger, idle finger); wrist shaft and clamping hub moved to it from Link 4; parts list, renders and CAD README updated.
- Checked: wrist hub seats on the pillow block bearing (channel top to bracket 14.7 mm measured, model 15.0); base hub orientation confirmed.
- Found: finger gears mesh half a tooth off, so parallel fingers both lean 1.5° to the servo side; allow for it in the URDF and finger calibration.
- Next: fix #5; link masses and centres of mass.
