# Decisions
One dated line each. All entries are Rowan's call.

- 2026-12-12 — Toolchain: Arduino IDE 2.3.11; Arduino SAM Boards core 1.6.12 (bundles arm-none-eabi-gcc 4.8.3-2014q1).
- 2026-12-12 — Multi-machine workflow: one clone per machine, synced via GitHub.
- 2026-12-12 — Master copy for the restart is the July 2024 working copy (V3), not the 2022 GitHub dev branch.
- 2026-12-12 — Keep existing GitHub commits; rebuild 2022–2024 history on top with original dates; V1 kept as archive/v1-class-based.
- 2026-12-12 — Single-branch workflow on main; dev branch merged into main.
- 2026-12-12 — Main sketch name has no version suffix (RTP_Gobilda_Robot_Arm_Due_Controller); Git tracks versions.
- 2026-12-12 — Layout: main sketch at root; tools/, experiments/, hardware/, archive/, docs/.
- 2026-12-12 — Current-sensor shield code stays in its own repo (Arduino_Due_6-channel_Servo_Current_Sensor_Shield), not duplicated here.
- 2026-12-12 — Repo docs are public: engineering content only.
- 2026-12-12 — Libraries pinned to July 2024 versions for the baseline (Adafruit PWM Servo Driver 3.0.2, Adafruit MPU6050 2.2.6, Adafruit Unified Sensor 1.1.14, Adafruit BusIO 1.16.1, QTRSensors 4.0.0); upgrade one at a time later.
- 2026-12-12 — Libraries upgraded one at a time from the pinned baseline, each compiling cleanly: Adafruit PWM Servo Driver 3.0.3, Adafruit MPU6050 2.2.9, Adafruit Unified Sensor 1.2.0, Adafruit BusIO 1.17.4, QTRSensors 4.0.0 (43,028 bytes). Supersedes the pinned-versions entry.
- 2026-12-12 — Bugs tracked as GitHub issues (bug text lives only in the issue; STATE.md references issue numbers). Ideas stay in PARKED.md.
- 2026-12-12 — Versioning: SemVer, annotated vX.Y.Z tags; v2.0.0 and v3.0.0 tagged retrospectively; next is v3.0.1 for #1–#3.
- 2026-12-13: Host tests: adopt the test/host harness (Arduino stubs, g++).
- 2026-12-16 — v3.0.1 scope extended to include #5 (start-up full-speed move); amends the 2026-12-12 versioning entry.
- 2026-12-19 — STATE.md no longer lists known issues; GitHub issues are the only record. Issues that must be fixed before any powered motion carry the `hardware-risk` label. Amends the 2026-12-12 bugs entry.
- 2026-12-19 — CAD: assemblies link to locally converted goBILDA part files in cad/vendor/ (not committed); no licence found permitting redistribution of goBILDA STEP files.
- 2026-12-19 — CAD frames: each link's origin on its parent joint axis. Arm frame (REP 103): X front (side the shoulder servo label faces), Y left, Z up, with the arm upright and base rotation at zero.
- 2026-12-20 — CAD: commit PNG renders of each link (several views) in cad/renders/; goBILDA source and converted part files stay uncommitted pending goBILDA's reply. Amends the 2026-12-19 CAD entry.
- 2026-12-20 — CAD dimensions: where goBILDA parts are bolted through their own holes, positions come from published goBILDA geometry and the holes used; measurements identify the holes and check the result (to ~1 mm). Measured values are used for continuous adjustments (clamps on shafts, slots, angles), non-goBILDA and modified parts.
- 2026-12-21 — CAD link boundaries: a joint's shaft goes with the servo that turns it; a hub goes with the link it is bolted to; a bearing goes with the part it is fitted into. Settled joint by joint as each link is modelled.
- 2026-12-21 — CAD link boundaries split at the actuator output: everything fixed to the output side (servo spline, or the driven gear at a gear mesh) goes with the child link, including shafts, couplers, hubs, clamps and driven gears; the actuator body and its pinion stay with the parent. Gear ratios belong in the joint transmission, not the link geometry. Bearings still go with the part they are fitted into. Amends the earlier 2026-12-21 boundary entry.
- 2026-12-21 — CAD link boundary at the base rotation joint: the servo body turns with Link 1 and its output is fixed to the baseplate, so the servo shaft (1911) and hub (1301) go in the base. Amends the actuator-output entry: output-side parts go with the link the output is fixed to, parent or child.
- 2026-12-24 — CAD: commit goBILDA's unmodified STEP files for the as-built arm (35 parts) in cad/vendor/gobilda/, with goBILDA's permission (2026-12-21) and a notice; they are not covered by the repo licence. Converted and modified part files stay uncommitted, as the scripts regenerate them. Amends the 2026-12-19 and 2026-12-20 CAD entries that keep the goBILDA files uncommitted.
