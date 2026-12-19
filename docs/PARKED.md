# Parked
Not active. Move to STATE.md "Next actions" when picked up (max 5 active).

- Migrate wrist IMU from MPU6050 to BNO085; investigate MPU6050 getEvent() hang (possible power issue); diagnostic publish rate may be too slow for IMU data (averaging?).
- Use IMU data as positional feedback for the arm.
- Integrate the 6-channel current sensor shield into the controller.
- I2C fast mode (Wire.setClock(400000)) for the PCA9685 bus.
- Base encoder: confirm QTRX control-pin usage; replace the fixed 500 threshold with calibration.
- Joint step-wait timing uses no-load datasheet speeds; add an allowance for load.
- ROS 2 integration (incl. publishing pose); separate serial and ROS I/O; investigate the Due's second (native) USB port for ROS alongside serial. Options: serial bridge with a ros2_control hardware interface on the PC; micro-ROS on the board (Due is a community port with 96 kB RAM; micro_ros_arduino has no Lyrical branch); or none. MoveIt 2 needs a URDF.
- Commands: cartesian, goto (recorded poses), grip, poseDegrees, jointDegrees (degreesToTicks()/ticksToDegrees() helpers exist, commented out).
- Make STEP_SIZE adjustable from the command line (requires #4 fixed first).
- Drive servo PWM directly from the Due instead of the PCA9685.
- Gripper: durable finger-sleeve material.
- SWD debugging with a Black Magic Probe (firmware update, Due SWD cable, editor support: IDE 2 via local platform.local.txt with servertype bmp).
- Rename experiment folders to consistent names (folder and .ino together).
- Potential migration to Arduino GIGA R1 WiFi (same Mega/Due footprint, 3.3V logic). Pin map checked against current shields: no blockers. A8 current-sensor divider (2.4k/4.7k) checked: worst case 3.31-3.48 V, within the STM32H7 analog-pin limit (VDDA + 0.3 V = 3.6 V). Wire1 (SDA1/SCL1) header position and bus addresses checked: OK. Before switching: set analogReadResolution(10) explicitly; test-compile on the GIGA core. micro-ROS: community GIGA build targets the Mbed core, which is being deprecated in favour of the Zephyr core; check compatibility before relying on it.
- Rebuild the arm's CAD model in FreeCAD (1.0+ for the Assembly workbench); the original Fusion 360 model is lost (not in the Autodesk hub, the Mac's local cache, Hackster or GitHub). Purposes, in order: as-built documentation; link geometry and masses for the URDF that MoveIt 2 needs; a 3D printed skin (check added mass against shoulder torque, servo cooling, cable clearance). Source: STEP files from goBILDA's product pages, matched to the parts lists attached to the iteration 1 write-up. Measure the physical arm, as those lists predate the iteration 2 and 3 changes. Model each link as a sub-assembly with its origin on the joint axis. Start with Link 4 as a trial. Layout: `cad/` holds the FreeCAD assembly, a `parts-list.csv` of goBILDA part numbers and STEP exports of own printed parts; goBILDA STEP files go in `cad/vendor/gobilda/`, which is gitignored (size, and redistribution terms unchecked). Skin in stages: joint caps, then half shells, then full shells; made by a print service or makerspace, starting with a fit test piece.
