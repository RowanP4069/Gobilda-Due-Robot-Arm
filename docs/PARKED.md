# Parked
Not active. Move to STATE.md "Next actions" when picked up (max 5 active).

- Migrate wrist IMU from MPU6050 to BNO085; investigate MPU6050 getEvent() hang (possible power issue); diagnostic publish rate may be too slow for IMU data (averaging?).
- Use IMU data as positional feedback for the arm.
- Integrate the 6-channel current sensor shield into the controller.
- I2C fast mode (Wire.setClock(400000)) for the PCA9685 bus.
- Base encoder: confirm QTRX control-pin usage; replace the fixed 500 threshold with calibration.
- Joint step-wait timing uses no-load datasheet speeds; add an allowance for load.
- ROS integration (incl. publishing pose); separate serial and ROS I/O; investigate the Due's second (native) USB port for ROS alongside serial.
- Commands: cartesian, goto (recorded poses), grip, poseDegrees, jointDegrees (degreesToTicks()/ticksToDegrees() helpers exist, commented out).
- Make STEP_SIZE adjustable from the command line (requires #4 fixed first).
- Drive servo PWM directly from the Due instead of the PCA9685.
- Gripper: durable finger-sleeve material.
- SWD debugging with a Black Magic Probe (firmware update, Due SWD cable, editor support: IDE 2 via local platform.local.txt with servertype bmp).
- Rename experiment folders to consistent names (folder and .ino together).
- Potential migration to Arduino GIGA R1 WiFi (same Mega/Due footprint, 3.3V logic). Pin map checked against current shields: no blockers. Before switching: confirm worst-case A8 voltage (A8 is analog-only on the GIGA; check its tolerance); confirm SDA1/SCL1 (Wire1) header position; set analogReadResolution(10) explicitly; re-scope the mux select lines; test-compile on the GIGA core.
