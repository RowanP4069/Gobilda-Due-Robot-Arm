# Parked
Not active. Move to STATE.md "Next actions" when picked up (max 5 active).

- Migrate wrist IMU from MPU6050 to BNO085; investigate MPU6050 getEvent() hang (possible power issue).
- Integrate the 6-channel current sensor shield into the controller.
- Base encoder: confirm QTRX control-pin usage; replace the fixed 500 threshold with calibration.
- ROS integration; investigate the Due's second (native) USB port for ROS alongside serial.
- Commands: cartesian, goto (recorded poses), grip.
- Drive servo PWM directly from the Due instead of the PCA9685.
- Gripper: durable finger-sleeve material.
- SWD debugging with a Black Magic Probe (firmware update, Due SWD cable, editor support).
- Rename experiment folders to consistent names (folder and .ino together).
