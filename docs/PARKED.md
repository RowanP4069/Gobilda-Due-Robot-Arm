# Parked
Not active. Move to STATE.md "Next actions" when picked up (max 5 active).

- Migrate wrist IMU from MPU6050 to BNO085; the getEvent() hang is #9; diagnostic publish rate may be too slow for IMU data (averaging?).
- Use IMU data as positional feedback for the arm. One use: check the wrist's tilt against a stored parked reading before `start`.
- Servo position feedback: tap the internal 5 kOhm pot wiper on each servo (buffered, 3.3 V max, external ADC), so start-up can begin from the arm's actual pose.
- Integrate the 6-channel current sensor shield into the controller.
- I2C fast mode (Wire.setClock(400000)) for the PCA9685 bus.
- Base encoder: confirm QTRX control-pin usage; replace the fixed 500 threshold with calibration.
- Joint step-wait timing uses no-load datasheet speeds; add an allowance for load.
- ROS 2 integration (incl. publishing pose); separate serial and ROS I/O; investigate the Due's second (native) USB port for ROS alongside serial. Options: serial bridge with a ros2_control hardware interface on the PC; micro-ROS on the board (Due is a community port with 96 kB RAM; micro_ros_arduino has no Lyrical branch); or none. MoveIt 2 needs a URDF.
- Commands: cartesian, goto (recorded poses), grip, poseDegrees, jointDegrees. The degree/tick conversions exist but are not range checked: check every joint with jointInRange() before queuing any of the pose.
- Command: `off`, to stop the pulses to all servos (`setPWM(port, 0, 4096)` on every port, as in the zeroing test sketch). The arm may go limp, so use it only when parked or supported. The sketch no longer knows the arm's position afterwards, so the next move must go through `start`.
- Command: `stop`, to halt a move and hold position.
- Command: `speed <percent>`, scaling the duration of whole moves, default 100. Not a per-joint speed cap.
- Trajectories: sequences of poses, each with a duration; all joints start and finish together. Extends the park sequence from #5.
- Make STEP_SIZE adjustable from the command line (requires #4 fixed first).
- Drive servo PWM directly from the board instead of the PCA9685, when moving to the GIGA. Converting the centres and limits to microseconds needs the PCA9685's real PWM period, measured while it is still fitted (calculated: 4.864 µs per tick, against 4.883 nominal).
- ticksToMicros(), for comparing diagnostics with servo specs and the oscilloscope.
- Gripper: durable finger-sleeve material. Outline: hardware/finger-skins/.
- Compare editors: IDE 2 / VS Code + arduino-cli / PyCharm, including SWD debug support.
- Update the Black Magic Probe firmware to v2.1 (project moved to Codeberg; `swdp_scan` is now `swd_scan`) before SWD debugging. Check `monitor version` first.
- SWD debugging with a Black Magic Probe (Due SWD cable, editor support: IDE 2 via local platform.local.txt with servertype bmp).
- Rename experiment folders to consistent names (folder and .ino together).
- Potential migration to Arduino GIGA R1 WiFi (same Mega/Due footprint, 3.3V logic). Pin map checked against current shields: no blockers. A8 current-sensor divider (2.4k/4.7k) checked: worst case 3.31-3.48 V, within the STM32H7 analog-pin limit (VDDA + 0.3 V = 3.6 V). Wire1 (SDA1/SCL1) header position and bus addresses checked: OK. Before switching: set analogReadResolution(10) explicitly; test-compile on the GIGA core. micro-ROS: community GIGA build targets the Mbed core, which is being deprecated in favour of the Zephyr core; check compatibility before relying on it.
- 3D printed skin in stages (joint caps, then half shells, then full shells), by a print service or makerspace, starting with a fit test piece. Check added mass against shoulder torque, servo cooling and cable clearance.
- Wrist rotation zero: the clamping hub sits on a round 1911 shaft with no rotational registration, so zero is lost when the gripper is reattached. Options: witness mark, keyed shaft, printed alignment jig, software zero trim stored in flash.
- Mark the base rotation zero with something more permanent than pen; then set the base model's front direction to match.
- "Parked" LED on the parking station. Suggested pin D26 with 470 ohm or more, not yet checked against the shields.
- Second elbow servo, mirrored on the back of the same shaft, if the arm needs to lift stretched out or carry a payload (the tucked route in park-pose.md covers start and park). Fits in the CAD: at least 18 mm from the wrist servo up to 140 deg of elbow bend; wiring and the back of the gripper not checked. Needs an 80 mm shaft, its own PWM output and current sensor, and a supply above 5 A if both can stall. Main risk: the two servos fighting, as one PCA9685 tick is about 0.73 deg; align them at the coupler clamp, then compare both currents over the full travel with no load. Compare first with a stronger single servo and a spring counterbalance.
