# Gobilda-Due-Robot-Arm
Arduino Due controller for a five-revolute-joint (RRRRR) robot arm built from goBILDA parts,
with servos driven through an Adafruit PCA9685 I2C PWM board.

**Status:** restarted December 2026 after a pause. See [docs/STATE.md](docs/STATE.md).

> ⚠️ The current controller (V3) has a known start-up bug that can drive the shoulder servo
> outside its safe pulse range. Do not run motion commands with servo power on until it is fixed.

## Layout
| Folder | Contents |
|---|---|
| `RTP_Gobilda_Robot_Arm_Due_Controller/` | Main controller sketch |
| `tools/pca9685/` | PCA9685 oscillator calibration and servo test sketches |
| `tools/Joint_Angle_Test/` | Moves the arm from park to vertical in steps, with tilt and servo current readings |
| `experiments/` | MPU6050 and QTRX reflectance-array tests |
| `hardware/gray-encoder/` | Gray-code base encoder disc (LaTeX and PDF), encoding spreadsheet |
| `hardware/parking-station/` | 3D-printed station that holds the parked arm (draft): STL, STEP and source |
| `archive/` | Earlier controller versions |
| `docs/` | State, decisions, parked ideas |

## Build
Arduino IDE 2, board **Arduino Due (Programming Port)**, Arduino SAM Boards core.
Libraries: Adafruit PWM Servo Driver, Adafruit MPU6050 (+ Unified Sensor, BusIO), Pololu QTRSensors.

## Write-ups
- Iteration 1: https://www.hackster.io/rpatterson/gobilda-robot-arm-mechanical-design-iteration-1-3051ac
- Iteration 2: https://www.hackster.io/rpatterson/gobilda-robot-arm-iteration-2-e67027
- Iteration 3: https://www.hackster.io/rpatterson/gobilda-geared-robot-arm-iteration-3-01f0ce
- Braccio Due shield: https://www.hackster.io/rpatterson/diy-braccio-robot-arm-shield-for-arduino-due-3dac5c
- Current sensor shield: https://www.hackster.io/rpatterson/arduino-due-6-channel-servo-current-sensor-shield-6fad15
  (code and PCB: https://github.com/RowanP4069/Arduino_Due_6-channel_Servo_Current_Sensor_Shield)

## Licence
LGPL-2.1, see LICENSE. This does not cover goBILDA's STEP files in `cad/vendor/gobilda/`, which are included with goBILDA's permission; see the [notice](cad/vendor/gobilda/NOTICE.md).
