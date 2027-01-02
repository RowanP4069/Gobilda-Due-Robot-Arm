// Host test for the arm state machine: setup, start, moving, parking, errors and the alarm (issue #5).
// Runs the sketch's own setup() and loop(), one simulated millisecond per loop.
#include "host_test.h"

//Simulated arm
  #define SENSOR_OPEN_DEGREES 60    // Shoulder angle at which the gripper leaves the park switch (assumed, not measured)
  #define START_MS 40000            // Longer than the start trajectory takes (about 27 s)
  #define STALL_AMPS 2.3            // Elbow stall current seen on the bench
  bool sim_servoSupply = true;      // false = the servos have no power, so the arm stays where it is
  unsigned long lastChange[NUM_JOINTS]; // When each servo's ticks last changed
  unsigned long shortestStepMs;     // Shortest time seen between two steps of any joint
  int biggestStep;                  // Biggest step seen on any joint, in ticks

void reboot() { // Restore the sketch's variables to their power-on values, as a reset would, then run setup()
  armState = arm_Idle;
  armError = arm_error_None;
  errorHandled = false;
  alarmState = alarm_Off;
  activeTrajectory = nullptr;
  waypointIndex = 0;
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    jointState[i] = joint_Idle;
    prevStepTime[i] = 0;
    cur_readOverSince[i] = 0;
    sim_amps[i] = 0;
  }
  sim_serialOut = "";
  setup();
}

void powerOnParked() { // Everything connected and the arm in its parking station
  sim_parkSwitch = PARKED;
  sim_PCA9685found = true;
  sim_MPU6050found = true;
  sim_servoSupply = true;
  reboot();
}

bool servosOff() { // True if every servo output is off
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    if (sim_pwmTicks[pwmPort[i]] != PWM_FULL_OFF) return false;
  }
  return true;
}

void runArm(unsigned long ms) { // Run loop() for a time, with the park switch following the shoulder
  for (unsigned long t = 0; t < ms; t++) {
    uint16_t before[NUM_JOINTS];
    for (int8_t i = joint1; i < NUM_JOINTS; i++) before[i] = sim_pwmTicks[pwmPort[i]];
    loop();
    for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Measure the steps, leaving out switching on and off
      uint16_t now = sim_pwmTicks[pwmPort[i]];
      if (now == before[i] || now == PWM_FULL_OFF || before[i] == PWM_FULL_OFF) continue;
      biggestStep = max(biggestStep, abs(now - before[i]));
      shortestStepMs = min(shortestStepMs, sim_millis - lastChange[i]);
      lastChange[i] = sim_millis;
    }
    if (sim_servoSupply && !servosOff()) {
      float shoulder = jointTicksToDegrees(joint2, sim_pwmTicks[pwmPort[joint2]]);
      sim_parkSwitch = (shoulder > SENSOR_OPEN_DEGREES) ? PARKED : !PARKED;
    }
    sim_millis++;
  }
}

void startToVertical() { // Power on, type start and wait for the arm to reach vertical
  powerOnParked();
  typeCommand("start");
  runArm(START_MS);
}

void checkError(errorType expected, const char *message) { // In arm_Error for the expected reason, with the servos off
  check("arm_Error", armState == arm_Error);
  check("expected armError", armError == expected);
  check("message printed", printed(message));
  check("servos off", servosOff());
}

// ****************************** setup
void testSetup() {
  printf("Setup, parked\n");
  powerOnParked();
  check("arm_Parked", armState == arm_Parked);
  check("servos off", servosOff());
  check("pose arrays start at parked", poseEqual(targetPose, recordedPoseTicks[parked])
        && poseEqual(nextPose, recordedPoseTicks[parked]) && poseEqual(nextStepPose, recordedPoseTicks[parked]));
  check("MPU6050 sensor pointers set (issue #9)", mpu_temp != nullptr && mpu_accel != nullptr && mpu_gyro != nullptr);
  if (mpu_temp == nullptr) mpu_temp = mpu.getTemperatureSensor();      // Set any that are missing, so that
  if (mpu_accel == nullptr) mpu_accel = mpu.getAccelerometerSensor();  // printMPU() can't crash the tests
  if (mpu_gyro == nullptr) mpu_gyro = mpu.getGyroSensor();             // that follow
  runArm(20000);
  check("still parked with servos off 20 s later", armState == arm_Parked && servosOff());

  printf("Setup, not parked\n");
  powerOnParked();
  sim_parkSwitch = !PARKED;
  reboot();
  runArm(10);
  checkError(arm_error_NotParkedAtSetup, "not parked at start-up");
  typeCommand("start");
  runArm(1000);
  check("start refused", printed("start command ignored") && servosOff());

  printf("Setup, no PCA9685\n");
  powerOnParked();
  sim_PCA9685found = false;
  reboot();
  runArm(10);
  checkError(arm_error_PCA9685notFound, "PCA9685 servo controller not found");

  printf("Setup, no MPU6050\n");
  powerOnParked();
  sim_MPU6050found = false;
  reboot();
  runArm(10);
  checkError(arm_error_MPU6050notFound, "MPU6050 motion sensor not found");

  printf("Current sensor calibration when not parked\n");
  startToVertical();
  setupCurrentSensors();
  runArm(10);
  checkError(arm_error_calibrateACS712whenNotParked, "Current sensors not calibrated");
}

// ****************************** start
void testStart() {
  printf("Start\n");
  powerOnParked();
  shortestStepMs = START_MS;
  biggestStep = 0;
  typeCommand("start");
  check("servos on at the park pose", sim_pwmTicks[pwmPort[joint2]] == recordedPoseTicks[parked][joint2]);
  bool inOrder = true;
  for (uint8_t w = 0; w < startTrajectory.count; w++) { // Every waypoint is reached, in order
    unsigned long timeout = sim_millis + START_MS;
    while (!poseEqual(nextStepPose, recordedPoseTicks[startTrajectory.points[w].pose]) && sim_millis < timeout) runArm(1);
    if (sim_millis >= timeout) inOrder = false;
  }
  runArm(1000);
  check("every waypoint reached in order", inOrder);
  check("arm_Idle at vertical, trajectory finished", armState == arm_Idle && activeTrajectory == nullptr
        && poseEqual(nextStepPose, recordedPoseTicks[vertical]));
  check("no step bigger than STEP_SIZE", biggestStep == STEP_SIZE);
  check("no step sooner than WAYPOINT_MS", shortestStepMs >= WAYPOINT_MS * STEP_SIZE);

  typeCommand("start");
  check("second start refused", printed("start command ignored") && activeTrajectory == nullptr);

  printf("Start, arm lifted off the park switch after setup\n");
  powerOnParked();
  sim_parkSwitch = !PARKED;
  typeCommand("start");
  runArm(1000);
  check("start refused, servos still off", printed("start command ignored") && servosOff());

  printf("Start, servo supply off\n");
  powerOnParked();
  sim_servoSupply = false;
  typeCommand("start");
  runArm(3000);
  checkError(arm_error_UnparkingFail, "Unparking failed");
}

// ****************************** current overload
void testOverload() {
  printf("Overload during start\n");
  powerOnParked();
  typeCommand("start");
  runArm(8000);
  sim_amps[joint3] = STALL_AMPS;
  runArm(overload_MS - 50);
  check("no error before overload_MS", armState != arm_Error);
  runArm(100);
  checkError(joint_error_CurrentOverload, "Overload on joint 3");
  check("trajectory cleared", activeTrajectory == nullptr);

  printf("Overload after a fast typed move, arm already idle\n");
  startToVertical();
  typeCommand("joint 3,439");
  sim_amps[joint3] = STALL_AMPS;
  runArm(400);
  check("arm_Idle before overload_MS", armState == arm_Idle);
  runArm(400);
  checkError(joint_error_CurrentOverload, "Overload on joint 3");

  printf("Short current spikes\n");
  startToVertical();
  typeCommand("joint 3,439");
  sim_amps[joint3] = STALL_AMPS;
  runArm(400); // First spike lasts until the arm is idle
  sim_amps[joint3] = 0;
  runArm(60000);
  typeCommand("joint 3,309");
  sim_amps[joint3] = STALL_AMPS;
  runArm(20); // Second spike, a minute later
  sim_amps[joint3] = 0;
  runArm(1000);
  check("two spikes a minute apart are not an overload", armState == arm_Idle);

  printf("Each joint's current sensor\n");
  for (int8_t i = joint1; i < NUM_JOINTS; i++) { // The overload must be reported against the right joint
    startToVertical();
    sim_amps[i] = STALL_AMPS;
    runArm(1000);
    char message[40];
    snprintf(message, sizeof(message), "Overload on joint %d", i + 1);
    check(message, printed(message) && jointState[i] == joint_Error);
  }
}

// ****************************** park
void testPark() { //ToDo: type the park command once it's added
  printf("Park\n");
  startToVertical();
  activeTrajectory = &parkTrajectory;
  waypointIndex = 0;
  runArm(START_MS);
  check("arm_Parked", armState == arm_Parked);
  check("servos off", servosOff());
  typeCommand("start");
  runArm(START_MS);
  check("can start again", armState == arm_Idle && poseEqual(nextStepPose, recordedPoseTicks[vertical]));

  printf("Park, park switch not pressed\n");
  startToVertical();
  sim_servoSupply = false; // The arm stops following, so the switch stays open
  activeTrajectory = &parkTrajectory;
  waypointIndex = 0;
  runArm(START_MS);
  checkError(arm_error_ParkPoseButNoSensor, "park sensor is off");
}

// ****************************** alarm
void testAlarm() {
  printf("Alarm\n");
  powerOnParked();
  sim_servoSupply = false;
  typeCommand("start"); // Unparking fails, which sounds the alarm
  runArm(3000);
  int beeps = 0;
  for (int t = 0; t < 4 * ALARM_BEEP_MS; t++) { // Count the times the buzzer switches on
    int before = sim_pin[BUZZER_PIN];
    runArm(1);
    if (before == 0 && sim_pin[BUZZER_PIN] == BUZZER_DUTY) beeps++;
  }
  check("two beeps in four beep lengths", beeps == 2);
  stopAlarm();
  runArm(1000);
  check("silent after stopAlarm()", sim_pin[BUZZER_PIN] == 0);
}

int main() {
  testSetup();
  testStart();
  testOverload();
  testPark();
  testAlarm();
  return testResult();
}
