#pragma once
// Shared by every host test: builds the real sketch on a PC and provides the test helper functions.
// Function prototypes are listed here once. The Arduino IDE generates them for an .ino, g++ doesn't.
// If a sketch function is added, removed or changes signature, update this list or the build fails.

//Stub libraries (found first via -Itest/host)
  #include "Arduino.h"
  #include "Wire.h"
  #include "Adafruit_PWMServoDriver.h"
  #include "Adafruit_MPU6050.h"

//Sketch function prototypes
  void setupROS();
  void setupSerialMonitor();
  void setupArduinoDue();
  void setupMPU6050();
  void setupPCA9685();
  void setupCurrentSensors();
  void setupZeroAmpsBaseline();
  void setupRobotArm();
  void calcJointStepWait();
  void setJoint(int8_t joint, int16_t pulseEnd);
  void allServosOff();
  void printPose(const char *label, const int16_t pose[6]);
  long jointDegreesToTicks(int8_t joint, float degrees);
  float jointTicksToDegrees(int8_t joint, int16_t ticks);
  bool jointInRange(int8_t joint, long ticks);
  void degreesToTicks(const float poseDeg[6], long ticks[6]);
  void ticksToDegrees(const int16_t pose[6], float poseDeg[6]);
  bool poseEqual(int16_t pose1[6], int16_t pose2[6]);
  void updateArmState();
  void checkForMoveErrors();
  void handleErrors();
  void stopArm();
  void startArmInPark();
  float jointStepWaitNow(int8_t joint);
  void updateJointState(int8_t joint);
  void incrementStep(int16_t joint);
  void publishDiagnostics();
  void printMPU();
  void checkInput();
  static void serialCommandLine(char *cmdline);
  bool readyToQueueMove();
  void setNextJoint(int16_t joint, int16_t ticks);
  float readCurrentSensorRaw(uint8_t j);
  float readCurrentSensor(uint8_t j);
  void startAlarm();
  void stopAlarm();
  void updateAlarm();

//The real sketch, so the tests exercise the code that runs on the Due rather than a copy
  #include "../../RTP_Gobilda_Robot_Arm_Due_Controller/RTP_Gobilda_Robot_Arm_Due_Controller.ino"

//Test helper functions
int failures = 0; // Number of failed checks in this test program

void check(const char *what, bool ok) { // Print one line per check and count the failures
  printf("  %s %s\n", ok ? "ok   " : "WRONG", what);
  if (!ok) failures++;
}

int testResult() { // Print PASS or FAIL. Returned from main(): 0 if every check passed, otherwise 1
  printf("%s\n", failures == 0 ? "PASS" : "FAIL");
  return failures == 0 ? 0 : 1;
}

void typeCommand(const char *command) { // Type a command line, ending in CR, and let the sketch read it
  sim_serialOut = ""; // Keep only what the sketch prints from here on
  sim_serialIn = command;
  sim_serialIn += "\r";
  checkInput();
}

bool printed(const char *text) { // True if the sketch has printed this text since the last command or reboot
  return sim_serialOut.find(text) != string::npos;
}

void clearNextPose() { // Mark every joint as not set (-1), to show whether a command queued anything
  for (int8_t i = joint1; i < NUM_JOINTS; i++) nextPose[i] = -1;
}

bool nextPoseClear() { // True if no joint has been queued since clearNextPose()
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    if (nextPose[i] != -1) return false;
  }
  return true;
}
