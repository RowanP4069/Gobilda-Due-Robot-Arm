// Host test for the joint index check in the serial `joint` command (issue #3).
// It includes the real sketch with small Arduino stubs, so the real parser runs
// on the build machine.
#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_PWMServoDriver.h"
#include "Adafruit_MPU6050.h"
#include "QTRSensors.h"
// The Arduino IDE generates these prototypes; a plain C++ build needs them.
void setupROS();
void setupSerialMonitor();
void setupArduinoDue();
void setupMPU6050();
void setupQTRA();
void setupPCA9685();
void setupRobotArm();
void checkConfigSymmetry();
void calcJointStepWait();
void setStartPose();
void setJoint(int8_t joint, int16_t pulseEnd);
void printPose(char label[12], int16_t pose[6]);
void degreesToTicks(int16_t poseDeg[6], int16_t pose[6]);
void ticksToDegrees(int16_t pose[6], int16_t poseDeg[6]);
void updateArmState();
void updateJointState(int8_t joint);
void incrementStep(int16_t joint);
void publishDiagnostics();
void printMPU();
void printQTRA();
void checkInput();
static void exec(char *cmdline);
void setNextJoint(int16_t joint, int16_t ticks);

#include "../../RTP_Gobilda_Robot_Arm_Due_Controller/RTP_Gobilda_Robot_Arm_Due_Controller.ino"

static void resetNextPose() {
  for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
}

static bool nextPoseUnchanged() {
  for (int i = 0; i < NUM_JOINTS; i++) {
    if (nextPose[i] != -1) return false;
  }
  return true;
}

static int run(char *cmd) {
  resetNextPose();
  exec(cmd);
  return nextPoseUnchanged() ? 0 : 1;
}

int main() {
  int failures = 0;

  // joint 0, joint 7 and joint x all reach setNextJoint() with an index outside
  // 0..NUM_JOINTS-1. Each must be refused and must leave nextPose untouched.
  struct { const char *cmd; } bad[] = {
    {"joint 0,100"},
    {"joint 7,100"},
    {"joint x,100"},
  };
  for (auto &c : bad) {
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", c.cmd);
    std::cout << c.cmd << " -> ";
    int r = run(buf);
    std::cout << (r == 0 ? "refused, nextPose unchanged\n"
                         : "wrote nextPose, expected a refusal\n");
    failures += r;
  }

  // Control: a valid joint is still applied. 100 stays inside int8_t, which
  // the command parser uses for ticks until issue #2 is fixed.
  {
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "joint 3,100");
    resetNextPose();
    std::cout << "joint 3,100 -> ";
    exec(buf);
    bool ok = nextPose[2] == 100;
    std::cout << "joint 3 = " << (int)nextPose[2] << " (want 100)\n";
    if (!ok) failures++;
  }

  std::cout << (failures == 0 ? "PASS\n" : "FAIL\n");
  return failures == 0 ? 0 : 1;
}
