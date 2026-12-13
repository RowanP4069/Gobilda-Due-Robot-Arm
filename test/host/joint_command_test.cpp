// Host test for the serial `joint` command. It includes the sketch with
// small Arduino stubs so the real parser runs on the build machine.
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

int main() {
  int failures = 0;
  struct { const char *cmd; int joint; int16_t ticks; } cases[] = {
    {"joint 1,351", 0, 351},
    {"joint 2,430", 1, 430},
    {"joint 1,95",  0, 95},
  };
  for (auto &c : cases) {
    for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", c.cmd);
    exec(buf);
    printf("%s -> joint %d = %d (want %d)\n", c.cmd, c.joint + 1,
           nextPose[c.joint], c.ticks);
    if (nextPose[c.joint] != c.ticks) failures++;
  }
  // Out-of-range ticks must be refused, not wrapped into range.
  const char *bad[] = {"joint 1,65836", "joint 1,4294967596", "joint 1,-65236", "joint 3", "joint 257,100", "joint -255,100"};
  for (auto cmd : bad) {
    for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", cmd);
    exec(buf);
    bool unchanged = true;
    for (int i = 0; i < NUM_JOINTS; i++) if (nextPose[i] != -1) unchanged = false;
    printf("%s -> %s\n", cmd, unchanged ? "refused" : "WROTE nextPose");
    if (!unchanged) failures++;
  }
  return failures == 0 ? 0 : 1;
}
