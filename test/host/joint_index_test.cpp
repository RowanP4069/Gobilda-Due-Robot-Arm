// Host test for the joint number check in the serial `joint` command (issue #3).
//
// It builds the real sketch with g++ on a PC, using the stub headers in this
// folder in place of the Arduino core and libraries, then feeds command lines
// straight to exec() and checks what lands in nextPose[]. No board or servo
// power is involved. See README.md for how to build and run it.

// Stub headers from this folder (found first via -Itest/host). They provide
// just enough of the Arduino core and libraries for the sketch to compile.
#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_PWMServoDriver.h"
#include "Adafruit_MPU6050.h"
#include "QTRSensors.h"

// Function prototypes for the sketch.
// The Arduino IDE generates these automatically before compiling an .ino;
// plain g++ does not, so they are listed by hand. Each must match the sketch
// exactly: if a function is added, removed or changes signature, update this
// list (and the same list in the other test files) or the build fails.
// Functions defined before their first use, such as parseLong(), parseJoint()
// and parseTicks(), don't need an entry.
void setupROS();
void setupSerialMonitor();
void setupArduinoDue();
void setupMPU6050();
void setupQTRA();
void setupPCA9685();
void setupRobotArm();
void calcJointStepWait();
void setStartPose();
void setJoint(int8_t joint, int16_t pulseEnd);
void printPose(const char *label, const int16_t pose[6]);
long jointDegreesToTicks(int8_t joint, float degrees);
float jointTicksToDegrees(int8_t joint, int16_t ticks);
bool jointInRange(int8_t joint, long ticks);
void degreesToTicks(const float poseDeg[6], long ticks[6]);
void ticksToDegrees(const int16_t pose[6], float poseDeg[6]);
void updateArmState();
void updateJointState(int8_t joint);
void incrementStep(int16_t joint);
void publishDiagnostics();
void printMPU();
void printQTRA();
void checkInput();
static void exec(char *cmdline);
void setNextJoint(int16_t joint, int16_t ticks);

// Pull in the real sketch source, so the test exercises the code that runs on
// the Due rather than a copy. setup() and loop() are compiled but never called;
// main() below takes their place.
#include "../../RTP_Gobilda_Robot_Arm_Due_Controller/RTP_Gobilda_Robot_Arm_Due_Controller.ino"

// Mark every joint as "not set" (-1) so a test can tell whether exec() wrote one.
static void resetNextPose() {
  for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
}

// True if no joint was written since the last resetNextPose().
static bool nextPoseUnchanged() {
  for (int i = 0; i < NUM_JOINTS; i++) {
    if (nextPose[i] != -1) return false;
  }
  return true;
}

// Run one command that should be refused.
// Returns 0 if nextPose[] was left untouched (pass), 1 if anything was written (fail).
// cmd must be writable: exec() splits it in place with strsep().
static int run(char *cmd) {
  resetNextPose();
  exec(cmd);
  return nextPoseUnchanged() ? 0 : 1;
}

// Prints one line per case and PASS/FAIL at the end.
// Returns 0 if every case passes, 1 otherwise, so scripts can check the result.
int main() {
  int failures = 0;

  // Joint numbers outside 1..6, and a non-number. parseJoint() rejects each
  // one before setNextJoint() is reached; the range check inside setNextJoint()
  // is a second line of defence. Each must be refused and leave nextPose untouched.
  // 308 ticks is valid on every joint, so only the joint number can cause the refusal.
  // The sketch prints its own "ERROR: usage ..." line for each.
  struct { const char *cmd; } bad[] = {
    {"joint 0,308"},
    {"joint 7,308"},
    {"joint x,308"},
  };
  for (auto &c : bad) {
    // Writable copy of the command, since exec() modifies its argument.
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", c.cmd);
    std::cout << c.cmd << " -> ";
    int r = run(buf);
    std::cout << (r == 0 ? "refused, nextPose unchanged\n"
                         : "wrote nextPose, expected a refusal\n");
    failures += r;
  }

  // Control: a valid joint is still applied, so the refusals above aren't
  // just a parser that rejects everything. Joint 3 is array index 2.
  // (Larger tick values are covered in joint_command_test.cpp.)
  {
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "joint 3,308");
    resetNextPose();
    std::cout << "joint 3,308 -> ";
    exec(buf);
    bool ok = nextPose[2] == 308;
    std::cout << "joint 3 = " << (int)nextPose[2] << " (want 308)\n";
    if (!ok) failures++;
  }

  std::cout << (failures == 0 ? "PASS\n" : "FAIL\n");
  return failures == 0 ? 0 : 1;
}
