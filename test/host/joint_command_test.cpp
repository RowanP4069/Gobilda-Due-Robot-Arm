// Host test for the serial `joint` command: tick values (issue #2) and the
// joint number (issue #3).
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

// Prints one line per case and PASS/FAIL at the end.
// Returns 0 if every case passes, 1 otherwise, so scripts can check the result.
int main() {
  int failures = 0;

  // Valid commands: the typed ticks must reach nextPose[] unchanged.
  // `joint` is the array index (typed joint number - 1).
  // 351 and 430 are above 127, so they would have wrapped before the #2 fix.
  struct { const char *cmd; int joint; int16_t ticks; } cases[] = {
    {"joint 1,351", 0, 351},
    {"joint 2,430", 1, 430},
    {"joint 1,103", 0, 103},  // jointMin, the lowest accepted value
  };
  for (auto &c : cases) {
    // -1 marks "not set"; start each case from a clean nextPose[].
    for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
    // exec() modifies its argument (strsep), so pass a writable copy,
    // not the string literal.
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", c.cmd);
    exec(buf);
    printf("%s -> joint %d = %d (want %d)\n", c.cmd, c.joint + 1,
           nextPose[c.joint], c.ticks);
    if (nextPose[c.joint] != c.ticks) failures++;
  }

  // Invalid commands: each must be refused and leave every joint unset.
  //   65836, 4294967596 : ticks that would wrap into 0..4095 if narrowed first
  //   -65236            : negative ticks that would wrap the same way
  //   joint 3           : no comma, so no ticks field at all
  //   257, -255         : joint numbers that wrap to valid indexes in an int8_t
  //   102, 514          : one tick outside joint 1's limits (103 to 513)
  // The joint number cases use 308 ticks, valid on every joint, so only the
  // joint number can cause the refusal.
  // The sketch prints its own "ERROR: ..." line before each result.
  const char *bad[] = {"joint 1,65836", "joint 1,4294967596", "joint 1,-65236", "joint 3", "joint 257,308", "joint -255,308", "joint 1,102", "joint 1,514"};
  for (auto cmd : bad) {
    for (int i = 0; i < NUM_JOINTS; i++) nextPose[i] = -1;
    char buf[BUF_LENGTH];
    snprintf(buf, sizeof buf, "%s", cmd);
    exec(buf);
    // Check all joints, not only the one named: a refused command must not
    // move anything.
    bool unchanged = true;
    for (int i = 0; i < NUM_JOINTS; i++) if (nextPose[i] != -1) unchanged = false;
    printf("%s -> %s\n", cmd, unchanged ? "refused" : "WROTE nextPose");
    if (!unchanged) failures++;
  }

  printf("%s\n", failures == 0 ? "PASS" : "FAIL");
  return failures == 0 ? 0 : 1;
}
