// Host test for the degree <-> tick conversions, jointInRange() and recordedPose.
//
// It builds the real sketch with g++ on a PC, using the stub headers in this
// folder in place of the Arduino core and libraries, then calls the conversion
// functions directly. No board or servo power is involved. See README.md for
// how to build and run it.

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

// Prints one line per check; returns 1 on failure so main() can add them up.
static int check(const char *what, bool ok) {
  printf("%s -> %s\n", what, ok ? "ok" : "WRONG");
  return ok ? 0 : 1;
}

// Prints PASS/FAIL at the end.
// Returns 0 if every check passes, 1 otherwise, so scripts can check the result.
int main() {
  int failures = 0;

  // Expected distance from jointCentre, in ticks, for each recorded pose.
  // Worked out separately from the pose angles, so an accidental change to
  // degPerTick, a pose or its row order shows up here. Offsets rather than
  // ticks, so re-zeroing a joint or reversing jointDirection doesn't need new
  // values. Changing a pose on purpose does.
  const int offset[NUM_RECORDED_POSES][NUM_JOINTS] = {
    {0,  0,   0,  0,   0,   0},  // 0 vertical
    {0, 85, 130, 15, 123, 119},  // 1 park
    {0, 52, 130, 15, 123, 119},  // 2 park-lead-low
    {0, 35, 130, 15, 123,   0},  // 3 park-lead-high
  };
  for (int p = 0; p < NUM_RECORDED_POSES; p++) {
    long ticks[NUM_JOINTS];
    degreesToTicks(recordedPose[p].data(), ticks);
    bool match = true, inRange = true;
    printf("pose %d:", p);
    for (int i = 0; i < NUM_JOINTS; i++) {
      printf(" %ld", ticks[i]);
      if (ticks[i] != jointCentre[i] + jointDirection[i] * offset[p][i]) match = false;
      if (!jointInRange(i, ticks[i])) inRange = false;
    }
    printf("\n");
    failures += check("  expected ticks", match);
    failures += check("  within limits", inRange);
  }

  // Every tick in every joint's range must survive ticks -> degrees -> ticks.
  // Joints are tested together; the shorter ranges stop at their own jointMax.
  bool roundTrip = true;
  for (int n = 0; n <= PWM_MAX_TICKS; n++) {
    int16_t pose[NUM_JOINTS];
    float degrees[NUM_JOINTS];
    long back[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) pose[i] = min(jointMin[i] + n, (int)jointMax[i]);
    ticksToDegrees(pose, degrees);
    degreesToTicks(degrees, back);
    for (int i = 0; i < NUM_JOINTS; i++) if (back[i] != pose[i]) roundTrip = false;
  }
  failures += check("round trip, every tick on every joint", roundTrip);

  // jointInRange(): both limits are included, one tick beyond is not.
  bool edges = true;
  for (int i = 0; i < NUM_JOINTS; i++) {
    if (!jointInRange(i, jointMin[i]) || !jointInRange(i, jointMax[i])) edges = false;
    if (jointInRange(i, jointMin[i] - 1L) || jointInRange(i, jointMax[i] + 1L)) edges = false;
  }
  failures += check("limits included, one tick beyond refused", edges);

  // 65536 ticks is about 47953 degrees on joint 1. Narrowed to int16_t before
  // the check, it would wrap to jointCentre and be accepted.
  failures += check("47953 degrees on joint 1 out of range",
                    !jointInRange(joint1, jointDegreesToTicks(joint1, 47953)));
  failures += check("-47953 degrees on joint 1 out of range",
                    !jointInRange(joint1, jointDegreesToTicks(joint1, -47953)));

  printf("%s\n", failures == 0 ? "PASS" : "FAIL");
  return failures == 0 ? 0 : 1;
}
