// Host test for incrementStep() stepping a joint towards its target (issue #4).
//
// It builds the real sketch with g++ on a PC, using the stub headers in this
// folder in place of the Arduino core and libraries, then sets nextStepPose[]
// and targetPose[] directly and calls incrementStep() until the joint arrives.
// No board or servo power is involved. See README.md for how to build and run it.
//
// The sketch uses STEP_SIZE 1, where the #4 bug can't show. This test defines a
// larger value before including the sketch; the sketch's #ifndef keeps it.
// Override at build time with e.g. -DSTEP_SIZE=5.
#ifndef STEP_SIZE
  #define STEP_SIZE 7
#endif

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

// Steps one joint from start to target, calling incrementStep() as
// updateJointState() does: only while the joint hasn't arrived.
// Checks on every step that the joint
//   - moves towards the target (never away, never zero),
//   - moves no more than STEP_SIZE ticks,
//   - never goes past the target,
// and that it arrives in exactly ceil(distance / STEP_SIZE) steps.
// Returns true if every check passes.
static bool runMove(int joint, int16_t start, int16_t target) {
  nextStepPose[joint] = start;
  targetPose[joint] = target;

  const int distance = abs(target - start);
  const int wantSteps = (distance + STEP_SIZE - 1) / STEP_SIZE;
  const int direction = (target > start) ? 1 : -1;
  int steps = 0;
  bool ok = true;

  // The cap stops a broken incrementStep() looping forever.
  while (nextStepPose[joint] != targetPose[joint] && steps <= wantSteps + 2) {
    const int16_t before = nextStepPose[joint];
    incrementStep(joint);
    const int16_t after = nextStepPose[joint];
    const int moved = after - before;
    steps++;

    if (moved * direction <= 0) {
      printf("    step %d: %d -> %d moves away from or not towards %d\n",
             steps, before, after, target);
      ok = false;
    }
    if (abs(moved) > STEP_SIZE) {
      printf("    step %d: %d -> %d is larger than STEP_SIZE %d\n",
             steps, before, after, STEP_SIZE);
      ok = false;
    }
    if ((after - target) * direction > 0) {
      printf("    step %d: %d -> %d goes past target %d\n",
             steps, before, after, target);
      ok = false;
    }
  }

  if (nextStepPose[joint] != target) {
    printf("    stopped at %d, not target %d\n", nextStepPose[joint], target);
    ok = false;
  }
  if (steps != wantSteps) {
    printf("    took %d steps, want %d\n", steps, wantSteps);
    ok = false;
  }
  return ok;
}

// Prints one line per case and PASS/FAIL at the end.
// Returns 0 if every case passes, 1 otherwise, so scripts can check the result.
int main() {
  int failures = 0;
  int cases = 0;
  printf("STEP_SIZE %d\n", STEP_SIZE);

  // Every distance from 1 to 3 * STEP_SIZE + 1, in both directions, on every
  // joint. This covers distances shorter than one step (the #4 case), exact
  // multiples of STEP_SIZE, and remainders of every size.
  // Moves run between jointMin and jointMax, so the test also covers the
  // ends of each joint's range, where an overshoot would pass the limit.
  for (int joint = 0; joint < NUM_JOINTS; joint++) {
    for (int distance = 1; distance <= 3 * STEP_SIZE + 1; distance++) {
      const int16_t low = jointMin[joint];
      const int16_t high = jointMax[joint];
      struct { int16_t start, target; } moves[] = {
        {(int16_t)(low + distance), low},     // negative, ends on jointMin
        {low, (int16_t)(low + distance)},     // positive, starts on jointMin
        {(int16_t)(high - distance), high},   // positive, ends on jointMax
        {high, (int16_t)(high - distance)},   // negative, starts on jointMax
      };
      for (auto &m : moves) {
        cases++;
        const bool ok = runMove(joint, m.start, m.target);
        if (!ok) {
          printf("FAIL joint %d: %d -> %d\n", joint + 1, m.start, m.target);
          failures++;
        }
      }
    }
  }

  // Already on target: the sketch doesn't call incrementStep() then, but if
  // it did, the joint must stay put.
  for (int joint = 0; joint < NUM_JOINTS; joint++) {
    cases++;
    nextStepPose[joint] = targetPose[joint] = jointMin[joint] + 10;
    incrementStep(joint);
    if (nextStepPose[joint] != targetPose[joint]) {
      printf("FAIL joint %d: on target, moved to %d\n", joint + 1,
             nextStepPose[joint]);
      failures++;
    }
  }

  printf("%d cases, %d failed\n", cases, failures);
  printf("%s\n", failures == 0 ? "PASS" : "FAIL");
  return failures == 0 ? 0 : 1;
}
