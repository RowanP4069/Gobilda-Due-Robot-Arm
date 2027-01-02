// Host test for incrementStep(): a joint must arrive on its target without passing it (issue #4).
// The sketch uses STEP_SIZE 1, where the #4 bug can't show, so this test sets a larger one before
// including the sketch. Override at build time with e.g. -DSTEP_SIZE=5.
#ifndef STEP_SIZE
  #define STEP_SIZE 7
#endif
#include "host_test.h"

bool moveOk(int8_t joint, int16_t start, int16_t target) { // Step a joint from start to target, checking every step
  int distance = abs(target - start);
  int direction = (target > start) ? 1 : -1;
  int stepsNeeded = (distance + STEP_SIZE - 1) / STEP_SIZE; // Rounded up, the last step can be a short one
  nextStepPose[joint] = start;
  targetPose[joint] = target;
  for (int i = 0; i < stepsNeeded; i++) {
    int16_t before = nextStepPose[joint];
    incrementStep(joint);
    int moved = (nextStepPose[joint] - before) * direction;  // Positive = towards the target
    int remaining = (target - nextStepPose[joint]) * direction; // Negative = gone past it
    if (moved <= 0 || moved > STEP_SIZE || remaining < 0) return false;
  }
  return nextStepPose[joint] == target;
}

int main() {
  printf("STEP_SIZE %d\n", STEP_SIZE);
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    // Distances cover less than one step, whole numbers of steps, and every remainder.
    // Moves start and end on the joint's limits, where going past the target would do harm.
    bool ok = true;
    for (int distance = 1; distance <= 3 * STEP_SIZE + 1; distance++) {
      if (!moveOk(i, jointMin[i] + distance, jointMin[i])) ok = false;
      if (!moveOk(i, jointMin[i], jointMin[i] + distance)) ok = false;
      if (!moveOk(i, jointMax[i] - distance, jointMax[i])) ok = false;
      if (!moveOk(i, jointMax[i], jointMax[i] - distance)) ok = false;
    }
    nextStepPose[i] = jointCentre[i]; // Already on target: must stay there
    targetPose[i] = jointCentre[i];
    incrementStep(i);
    if (nextStepPose[i] != jointCentre[i]) ok = false;

    char what[60];
    snprintf(what, sizeof(what), "joint %d, all distances and directions", i + 1);
    check(what, ok);
  }
  return testResult();
}
