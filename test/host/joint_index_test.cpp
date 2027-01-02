// Host test for the joint number in the typed `joint` command (issue #3).
// Joint numbers outside 1 to 6 must be refused, and must not write outside the joint arrays.
#include "host_test.h"

void testJointNumber(const char *command, bool valid) { // 308 ticks suits every joint, so only the number can be refused
  clearNextPose();
  typeCommand(command);
  check(command, nextPoseClear() != valid);
}

int main() {
  armState = arm_Idle; // Holding a pose, so moves are accepted

  printf("Queued\n");
  for (int8_t i = joint1; i < NUM_JOINTS; i++) { // Every joint number reaches its own joint, and only that one
    char command[BUF_LENGTH];
    snprintf(command, sizeof(command), "joint %d,308", i + 1);
    clearNextPose();
    typeCommand(command);
    bool ok = (nextPose[i] == 308);
    nextPose[i] = -1;
    check(command, ok && nextPoseClear());
  }

  printf("Refused\n");
  testJointNumber("joint 0,308", false);
  testJointNumber("joint 7,308", false);
  testJointNumber("joint x,308", false);
  testJointNumber("joint 257,308", false);  // Would wrap to joint 1 in an int8_t
  testJointNumber("joint -255,308", false); // Same, negative

  return testResult();
}
