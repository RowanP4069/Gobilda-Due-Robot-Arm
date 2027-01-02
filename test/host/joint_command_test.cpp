// Host test for the typed `joint` and `pose` commands: which are queued into nextPose[], and which are refused.
// Covers the ticks value (issue #2) and commands typed when the arm can't accept a move.
#include "host_test.h"

void testQueued(const char *command, jointIndex joint, int16_t ticks) { // The typed ticks must reach nextPose[]
  clearNextPose();
  typeCommand(command);
  check(command, nextPose[joint] == ticks);
}

void testRefused(const char *command) { // No joint may be queued, not only the one named
  clearNextPose();
  typeCommand(command);
  check(command, nextPoseClear());
}

void testRefusedWhen(const char *when, const char *message) { // Both commands refused, with the reason printed
  printf("Refused: %s\n", when);
  testRefused("joint 1,308");
  check("  reason printed", printed(message));
  testRefused("pose 308,301,309,317,308,333");
  check("  reason printed", printed(message));
}

int main() {
  armState = arm_Idle; // Holding a pose, so moves are accepted

  printf("Queued\n");
  testQueued("joint 1,351", joint1, 351); // 351 and 430 are over 127, they wrapped before the #2 fix
  testQueued("joint 2,430", joint2, 430);
  testQueued("joint 1,103", joint1, 103); // jointMin, the lowest accepted value
  testQueued("joint 1,513", joint1, 513); // jointMax, the highest accepted value

  clearNextPose();
  typeCommand("pose 309,302,310,318,309,334");
  int16_t typedPose[NUM_JOINTS] = { 309, 302, 310, 318, 309, 334};
  check("pose 309,302,310,318,309,334", poseEqual(nextPose, typedPose));
  //ToDo: pose commands with bad or missing values, once issue #10 is fixed

  printf("Refused: bad ticks\n");
  testRefused("joint 1,65836");      // Would wrap into 0 to 4095 if narrowed before the check
  testRefused("joint 1,4294967596"); // Same
  testRefused("joint 1,-65236");     // Same, negative
  testRefused("joint 1,102");        // One tick below jointMin
  testRefused("joint 1,514");        // One tick above jointMax
  testRefused("joint 3");            // No ticks at all

  armState = arm_Parked;
  testRefusedWhen("arm_Parked", "use start first");

  armState = arm_Error;
  testRefusedWhen("arm_Error", "Arm is in error");

  armState = arm_Moving;
  activeTrajectory = &startTrajectory;
  testRefusedWhen("trajectory in progress", "Wait for the trajectory");

  return testResult();
}
