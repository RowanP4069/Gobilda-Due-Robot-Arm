// Host test for the degrees to ticks conversions, the joint limits and the recorded poses.
#include "host_test.h"

// Distance of each joint from jointCentre in ticks, for each recorded pose. Worked out separately from
// the sketch (degrees / degPerTick), so an accidental change to a pose or to degPerTick shows up here.
// Changing a pose on purpose means changing its row here too.
const int expectedOffset[NUM_RECORDED_POSES][NUM_JOINTS] = {
  // J1   J2   J3   J4   J5   J6
  {   0,   0,   0,   0,   0,   0},   // 0 vertical
  {   0,  85, 130,  15, 123, 119},   // 1 parked
  {   0,  52, 130,  15, 123, 119},   // 2 park step - near parked
  {   0,  35, 130,  15, 123,   0},   // 3 park step
  {   0,   0, 130,  96, 123,   0},   // 4 park step
  {   0,   0,   0, 137, 123,   0}    // 5 park step - near vertical
};

void testRecordedPoses() { // recordedPoseTicks, as filled in by setupRobotArm()
  setupRobotArm();
  for (int8_t p = 0; p < NUM_RECORDED_POSES; p++) {
    bool match = true;
    bool inRange = true;
    for (int8_t i = joint1; i < NUM_JOINTS; i++) {
      if (recordedPoseTicks[p][i] != jointCentre[i] + jointDirection[i] * expectedOffset[p][i]) match = false;
      if (!jointInRange(i, recordedPoseTicks[p][i])) inRange = false;
    }
    printf("Recorded pose %d\n", p);
    check("expected ticks", match);
    check("within joint limits", inRange);
  }
}

void testTrajectories() { // The order of poses in each trajectory
  const uint8_t startOrder[] = { parked, parkStep2, parkStep3, parkStep4, parkStep5, vertical };
  bool startOk = (startTrajectory.count == 6);
  bool parkOk = (parkTrajectory.count == 6);
  for (int8_t w = 0; w < 6; w++) {
    if (startTrajectory.points[w].pose != startOrder[w]) startOk = false;
    if (parkTrajectory.points[w].pose != startOrder[5 - w]) parkOk = false; // Park is start in reverse
  }
  printf("Trajectories\n");
  check("startTrajectory 1,2,3,4,5,0", startOk);
  check("parkTrajectory 0,5,4,3,2,1", parkOk);
}

void testConversions() {
  bool roundTrip = true;
  bool limits = true;
  for (int8_t i = joint1; i < NUM_JOINTS; i++) {
    for (int16_t ticks = jointMin[i]; ticks <= jointMax[i]; ticks++) { // Every tick: to degrees and back again
      if (jointDegreesToTicks(i, jointTicksToDegrees(i, ticks)) != ticks) roundTrip = false;
    }
    if (!jointInRange(i, jointMin[i]) || !jointInRange(i, jointMax[i])) limits = false;
    if (jointInRange(i, jointMin[i] - 1) || jointInRange(i, jointMax[i] + 1)) limits = false;
  }
  printf("Conversions\n");
  check("every tick survives ticks to degrees to ticks", roundTrip);
  check("limits are in range, one tick beyond is not", limits);
  // 47953 degrees is about 65536 ticks, which would wrap to jointCentre if narrowed to int16_t before the check
  check("47953 degrees is out of range", !jointInRange(joint1, jointDegreesToTicks(joint1, 47953)));
  check("-47953 degrees is out of range", !jointInRange(joint1, jointDegreesToTicks(joint1, -47953)));
}

int main() {
  testRecordedPoses();
  testTrajectories();
  testConversions();
  return testResult();
}
