# Park pose and bucket
Working notes for #5. Figures are estimates from the CAD model and photos unless marked measured.

## Park pose #1
The arm rests bent over to its right with base rotation at zero, the tool head vertical and the
fingers folded back. The gripper frame carries the weight, not the fingers or gears.

| Joint | Angle | Ticks |
|---|---|---|
| 1 base | 0 | centre |
| 2 shoulder | about 73 deg from upright | about 85 from centre |
| 3 elbow | about 95 deg from straight | about 130 from centre |
| 4 wrist pitch | about 11 deg from straight | about 16 from centre |
| 5 wrist rotation | 90 deg, gripper servo faces the base | about 123 from centre |
| 6 gripper | folded back, 165 deg from parallel | 452 (measured) |

- "Centre" is each joint's `jointCentre`. Whether ticks go up or down from it depends on `jointDirection`, not yet
  confirmed on the arm.
- With the tool head vertical, joints 2, 3 and 4 add up to 180 deg: a check on their zeros.
- The forearm leans outward about 10 deg. It cannot be vertical at this height, because the gripper
  servo would hit the steel base.

## Recorded poses
Angles in degrees from the zero pose, signs as in kinematics.md; gripper in degrees from its servo centre (333 ticks).
Draft: not to be sent to the arm until each joint's `jointDirection` is confirmed.

| `recordedPose` | Name | Base | Shoulder | Elbow | Wrist pitch | Wrist rotation | Gripper |
|---|---|---|---|---|---|---|---|
| 0 | vertical | 0 | 0 | 0 | 0 | 0 | 0 |
| 1 | park | 0 | 73 | 95 | 11 | 90, servo faces the base | 87, folded back |
| 2 | park-lead-low | 0 | 45 | 95 | 11 | 90 | 87 |
| 3 | park-lead-high | 0 | 30 | 95 | 11 | 90 | 0, fingers out sideways |

- Leaving park runs 1, 2, 3, 0; parking runs 0, 3, 2, 1. Each pose is reached before the next starts.
- 1 to 2 moves only the shoulder: the gripper goes outward and up, away from the steel.
- The fingers unfold between 2 and 3, before the wrist rotates between 3 and 0.
- Clearance above the table in the model, in any order of joint movement: at least 24 mm from 2 to 3, and 60 mm
  from 3 to 0. Wiring and contact between the arm's own parts are not checked.

## Bucket
One strip with two bends. Card prototype in progress; final material not decided. Dimensions assume 1.5 mm sheet.

| Part | Dimension |
|---|---|
| Flange on the steel base, slotted round the two nearest standoffs | 7 mm slots, 67.9 mm apart, 29.7 mm in from the edge |
| Drop down the side of the steel | 19.5 mm (steel is 20 mm) |
| Floor along the table | 68 mm out, 130 mm wide |
| Side plate seat | 3 mm above the table |
| Servo plate seat | 4 mm above the side plate seat |
| Gap, gripper servo to steel | 3 mm |

- Keep the flange clear of the second standoff pair (41 mm in, 90.5 mm apart).
- No outer wall: the gripper swings outward as it lifts.
- Leave a gap between the plates for the MPU6050 on the inside of the side plate.

## Parked switch
- Subminiature lever switch, standing on end beside the gripper servo, roller facing the back of the
  servo plate, about 11 mm from the servo and 22 mm above the table.
- Normally open contact from the input pin to GND, with a 1 kOhm pull-up to 3.3 V. Pressed reads LOW;
  a broken wire reads "not parked".
- Suggested pins, not yet checked against the shields: D24 switch, D26 LED (470 ohm or more).
