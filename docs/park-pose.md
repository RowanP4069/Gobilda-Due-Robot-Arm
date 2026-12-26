# Park pose and bucket
Working notes for #5. Figures are estimates from the CAD model and photos unless marked measured.

## Park pose #1
The arm rests bent over to its right with base rotation at zero, the tool head vertical and the
fingers folded back. The gripper frame carries the weight, not the fingers or gears.

| Joint | Angle | Ticks |
|---|---|---|
| 1 base | 0 | 300 |
| 2 shoulder | about 73 deg from upright | about 85 from centre |
| 3 elbow | about 95 deg from straight | about 130 from centre |
| 4 wrist pitch | about 11 deg from straight | about 16 from centre |
| 5 wrist rotation | gripper servo faces the base | not known until its zero is reset |
| 6 gripper | folded back, 165 deg from parallel | 452 (measured) |

- The signs for joints 2-4 are not confirmed, and the zeros of joints 1-5 need resetting first.
- With the tool head vertical, joints 2, 3 and 4 add up to 180 deg: a check on their zeros.
- The forearm leans outward about 10 deg. It cannot be vertical at this height, because the gripper
  servo would hit the steel base.

## Bucket
One strip of 1.5 mm aluminium with two bends, after a card prototype.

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
