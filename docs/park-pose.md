# Park pose and bucket
Working notes for #5. Figures are estimates from the CAD model and photos unless marked measured.

## Park pose #1
The arm rests bent over to its right with base rotation at zero, the tool head vertical and the
fingers folded back. The gripper frame carries the weight, not the fingers or gears.

| Joint | Angle | Ticks |
|---|---|---|
| 1 base | 0 | 308 |
| 2 shoulder | about 73 deg from upright | 386 |
| 3 elbow | about 95 deg from straight | 439 |
| 4 wrist pitch | about 11 deg from straight | 302 |
| 5 wrist rotation | 90 deg, gripper servo faces the base | 185 |
| 6 gripper | folded back, 165 deg from parallel | 452 |

- Tested on the arm with the card station: at these ticks the tool head is within 1 deg of vertical and the switch
  is pressed. Joints 2, 3 and 4 add up to 180 deg there.
- `jointDirection`, checked on the arm: -1, +1, +1, -1, -1 for joints 1 to 5, and +1 for joint 6.
- The switch does not prove the gripper is upright: parked by hand it leaned up to 4.5 deg either way with the switch
  pressed. Holding the park pose usually straightened it; once it pushed the gripper off the switch.
- The forearm leans outward about 10 deg. It cannot be vertical at this height, because the gripper
  servo would hit the steel base.

## Recorded poses
Angles in degrees from the zero pose, signs as in kinematics.md; gripper in degrees from its servo centre (333 ticks).
The controller sketch holds the same poses in `recordedPose`. `start` moves through them at 50 ms per tick, about
15 deg/s. That sequence passes its PC tests but has not been run on the arm by the controller sketch yet.

| `recordedPose` | Name | Base | Shoulder | Elbow | Wrist pitch | Wrist rotation | Gripper |
|---|---|---|---|---|---|---|---|
| 0 | vertical | 0 | 0 | 0 | 0 | 0 | 0 |
| 1 | parked | 0 | 73 | 95 | 11 | 90, servo faces the base | 87, folded back |
| 2 | parkStep2 | 0 | 45 | 95 | 11 | 90 | 87 |
| 3 | parkStep3 | 0 | 30 | 95 | 11 | 90 | 0, fingers out sideways |
| 4 | parkStep4 | 0 | 0 | 95 | 70 | 90 | 0 |
| 5 | parkStep5 | 0 | 0 | 0 | 100 | 90 | 0 |

- Leaving park runs 1, 2, 3, 4, 5, 0; parking runs 0, 5, 4, 3, 2, 1. Each pose is reached before the next starts.
- 1 to 2 moves only the shoulder: the gripper goes outward and up, away from the steel.
- The fingers unfold between 2 and 3, before the wrist rotates between 5 and 0.
- 4 and 5 keep the gripper tucked in while the elbow lifts. Going straight from 3 to 0, with the arm stretched out, the
  elbow stalled just short of level.
- Different from the route tested below, where one joint moved at a time: shoulder and wrist pitch move together from
  3 to 4, elbow and wrist pitch from 4 to 5, and wrist pitch and wrist rotation from 5 to 0.
- Clearance above the table in the model, in any order of joint movement: at least 24 mm from 2 to 3, and 60 mm
  going straight from 3 to 0. Poses 4 and 5, wiring, and contact between the arm's own parts are not checked.

## Route from park to vertical
Run once on the arm, one joint at a time at about 15 deg/s, with `tools/Joint_Angle_Test`. Nothing touched and no wires pulled
tight. The gripper stays tucked in while the elbow lifts. Parking by the reverse route is not tested.

| Step | Joint | To ticks | To angle |
|---|---|---|---|
| 1 | shoulder | 353, then 336 | 45, then 30 |
| 2 | gripper | 333 | 0 |
| 3 | shoulder | 301 | 0 |
| 4 | wrist pitch | 221 | 70 |
| 5 | elbow | 418 | 80 |
| 6 | wrist pitch | 201 | 85 |
| 7 | elbow | 398 | 65 |
| 8 | wrist pitch | 180 | 100 |
| 9 | elbow | 309 | 0 |
| 10 | wrist pitch | 317 | 0 |
| 11 | wrist rotation | 308 | 0 |

- Elbow current: 2.3 A at the stall with the arm stretched out; about 1 A on this route, with one brief peak of 1.6 A.
  The servo is rated 2.5 A at stall, 6 V.
- Droop, measured gripper tilt minus commanded: up to about 10 deg on this route. Stretched out, about 10 deg before the
  elbow lifted and 17 deg as it took the load. This includes servo sag, play and any error in degrees per tick.

## Servo supply
- With the original leads, the PCA9685 board's servo rail dropped to 5.68 V under a light load, with 6.00 V at the supply.
  With 18 AWG leads added in parallel at a second point on the rail, the lowest reading was 5.94 V. Both the wire and the
  number of contacts changed, so which one mattered is not known; the pin contacts on the board are a likely cause.
- Planned: one thick cable feeding several DuPont pins on the board, to spread the current over more contacts.
- Set the supply's current limit well above 2.5 A. At 2 A, with the original leads, the elbow stalled.
- Switching on the servo supply can stop the MPU6050 or the Due responding. Switch on the servo supply first, then restart
  the Due. A failed MPU6050 can show as readings that are not about 9.8 m/s2 in total.
- The current sensor shield reads servo current as negative. During the run all six channels shifted by about
  0.8 A together; the cause is not known, possibly the 5 V supply.

## Bucket
A 3D print. Dimensions, print files and what still needs measuring are in
[hardware/parking-station/](../hardware/parking-station/README.md).

- Keep the flange clear of the second standoff pair (41 mm in, 90.5 mm apart).
- No outer wall: the gripper swings outward as it lifts.
- Leave a gap between the plates for the MPU6050 on the inside of the side plate.

## Parked switch
- Subminiature lever switch, standing on end beside the gripper servo, roller facing the back of the
  servo plate, about 11 mm from the servo and 22 mm above the table.
- Normally open contact from the input pin to GND, with a 1 kOhm pull-up to 3.3 V. Pressed reads LOW;
  a broken wire reads "not parked".
- Input pin: D50. Tested: contacts bounce for up to about 10 ms.
