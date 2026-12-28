# Kinematics

Forward kinematics of the arm, in the same form as the earlier Braccio work. Lengths come from the CAD model (`cad/arm.FCStd`), in mm. The zero pose is set on the arm and the direction of joints 1 to 5 is checked. Park to vertical measured 179.9 degrees of gripper tilt, against 179.3 calculated. The lengths are not checked.

## Frame and zero pose

- Base frame: origin on the base rotation axis at the underside of the steel plate. X front (the side the shoulder servo label faces), Y left, Z up.
- Zero pose: every joint at 0, arm vertical, wrist rotation square to the base.
- Joint variables JV1 to JV5 are geometric angles, right-handed: base and wrist rotation about +Z, shoulder, elbow and wrist pitch about +X. A positive shoulder angle leans the arm towards -Y (right).
- They are not servo angles. `jointCentre`, `jointDirection` and `degPerTick` in the controller sketch convert them to servo ticks.

## End effector pose

![End effector pose](images/forward-kinematics.png)

$$E = R_z(JV_1)\ T_z(259)\ T_x(6.4)\ R_x(JV_2)\ T_z(96)\ R_x(JV_3)\ T_z(104)\ R_x(JV_4)\ T_z(111)\ R_z(JV_5)\ T_z(135)\ T_x(42)$$

| Length | mm | From | To |
|---|---|---|---|
| Base | 107 | underside of the steel plate | Link 1 origin, on the base rotation axis |
| Link 1 | 152, and 6.4 along X | Link 1 origin | shoulder axis, at Link 2's centre plane |
| Link 2 | 96 | shoulder axis | elbow axis |
| Link 3 | 104 | elbow axis | wrist pitch axis |
| Link 4 | 111 | wrist pitch axis | gripper origin (underside of its bracket) |
| Tool | 135, and 42 along X | gripper origin | E, where the shut fingers meet |

E is the tool centre point, placed where the gripper grasps, as is usual for a gripper (ROS REP 120 defines the gripper frame this way). The gripper origin acts as the flange: with a different tool, only the last two terms change.

E is a nominal point. The fingers are in front of the wrist rotation axis, so wrist rotation swings E around a 42 mm radius. In the model, which still has the V1 skins, the shut fingers touch 2.3 mm to the left of E (+Y), because both lean 1.5 degrees; this is left out. The foam outline is only good to about 2 mm. The V2 skins are designed to meet along about 65 mm of their length, not at one point.

## Position of E

With $\phi_2 = JV_2$, $\phi_3 = JV_2 + JV_3$ and $\phi_4 = JV_2 + JV_3 + JV_4$, before base rotation:

$$x' = 6.4 + 42\cos JV_5$$

$$y' = -(96\sin\phi_2 + 104\sin\phi_3 + 246\sin\phi_4) + 42\sin JV_5\cos\phi_4$$

$$z = 259 + 96\cos\phi_2 + 104\cos\phi_3 + 246\cos\phi_4 + 42\sin JV_5\sin\phi_4$$

Then base rotation:

$$x = x'\cos JV_1 - y'\sin JV_1 \qquad y = x'\sin JV_1 + y'\cos JV_1$$

| JV1 to JV5 (degrees) | x | y | z |
|---|---|---|---|
| 0, 0, 0, 0, 0 | 48.4 | 0.0 | 705.0 |
| 90, 0, 0, 0, 0 | 0.0 | 48.4 | 705.0 |
| 0, 90, 0, 0, 0 | 48.4 | -446.0 | 259.0 |
| 0, 45, 45, 45, 0 | 48.4 | -345.8 | 152.9 |

## Standard DH parameters

![DH parameters](images/dh-parameters.png)

$$A_j = R_z(\theta_j)\ T_z(d_j)\ T_x(a_j)\ R_x(\alpha_j)$$

| Joint | θ (rad) | d (mm) | a (mm) | α (rad) |
|---|---|---|---|---|
| 1 | JV1 + π/2 | 259 | 0 | π/2 |
| 2 | JV2 + π/2 | 6.4 | 96 | 0 |
| 3 | JV3 | 0 | 104 | 0 |
| 4 | JV4 + π/2 | 0 | 0 | π/2 |
| 5 | JV5 + π/2 | 246 | 42 | 0 |

Where the frames go:

- In standard DH, frame j moves with link j and its Z axis lies on the *next* joint. So Z0 is on the joint 1 axis and Z4 is on the joint 5 axis.
- Frame 1 is on the base axis at shoulder height. The 6.4 mm shoulder offset appears as d2.
- Frames 3 and 4 share an origin. Where two joint axes cross, the origin goes at the crossing, and the wrist rotation axis (Z4) crosses the wrist pitch axis (Z3) there. The 111 mm of Link 4 is therefore included in d5.
- Frame 5 is E, and lines up with the base frame at the zero pose.

## Checks and limits

- The matrix product, the DH table and the position equations each match the CAD model within 0.01 mm at 204 poses (four listed above, 200 random). The two matrix forms also match its orientation.
- Shoulder to elbow is set by the outer hole centres of the 1x5 side plates, so the published 96 mm (4 x 24) is used. It measures about 94.6.
- Shoulder height above the baseplate measures about 164.6 against 163 in the model; to be rechecked.
- No joint limits or collisions are considered.
- Five joints cannot give every position and orientation. The base angle fixes the vertical plane that the gripper can point in.
- The elbow is singular when the arm is straight, which includes the zero pose.
