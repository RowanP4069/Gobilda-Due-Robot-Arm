"""Kinematic model of the arm in Robotics Toolbox for Python.

    python arm_model.py           run the checks
    python arm_model.py --plot    also show the park to vertical poses

Lengths, signs and the zero pose are from docs/kinematics.md.
Kinematics only: no masses, collisions or finger movement.
"""
import sys

import numpy as np
import roboticstoolbox as rtb
from roboticstoolbox import ET

MM = 0.001  # the toolbox works in metres and radians

# The arm as a chain of moves from the base to E, where the shut fingers meet.
# ET.Rx() or ET.Rz() with no value is a joint; everything else is a fixed length.
CHAIN = (
    ET.Rz()                                     # J1 base rotation
    * ET.tz(259 * MM) * ET.tx(6.4 * MM)         # up to the shoulder axis
    * ET.Rx()                                   # J2 shoulder
    * ET.tz(96 * MM)                            # shoulder to elbow
    * ET.Rx()                                   # J3 elbow
    * ET.tz(104 * MM)                           # elbow to wrist pitch
    * ET.Rx()                                   # J4 wrist pitch
    * ET.tz(111 * MM)                           # wrist pitch to gripper origin
    * ET.Rz()                                   # J5 wrist rotation
    * ET.tz(135 * MM) * ET.tx(42 * MM)          # gripper origin to E
)

# PROVISIONAL limits in degrees, J1 to J5. The elbow is a proposal from the CAD;
# the rest are servo travel, so the arm may hit something before it gets there.
# Do not send solved angles to the arm on the strength of these.
LIMITS_DEG = np.array([
    [-150, -112, -90, -150, -150],
    [150, 112, 110, 150, 150],
])

# J1 to J5 of recordedPose in the controller sketch, in park to vertical order.
# E assumes shut fingers. At park and park-lead-low they are folded back, so E is
# an imaginary point there: at park it comes out about 60 mm below the table.
PARK_TO_VERTICAL = [
    ("park", [0, 73, 95, 11, 90]),
    ("park-lead-low", [0, 45, 95, 11, 90]),
    ("park-lead-high", [0, 30, 95, 11, 90]),
    ("tuck", [0, 0, 95, 70, 90]),
    ("elbow up", [0, 0, 0, 100, 90]),
    ("vertical", [0, 0, 0, 0, 0]),
]

# Joint angles and the E position (mm) they should give, from docs/kinematics.md.
KNOWN = [
    ([0, 0, 0, 0, 0], [48.4, 0.0, 705.0]),
    ([90, 0, 0, 0, 0], [0.0, 48.4, 705.0]),
    ([0, 90, 0, 0, 0], [48.4, -446.0, 259.0]),
    ([0, 45, 45, 45, 0], [48.4, -345.8, 152.9]),
]


def make_arm():
    arm = rtb.Robot(CHAIN, name="goBILDA arm")
    arm.qlim = np.radians(LIMITS_DEG)
    return arm


def position_mm(arm, degrees):
    """Forward kinematics: joint angles in degrees to the position of E in mm."""
    return arm.fkine(np.radians(degrees)).t / MM


def solve_position(arm, target_mm, start_deg):
    """Inverse kinematics for position only: E in mm to joint angles in degrees.

    Several answers usually exist. Searching starts at start_deg, which tends to
    give a nearby one. Returns None if there is no answer within the limits.
    """
    from spatialmath import SE3

    answer = arm.ikine_LM(
        SE3(np.array(target_mm) * MM),
        q0=np.radians(start_deg),
        mask=[1, 1, 1, 0, 0, 0],  # match x, y, z; ignore the three rotations
        joint_limits=True,
        tol=1e-10,                # the default leaves errors of about 1 mm
        seed=1,
    )
    return np.degrees(answer.q) if answer.success else None


def main():
    arm = make_arm()

    print("Forward kinematics against docs/kinematics.md (mm)")
    for angles, expected in KNOWN:
        got = position_mm(arm, angles)
        ok = np.allclose(got, expected, atol=0.06)  # the table has one decimal
        print(f"  {angles}: {got.round(1)} {'ok' if ok else 'MISMATCH'}")

    print("Park to vertical, position of E (mm)")
    for name, angles in PARK_TO_VERTICAL:
        print(f"  {name:15} {position_mm(arm, angles).round(1)}")

    print("Inverse kinematics")
    target = position_mm(arm, [20, 30, 40, 30, 0])
    solved = solve_position(arm, target, start_deg=[0, 20, 20, 20, 0])
    print(f"  target {target.round(1)} mm")
    if solved is None:
        print("  no solution within the limits")
    else:
        miss = np.linalg.norm(position_mm(arm, solved) - target)
        print(f"  angles {solved.round(1)} deg, misses by {miss:.3f} mm")

    if "--plot" in sys.argv:
        # Straight-line joint moves between them.
        poses = np.radians([angles for _, angles in PARK_TO_VERTICAL])
        path = np.vstack([rtb.jtraj(a, b, 20).q for a, b in zip(poses, poses[1:])])
        arm.plot(path, backend="pyplot", dt=0.05, block=True,
                 limits=[-0.6, 0.6, -0.6, 0.6, -0.1, 0.8])


if __name__ == "__main__":
    main()
