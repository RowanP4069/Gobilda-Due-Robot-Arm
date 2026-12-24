# CAD

FreeCAD model of the arm as built, with the scripts that build it.

## What is in the repo

| Path | Contents |
|---|---|
| `base.FCStd` | Base (fixed) assembly, built the same way. Also holds the geometry of two non-goBILDA parts: the 150 x 150 x 20 mm steel plate (about 3.5 kg) and eight 70 mm M4 brass hex standoffs. |
| `link1-base-shoulder.FCStd` | Link 1 (base rotation to shoulder) assembly, built the same way. |
| `link2-shoulder-elbow.FCStd` | Link 2 (shoulder to elbow) assembly, built the same way. |
| `link3-elbow-wrist.FCStd` | Link 3 (elbow to wrist pitch) assembly, built the same way. |
| `link4-wrist.FCStd` | Link 4 (wrist rotation) assembly. Holds part placements and links to the goBILDA part files; no part geometry. |
| `gripper.FCStd` | Gripper assembly, built the same way, as three sub-assemblies: body, driven finger and idle finger. Also holds the foam finger sleeves (approximate outline). |
| `arm.FCStd` | Whole arm: links to the six assemblies above, vertical with the gripper shut. To change the pose, select `Pose` in the tree and edit its angles in the Data tab. No joint limits are applied. |
| `parts-list.csv` | goBILDA parts per link: part number, description, quantities, STEP file name, goBILDA listed mass and product page. |
| `vendor/gobilda/` | goBILDA's STEP files for the parts used in the arm, unmodified. Not covered by the repo licence; see `NOTICE.md` in that folder. |
| `tools/step_to_fcstd.py` | Converts goBILDA STEP files to one FreeCAD document per part. |
| `tools/build_base.py` | Builds `base.FCStd`; also makes the shortened servo shaft it needs in `cad/vendor/modified/`. |
| `tools/build_link1.py` | Builds `link1-base-shoulder.FCStd`; also makes the modified parts it needs in `cad/vendor/modified/` (trimmed 1111 channel, and the gearbox housing with its bearings, servo and pinion from the 3206 STEP). |
| `tools/build_link2.py` | Builds `link2-shoulder-elbow.FCStd`; also makes the modified parts it needs in `cad/vendor/modified/` (trimmed 1x5 plates, and the gear, clamp and spacer taken from the 3206 gearbox STEP). |
| `tools/build_link3.py` | Builds `link3-elbow-wrist.FCStd`; also makes the locally modified parts it needs (trimmed 1123 plates) in `cad/vendor/modified/`. |
| `tools/build_link4.py` | Builds `link4-wrist.FCStd` from the converted parts, using measured dimensions. |
| `tools/build_gripper.py` | Builds `gripper.FCStd`; also makes the servo pattern plate without its hardware in `cad/vendor/modified/`. |
| `tools/build_arm.py` | Builds `arm.FCStd` from the six assemblies; checks that the joint axes line up and lists overlaps between links. |
| `tools/report_parts.py` | Reports solids, volume and bounding box of converted parts. |
| `tools/bores.py` | Lists cylindrical faces (bores, shafts) of converted parts, for placing parts. |
| `tools/render_views.py` | Saves front, left, top and iso PNG views of the open assembly to `renders/<assembly>/`. Run inside the FreeCAD GUI. |

## What is not in the repo

The FreeCAD part files converted from goBILDA's STEP files (`cad/vendor/gobilda-fcstd/`) and the modified parts (`cad/vendor/modified/`) are not committed; the scripts regenerate them. Until you have rebuilt them, the assemblies open with missing links. STEP files for parts in `parts-list.csv` that the as-built arm does not use are not included either; download them from the `gobilda_url` page if you need them.

## Rebuilding the parts

Needs FreeCAD; the scripts run headless with `freecad.cmd` (`freecadcmd` on some Linux installs).

1. Convert the STEP files in `cad/vendor/gobilda/`, from the repo root. The converter matches on the part number at the start of each file name:

   ```
   freecad.cmd cad/tools/step_to_fcstd.py -- cad/vendor/gobilda cad/vendor/gobilda-fcstd $(ls cad/vendor/gobilda | grep STEP | cut -c1-14)
   ```

   Each part prints its solid count, validity, volume and bounding box; `ERROR` means zero or several STEP files matched that part number.
2. Open `cad/link4-wrist.FCStd` in FreeCAD. The links resolve to `cad/vendor/gobilda-fcstd/`.

To rebuild an assembly from its script instead (this overwrites the committed file):

```
freecad.cmd cad/tools/build_base.py -- cad
freecad.cmd cad/tools/build_link1.py -- cad
freecad.cmd cad/tools/build_link2.py -- cad
freecad.cmd cad/tools/build_link3.py -- cad
freecad.cmd cad/tools/build_link4.py -- cad
freecad.cmd cad/tools/build_gripper.py -- cad
freecad.cmd cad/tools/build_arm.py -- cad
```

## Conventions

- Units: mm.
- Each link's origin is on its parent joint axis. Link 1's is at the underside of its channel. The base's is on the base rotation axis at the underside of the steel plate; Link 1's origin is 107 mm above it. The gripper's is on the wrist rotation axis at the underside of its angle bracket, 111 mm above Link 4's origin.
- Gripper: X front is the gear side and Y left the servo side; wrist rotation zero is not registered, so this is a modelling choice. Each finger's sub-assembly has its origin on its own pivot axis. The fingers are drawn parallel, which the gear teeth only allow with both leaning 1.5 degrees towards the servo side.
- Arm frame (REP 103): X front (the side the shoulder servo label faces), Y left, Z up, with the arm upright and base rotation at zero. Base zero is not calibrated yet; the base model takes X square to the steel plate.
