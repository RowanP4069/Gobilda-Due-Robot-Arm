# Parking station

Printed station that holds the parked arm's gripper beside the steel base. Draft: not yet printed, and its fit has not
been checked on the arm. The park pose it is designed for is in [docs/park-pose.md](../../docs/park-pose.md).

![Parking station](parking-station.png)

| File | What it is |
|---|---|
| `parking-station.stl`, `parking-station-keeper.stl` | Print files, in mm, already turned for printing |
| `parking-station.step`, `parking-station-keeper.step` | Solid models for FreeCAD and other CAD |
| `source/` | Editable source, in Partdown (the CAD language of Claude's 3D Builds) |

## Measure before printing
These come from the CAD model. Each is a parameter in `source/station.part.txt`.

| Parameter | Now |
|---|---|
| `servo_gap`: gripper servo to steel | 3 mm |
| `side_seat`: side plate seat above the table | 3 mm |
| `servo_step`: servo plate seat above the side plate seat | 4 mm |
| `standoff_spacing`: between the two nearest standoffs | 67.9 mm |
| `standoff_in`: those standoffs, in from the steel's edge | 29.7 mm |

The keeper clears the standoffs by only about 0.4 mm.

## Print
- PETG, 4 walls, 40% infill. An STL does not carry these settings.
- Station: standing on its left end, 130 mm tall. Supports at the two standoff slots and under the right brace.
- Keeper: flat, no supports.

## Fit
Two M3 x 16 cap screws and two M3 nuts. Slide the station in from outside so its slots pass the standoffs, stand the
keeper behind them, and screw it to the shoulder from the outer side. The steel base is not drilled.

## Checked so far
- In CAD, a simplified gripper and arm links swung out from the park pose by the shoulder, to 43 degrees, without
  touching the station. Wiring and the arm's screws were not included.
- Strength is not tested.
- No switch or LED mount yet. There are two slots for a switch bracket and an anchor for a cable tie.
