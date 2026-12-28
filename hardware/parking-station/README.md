# Parking station

Printed station that holds the parked arm's gripper beside the steel base. Draft: a card prototype has been checked on
the arm, but the print has not been made. The park pose it is designed for is in [docs/park-pose.md](../../docs/park-pose.md).

![Parking station](parking-station.png)

| File | What it is |
|---|---|
| `parking-station.stl`, `parking-station-keeper.stl` | Print files, in mm, already turned for printing |
| `parking-station.step`, `parking-station-keeper.step` | Solid models for FreeCAD and other CAD |
| `source/` | Editable source, in Partdown (the CAD language of Claude's 3D Builds) |

## Sizes
Checked with a ruler and photos on the card prototype, so to about 0.5 mm. Each is a parameter in
`source/station.part.txt`.

| Parameter | Model | Card prototype |
|---|---|---|
| `servo_gap`: gripper servo to steel | 3 mm | 0.5 to 2 mm, because the card fold had play |
| `side_seat`: side plate seat above the table | 3 mm | about 3.5 mm |
| `servo_step`: servo plate seat above the side plate seat | 3.5 mm | about 4 mm |
| `standoff_spacing`: between the two nearest standoffs | 67.9 mm | about 67.5 mm |
| `standoff_in`: those standoffs, in from the steel's edge | 29.7 mm | not measured to bare steel |

`servo_step` is low on purpose: shim under the servo plate until both plates bear, likely about 0.5 mm.

Still to check before printing:
- The gears clear the front edge of the station (slide paper between them).
- Outermost corner of a near standoff to the bare steel edge: 25.5 to 28 mm suits the model.

## Print
- PETG, 4 walls, 40% infill. An STL does not carry these settings.
- Station: standing on its left end, 130 mm tall. Supports at the two standoff slots and under the right brace.
- Keeper: flat, no supports.

## Fit
Two M4 x 18 cap screws and two M4 nuts. Slide the station in from outside so its slots pass the standoffs, stand the
keeper behind them, and screw it to the shoulder from the outer side. The steel base is not drilled.

The keeper clamps on the standoffs, which pulls the station against the steel. It is meant to leave a gap of up to
about 0.7 mm at the shoulder. Tighten until snug.

## Checked so far
- In CAD, a simplified gripper and arm links swung out from the park pose by the shoulder, to 43 degrees, without
  touching the station. Wiring and the arm's screws were not included. This was before the inner stops were
  extended to both ends, and has not been repeated.
- Strength is not tested.
- No switch or LED mount yet. There are two slots for a switch bracket and an anchor for a cable tie.
