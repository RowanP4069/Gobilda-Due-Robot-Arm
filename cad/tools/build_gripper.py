# Build the gripper as links to converted goBILDA part documents, plus the foam finger sleeves.
# Frame: origin on the wrist rotation axis, at the 1202 bracket's underside (= the 1301 hub's flat face);
# X front (the gear side), Y left (the servo side), Z up towards the fingertips. Link 4 frame: Z = 111.0 (build_link4.py).
# The hub clamps on a round shaft, so wrist rotation zero is not registered (PARKED.md); X front is a modelling choice.
# Three sub-assemblies, so the fingers can move:
#   Body          plates, standoffs, bearings, servo, bracket, and the wrist's 1911 shaft and 1301 hub
#   DrivenFinger  on the gripper servo: coupler, shaft, hub, gear, arm, foam. Origin on its pivot axis
#   IdleFinger    turned by the gear mesh, 1:1 and opposite: shaft, collar, hub, gear, arm, foam. Origin on its pivot axis
# Not modelled: screws, nuts, cables.
# Usage: freecad.cmd build_gripper.py -- <cad_dir>
import sys, os, math, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
mods = os.path.join(cad, 'vendor', 'modified')            # local modified copies of goBILDA parts

# Dimensions (mm): goBILDA geometry (STEP) unless marked
BRACKET = 24.0         # 1202: bore axis to the outer face of the other leg, both legs
PLATE_Z = 48.0         # plate centre: 1202 holes (y +-8, z 32) on plate holes 16 below centre (photos)
PIVOT_Y = 24.0         # finger pivots either side of centre: 60T mod 0.8 gears mesh at 48.0
PL_1123, PL_1800 = 2.5, 3.0            # plate thicknesses
STANDOFF = 26.0        # 1501-0006-0260 between the plates (measured 25.8)
STANDOFF_HOLES = [(y, PLATE_Z + z) for y in (-40, 40) for z in (-16, 16)]   # photos
BRG_BODY = 4.0         # 1611 body length behind its flange
HUB_L = 8.0            # 1308 overall length
GEAR_T = 4.0           # 2312
ARM_T = 4.0            # 1914 (measured 4)
SERVO_EAR_TOP = -8.5   # servo local z of the ear face towards the spline
SPLINE_END = 5.7       # servo local z of the spline end
CPL_FACE, CPL_AXIS = 14.02, (-51.86, 22.04)   # 4001 bore end face (local y) and axis (local x, z)
CPL_SOCKET = (-1.48, 1.42)                    # 4001 spline socket (local y)
CPL_BORE = 11.0                               # 4001 6 mm bore depth
IDLE_SHAFT, DRIVE_SHAFT = 50.0, 20.0   # idle: measured 50. Drive: ASSUMED; hidden, but its end is flush with the hub
                                       # (photo), which leaves room for 25 mm at most; goBILDA lists 20 and 30
WRIST_SHAFT_TOP = 13.0 # 1911 end above the bracket's underside: 28.0 (measured) and 15.0 (build_link4.py) above the channel
LEAN = 1.5             # degrees, both fingers towards +Y. The gears' teeth line up with the arms, so meshing needs the two
                       # leans to add up to 3 (half a tooth): parallel fingers lean 1.5 each. Direction from the photo
FOAM_T = 5.4           # foam board, one each side of the arm (measured)
# Foam outline (towards the other finger, up from the pivot), scaled from a photo on the arm's holes: +-2 mm
FOAM = [(-11, 24), (13.5, 30), (13.6, 43), (10.9, 74), (8.7, 90), (4.4, 91.5), (-3.9, 87), (-7.5, 80), (-8.5, 64), (-9.7, 46)]

x_f0 = BRACKET                      # front plate, back face (on the bracket)
x_f1 = x_f0 + PL_1123
x_r0 = x_f0 - STANDOFF              # rear plate, front face
x_r1 = x_r0 - PL_1800               # rear plate, back face; the servo ears sit on it
x_hub = x_f0 + BRG_BODY             # front bearing body end; the hubs sit against it
x_gear = x_hub + HUB_L
x_arm = x_gear + GEAR_T
x_foam_f = x_arm + ARM_T
x_col = x_r0 - BRG_BODY             # rear bearing body end; the collar sits against it
spline_tip = x_r1 + SPLINE_END - SERVO_EAR_TOP
x_cpl = spline_tip - (CPL_SOCKET[1] - CPL_SOCKET[0]) + (CPL_FACE - CPL_SOCKET[0])   # coupler fully on the spline
print(f'front plate to gear face {x_gear - x_f1:.1f} (measured 9)')
print(f'coupler to front bearing flange {x_f0 - 1 - x_cpl:.2f}')
print(f'idle shaft: hub face to collar end {x_gear - (x_col - 8.5):.1f}, shaft {IDLE_SHAFT:.0f}')
print(f'drive shaft: {x_cpl - (x_gear - DRIVE_SHAFT):.1f} in the coupler (bore {CPL_BORE:.0f} deep; longest shaft that fits {x_gear - x_cpl + CPL_BORE:.1f})')

def place(cols, local, world):
    """Placement with part axes x, y, z along the given world directions, putting local point on world point."""
    assert (V(*cols[0]).cross(V(*cols[1])) - V(*cols[2])).Length < 1e-9, 'left-handed axes'
    m = FreeCAD.Matrix(cols[0][0], cols[1][0], cols[2][0], 0,
                       cols[0][1], cols[1][1], cols[2][1], 0,
                       cols[0][2], cols[1][2], cols[2][2], 0, 0, 0, 0, 1)
    r = FreeCAD.Placement(m).Rotation
    return FreeCAD.Placement(V(*world) - r.multVec(V(*local)), r)
X, Y, Z = (1,0,0), (0,1,0), (0,0,1)
def neg(a): return tuple(-c for c in a)

srcs = {}
def src(pn, folder=vend):
    if pn not in srcs:
        srcs[pn] = FreeCAD.openDocument(os.path.join(folder, pn + '.FCStd')).Objects[0]
        if not srcs[pn].Placement.isIdentity():   # links ignore the source placement; positions assume identity
            print(f'WARNING {pn} source placement is not identity')
    return srcs[pn]

# Modified part: the 1800 STEP also holds its loose screws and nuts; keep the plate only.
PLATE = '1800-0040-0001-plate'
os.makedirs(mods, exist_ok=True)
mdoc = FreeCAD.newDocument(PLATE.replace('-', '_'))
o = mdoc.addObject('Part::Feature', 'P' + PLATE.replace('-', '_'))
o.Label = '1800-0040-0001 Servo Pattern Plate, without its hardware'
# in a compound, so the solid's own location inside the STEP assembly is not turned into an object placement
o.Shape = Part.makeCompound([max(src('1800-0040-0001').Shape.Solids, key=lambda s: s.Volume)])
mdoc.recompute()
mdoc.saveAs(os.path.join(mods, PLATE + '.FCStd'))
FreeCAD.closeDocument(mdoc.Name)
src(PLATE, mods)

def bearing(x, y, outward):
    return place((Z if outward < 0 else neg(Z), X if outward < 0 else neg(X), Y), (0, BRG_BODY, 0), (x, y, PLATE_Z))

body = [
 ('wrist_hub',     '1301-0016-0010', place((Y, Z, X), (-28.05, -4.76, 24), (0, 0, 0))),   # flat face on the bracket, boss down on Link 4's bearing, clamp slot to the back (photos)
 ('wrist_shaft',   '1911-0025-1036', place((X, neg(Z), Y), (0, -1.5, 0), (0, 0, WRIST_SHAFT_TOP))),
 ('bracket',       '1202-0001-0001', place((Y, Z, X), (0, 0, 0), (0, 0, 0))),
 ('plate_front',   '1123-0048-0096', place((X, Y, Z), (-24, 48, -21.5), (x_f0, 0, PLATE_Z))),
 ('plate_rear',    PLATE,            place((Y, neg(X), Z), (-70.65, 20.48, 4.08), (x_r0, -PIVOT_Y, PLATE_Z))),
 ('servo',         '2000-0025-0002', place((Y, Z, X), (-9.9, 0, SERVO_EAR_TOP), (x_r1, PIVOT_Y, PLATE_Z))),
 ('bearing_front_driven', '1611-0514-0006', bearing(x_f0, PIVOT_Y, 1)),
 ('bearing_front_idle',   '1611-0514-0006', bearing(x_f0, -PIVOT_Y, 1)),
 ('bearing_rear_idle',    '1611-0514-0006', bearing(x_r0, -PIVOT_Y, -1)),
]
s26 = src('1501-0006-0260').Shape
axis = max((f for f in s26.Faces if isinstance(f.Surface, Part.Cylinder)), key=lambda f: f.Area).Surface.Axis
rot = FreeCAD.Rotation(axis, V(1, 0, 0))
tmp = s26.copy(); tmp.Placement = FreeCAD.Placement(V(), rot); bb = tmp.BoundBox
end = min(v.X for v in tmp.Vertexes)      # bounding boxes of these parts are slightly oversize
for i, (y, z) in enumerate(STANDOFF_HOLES):
    body.append((f'standoff26_{i}', '1501-0006-0260',
                 FreeCAD.Placement(V(x_r0 - end, y - bb.Center.y, z - bb.Center.z), rot)))

# Finger parts in the finger's own frame: origin on its pivot axis (X as the gripper's), Z along the arm.
# The shaft flats, hub set screws and collar screw face the same way: up the arm (driven), towards the other finger (idle).
def finger(flat, shaft_pn, shaft_l):
    f = V(*flat)
    n = tuple(round(c) for c in (-f))                      # part local z: away from the flat
    xs = tuple(round(c) for c in V(1, 0, 0).cross(V(*n)))    # local x for parts with local y along +X
    xh = tuple(-c for c in xs)                             # local x for parts with local y along -X
    return xh, n, [
        ('hub',   '1308-0016-1006', place((xh, neg(X), n), (6.16, -15.92, 4.92), (x_gear, 0, 0))),
        ('shaft', shaft_pn, place((xs, X, n), (0, shaft_l, 0), (x_gear, 0, 0))),
        ('gear',  '2312-0414-0060', place((Y, Z, X), (0, 0, 0), (x_gear, 0, 0))),
        ('arm',   '1914-0014-0072', place((neg(Y), Z, neg(X)), (0, 0, ARM_T), (x_arm, 0, 0))),   # counterbore to the gear
    ]
_, _, driven = finger(Z, '2101-0006-0020', DRIVE_SHAFT)
driven.append(('coupler', '4001-0025-0006', place((neg(Y), X, Z), (CPL_AXIS[0], CPL_FACE, CPL_AXIS[1]), (x_cpl, 0, 0))))
xh, n, idle = finger(Y, '2101-0006-0050', IDLE_SHAFT)
idle.append(('collar', '2920-0001-0006', place((xh, neg(X), n), (-59.3, 5.43, 24.7), (x_col, 0, 0))))

doc = FreeCAD.newDocument('gripper')
doc.saveAs(os.path.join(cad, 'gripper.FCStd'))
top = doc.addObject('App::Part', 'Gripper')
top.Label = 'Gripper'
placed = {}      # name -> (sub-assembly, shape in the gripper frame)
def sub(name, label, pl):
    p = doc.addObject('App::Part', name)
    p.Label, p.Placement, p.Visibility = label, pl, True
    top.addObject(p)
    return p
def report(name, group, shp):
    shp.Placement = group.Placement.multiply(shp.Placement)
    placed[name] = (group.Name, shp)
    b = shp.BoundBox
    print(f'{name:21s} x[{b.XMin:6.1f},{b.XMax:6.1f}] y[{b.YMin:6.1f},{b.YMax:6.1f}] z[{b.ZMin:6.1f},{b.ZMax:6.1f}]')
def add(group, prefix, items):
    for name, pn, pl in items:
        lk = doc.addObject('App::Link', prefix + name)
        lk.LinkedObject, lk.Placement = src(pn), pl
        group.addObject(lk)
        lk.Visibility = True
        shp = src(pn).Shape.copy(); shp.Placement = pl
        report(prefix + name, group, shp)
top.Visibility = True
lean = FreeCAD.Rotation(V(1, 0, 0), -LEAN)      # towards +Y
g_body = sub('Body', 'Gripper body', FreeCAD.Placement())
g_drv = sub('DrivenFinger', 'Driven finger (on the servo)', FreeCAD.Placement(V(0, PIVOT_Y, PLATE_Z), lean))
g_idl = sub('IdleFinger', 'Idle finger (geared 1:1, opposite)', FreeCAD.Placement(V(0, -PIVOT_Y, PLATE_Z), lean))
add(g_body, '', body)
add(g_drv, 'driven_', driven)
add(g_idl, 'idle_', idle)
for group, prefix, inward in ((g_drv, 'driven_', -1), (g_idl, 'idle_', 1)):
    for side, x in (('front', x_foam_f), ('back', x_arm - FOAM_T)):
        pts = [V(x, inward * a, b) for a, b in FOAM]
        o = doc.addObject('Part::Feature', f'{prefix}foam_{side}')
        o.Label = f'Foam board {FOAM_T} mm, {side} (outline approximate)'
        s = Part.Face(Part.makePolygon(pts + pts[:1])).extrude(V(FOAM_T, 0, 0))
        o.Shape = s
        group.addObject(o); o.Visibility = True
        report(o.Name, group, s.copy())

# Checks: shared hole axes, pivots, overlaps
def x_holes(name, rmin=1.5, rmax=2.4):
    return [(f.Surface.Center.y, f.Surface.Center.z) for f in placed[name][1].Faces
            if isinstance(f.Surface, Part.Cylinder) and rmin <= f.Surface.Radius <= rmax and abs(f.Surface.Axis.x) > 0.999]
def near(p, holes): return round(min(math.hypot(q[0] - p[0], q[1] - p[1]) for q in holes), 2)
for pl in ('plate_front', 'plate_rear'):
    print(f'standoffs to nearest {pl} hole:', [near(p, x_holes(pl)) for p in STANDOFF_HOLES])
print('bracket screws to nearest plate_front hole:', [near((y, 32), x_holes('plate_front')) for y in (-8, 8)],
      'and bracket hole:', [near((y, 32), x_holes('bracket')) for y in (-8, 8)])
big = {n: [(round(q[0], 2), round(q[1], 2)) for q in set(x_holes(n, 6.9, 7.1))] for n in ('plate_front', 'plate_rear')}
print('14 mm holes:', big)
print('servo ear holes to nearest plate_rear hole:', sorted({near(p, x_holes('plate_rear')) for p in x_holes('servo', 2.2, 2.3)}))
for p in ('driven_', 'idle_'):
    print(f'{p}hub screws to nearest arm hole:',
          sorted({near(q, x_holes(p + 'arm')) for q in x_holes(p + 'hub', 1.6, 1.7)}))
names = list(placed)
for i, a in enumerate(names):
    for b in names[i + 1:]:
        sa, sb = placed[a][1], placed[b][1]
        if sa.BoundBox.intersect(sb.BoundBox):
            v = sa.common(sb).Volume
            if v > 0.5: print(f'OVERLAP {a} / {b}: {v:.1f} mm3')
doc.recompute()
doc.save()

# freecadcmd writes no GuiDocument.xml, and the GUI then opens every object hidden.
# Add a minimal one: the assemblies and their contents visible, origin axes and planes hidden.
import zipfile, shutil
fn = doc.FileName
shown = lambda o: o.TypeId in ('App::Part', 'App::Link', 'Part::Feature')
vps = ''.join(
    f'<ViewProvider name="{o.Name}" expanded="{1 if o.TypeId == "App::Part" else 0}"><Properties Count="1">'
    f'<Property name="Visibility" type="App::PropertyBool"><Bool value="{"true" if shown(o) else "false"}"/></Property>'
    f'</Properties></ViewProvider>' for o in doc.Objects)
gui = (f'<?xml version="1.0" encoding="utf-8"?>\n<Document SchemaVersion="1">'
       f'<ViewProviderData Count="{len(doc.Objects)}">{vps}</ViewProviderData>'
       f'<Camera settings=""/></Document>\n')
tmp = fn + '.tmp'
with zipfile.ZipFile(fn) as zin, zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as zout:
    for item in zin.infolist():
        if item.filename != 'GuiDocument.xml':
            zout.writestr(item, zin.read(item.filename))
    zout.writestr('GuiDocument.xml', gui)
shutil.move(tmp, fn)
print('saved')
