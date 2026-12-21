# Build Link 3 (elbow to wrist pitch) as links to converted goBILDA part documents.
# Frame: origin on the elbow axis; X front (along the pitch axes), Y left, Z up the link.
# Wrist pitch axis at (0, 0, WRIST_Z). The wrist servo is at the back (-X).
# Boundaries (DECISIONS.md): parts fixed to an actuator output go with the child link. So Link 3 has
# the elbow D-shaft, coupler and collar (on Link 2's elbow servo) and its own wrist servo and the
# bearings in its side plates, but not the wrist D-shaft or coupler (Link 4, build_link4.py).
# Usage: freecad.cmd build_link3.py -- <cad_dir>
import sys, os, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
mods = os.path.join(cad, 'vendor', 'modified')            # local modified copies of goBILDA parts

# Dimensions (mm): goBILDA geometry unless marked measured
WRIST_Z = 104.0     # elbow to wrist axis, 13 x 8 mm (measured ~104)
HUB_LEN = 16.0      # 1312 hub end faces; it sits directly between the 1108s (measured outer faces 20.9)
PL_1108 = 2.4       # 1108 thickness (STEP)
PL_1123 = 2.5       # 1123 thickness (STEP)
STANDOFF = 12.0     # 1108 outer face to 1123 inner face (measured 1123 outer faces 50.6)
SERVO_STANDOFF = 26.0  # 1123 back outer face to servo plate (measured)
SERVO_PLATE_T = 3.0    # 1801 thickness (STEP)
SERVO_EAR_TOP = -8.5   # servo local z of the ear face towards the spline (STEP)
BRG_FLANGE = (4.0, 5.0)  # 1611 local y of flange faces (STEP); body y 0..4
CPL_FACE = 14.02    # 4001 local y of the 6 mm bore end face (STEP)
CPL_AXIS = (-51.86, 22.04)  # 4001 local (x, z) of its axis (STEP)
CPL_SOCKET = (-1.48, 1.42)  # 4001 local y of the spline socket (STEP)
CPL_GAP = 1.0       # air gap, coupler bore end to back bearing flange (measured, about); it only stops the bearing walking
SHIM_T = 0.9        # shim at each end of the cross spacer: (44.8 - 43) / 2 (measured 44.8)
SHIM_OD, SHIM_ID = 8.0, 4.3  # assumed
CHAMFER = 5.0       # 45 deg trim on the top corners of both 1123s (measured, about)
SHAFT_TURN = 90    # D-flat on the hub's D-bore (least overlap with the hub)
# Elbow output parts, placed from Link 2's geometry (build_link2.py prints these values)
ELBOW_CPL_FACE = 29.70     # coupler 6 mm bore end face, fully on the elbow servo spline
ELBOW_COLLAR_FACE = 24.0   # Link 2 front bearing flange, inner side; the collar holds the bearing in
CPL_BORE = 11.0            # 4001 6 mm bore depth (STEP local y 3.02..14.02); the shaft is fully in it
COLLAR_AXIS = (-59.26, 24.70)  # 2920 local (x, z) of its axis (STEP); faces at local y 5.43 and 13.93
COLLAR_FACE = 5.43
HUB_TURN, HUB_SHIFT = 45, 0.88  # as Link 4: hub square holes on the 1108's on-axis holes; centred
STANDOFF_HOLES = [(y, z) for y in (-16, 16) for z in (40, 64)]   # 1108 to 1123 (photos)
SERVO_STANDOFF_HOLES = [(y, z) for y in (-16, 16) for z in (88, 120)]  # 1123 to 1801 slots (goBILDA geometry)
CROSS_HOLE = (16, 72)   # 1502-0006-0430 between the 1123s (photo, front view)

x_hub = HUB_LEN / 2                      # 1108 inner faces
x_1108 = x_hub + PL_1108                  # 1108 outer faces
x_in = x_1108 + STANDOFF                  # 1123 inner faces
x_out = x_in + PL_1123                    # 1123 outer faces
x_sp_in = -(x_out + SERVO_STANDOFF)       # servo plate inner face (back)
x_sp_out = x_sp_in - SERVO_PLATE_T        # servo plate outer face; servo ears sit on it
x_cpl = -(x_out + (BRG_FLANGE[1] - BRG_FLANGE[0]) + CPL_GAP)  # wrist coupler (Link 4) bore end face, CPL_GAP from the back bearing flange

def place(cols, local, world):
    m = FreeCAD.Matrix(cols[0][0], cols[1][0], cols[2][0], 0,
                       cols[0][1], cols[1][1], cols[2][1], 0,
                       cols[0][2], cols[1][2], cols[2][2], 0, 0, 0, 0, 1)
    r = FreeCAD.Placement(m).Rotation
    return FreeCAD.Placement(V(*world) - r.multVec(V(*local)), r)

RZm90 = ((0,-1,0),(1,0,0),(0,0,1))    # local y -> +X
RZp90 = ((0,1,0),(-1,0,0),(0,0,1))    # local y -> -X
R1123 = ((1,0,0),(0,0,-1),(0,1,0))    # thickness x -> X, length y -> down, width z -> Y
RSERVO = ((0,0,-1),(0,1,0),(1,0,0))   # spline (local z) -> +X, body length (local x) -> -Z
R1801 = ((0,0,-1),(1,0,0),(0,-1,0))   # thickness y -> +X, length x -> -Z (as the servo)
servo_cx = WRIST_Z - 9.85             # servo body centre: spline at servo local x = -9.85 (STEP)

# Modified part: 1123 with both top corners (local y = 0 end) trimmed at 45 degrees.
os.makedirs(mods, exist_ok=True)
TRIM = '1123-0048-0096-trim'
src1123 = FreeCAD.openDocument(os.path.join(vend, '1123-0048-0096.FCStd'))
sh = src1123.Objects[0].Shape
bb = sh.BoundBox
cut = None
for zc, s in ((bb.ZMax, -1), (bb.ZMin, 1)):
    # triangle overshooting the corner by 1 mm; its hypotenuse is the chamfer line
    x0 = bb.XMin - 1
    tri = Part.Face(Part.makePolygon([V(x0, -1, zc + s * (CHAMFER + 1)), V(x0, CHAMFER + 1, zc - s),
                                      V(x0, -1, zc - s), V(x0, -1, zc + s * (CHAMFER + 1))]))
    p = tri.extrude(V(bb.XLength + 2, 0, 0))
    cut = p if cut is None else cut.fuse(p)
mdoc = FreeCAD.newDocument('trim1123')
mobj = mdoc.addObject('Part::Feature', 'P1123_trim')
mobj.Label = '1123-0048-0096 Pattern Plate (1x3), top corners trimmed 5 mm x 45 deg'
mobj.Shape = sh.cut(cut)
mdoc.recompute()
mdoc.saveAs(os.path.join(mods, TRIM + '.FCStd'))

parts = [
 ('plate1108_front', '1108-0001-0002', RZm90, (0,0,0), (x_hub + PL_1108/2, 0, 0)),
 ('plate1108_back',  '1108-0001-0002', RZm90, (0,0,0), (-(x_hub + PL_1108/2), 0, 0)),
 ('elbow_hub',       '1312-0016-1006', FreeCAD.Placement(V(HUB_SHIFT,0,0), FreeCAD.Rotation(V(1,0,0), HUB_TURN))
                     .multiply(place(((0,0,-1),(0,1,0),(1,0,0)), (-23.5,-17.2,24.6), (0,0,0)))),
 ('plate1123_front', TRIM, R1123, (-24, 24, -21.5), (x_in, 0, WRIST_Z)),
 ('plate1123_back',  TRIM, R1123, (-21.5, 24, -21.5), (-x_in, 0, WRIST_Z)),
 ('bearing_front',   '1611-0514-0006', RZp90, (0, BRG_FLANGE[0], 0), (x_in, 0, WRIST_Z)),    # flange inside
 ('bearing_back',    '1611-0514-0006', RZp90, (0, BRG_FLANGE[0], 0), (-x_out, 0, WRIST_Z)),  # flange outside
 ('retainer',        '1504-0032-0020', place(RZm90, (0,1,0), (x_in, 0, WRIST_Z))
                     .multiply(FreeCAD.Placement(V(), FreeCAD.Rotation(V(0,1,0), 45)))),     # 16 mm counterbore (local y 0..1) over the flange
 ('elbow_shaft',     '2101-0006-0070', FreeCAD.Placement(V(), FreeCAD.Rotation(V(1,0,0), SHAFT_TURN))
                     .multiply(place(RZp90, (0,0,0), (ELBOW_CPL_FACE + CPL_BORE, 0, 0)))),  # front end at the bore bottom
 ('elbow_coupler',   '4001-0025-0006', RZp90, (CPL_AXIS[0], CPL_FACE, CPL_AXIS[1]), (ELBOW_CPL_FACE, 0, 0)),
 ('elbow_collar',    '2920-0001-0006', RZp90, (COLLAR_AXIS[0], COLLAR_FACE, COLLAR_AXIS[1]), (ELBOW_COLLAR_FACE, 0, 0)),
 ('servo_plate',     '1801-0040-0001', R1801, (0,0,0), (x_sp_out, 0, servo_cx)),
 ('servo',           '2000-0025-0002', RSERVO, (-9.85, 0, SERVO_EAR_TOP), (x_sp_out, 0, WRIST_Z)),
]
doc = FreeCAD.newDocument('link3_elbow_wrist')
doc.saveAs(os.path.join(cad, 'link3-elbow-wrist.FCStd'))
part = doc.addObject('App::Part', 'Link3')
part.Label = 'Link 3 (elbow to wrist pitch)'
part.Visibility = True  # freecadcmd has no GUI; set explicitly so the model shows when opened
srcs = {}
def src_shape(pn):
    if pn not in srcs:
        d = mods if os.path.exists(os.path.join(mods, pn + '.FCStd')) else vend
        srcs[pn] = FreeCAD.openDocument(os.path.join(d, pn + '.FCStd'))
    return srcs[pn].Objects[0].Shape

def x_holes(pn, pl, rmin=1.5, rmax=2.4):
    """World (y, z) of M4-size hole axes parallel to X in part pn placed at pl."""
    found = []
    for f in src_shape(pn).Faces:
        c = f.Surface
        if isinstance(c, Part.Cylinder) and rmin <= c.Radius <= rmax and abs(pl.Rotation.multVec(c.Axis).x) > 0.99:
            w = pl.multVec(c.Center)
            if not coaxial([(w.y, w.z)], found, 0.1):
                found.append((w.y, w.z))
    return found

def coaxial(a, b, tol=0.3):
    return [p for p in a if any(abs(p[0] - q[0]) < tol and abs(p[1] - q[1]) < tol for q in b)]

def nearest(p, holes):
    return min(((q[0] - p[0])**2 + (q[1] - p[1])**2) ** 0.5 for q in holes)

def axial(pn, y, z, x_near, sense, x_far=None):
    """Placement putting pn's axis on (y, z) along X, near end at x_near, extending in +X (sense 1) or -X (-1).
    With x_far, centre it between x_near and x_far instead (STEP standoffs are slightly over length)."""
    sh = src_shape(pn)
    axis = max((f for f in sh.Faces if isinstance(f.Surface, Part.Cylinder)), key=lambda f: f.Area).Surface.Axis
    rot = FreeCAD.Rotation(axis, V(sense, 0, 0))
    tmp = sh.copy(); tmp.Placement = FreeCAD.Placement(V(), rot)
    b = tmp.BoundBox
    if x_far is not None:
        return FreeCAD.Placement(V((x_near + x_far) / 2 - b.Center.x, y - b.Center.y, z - b.Center.z), rot)
    return FreeCAD.Placement(V(x_near - (b.XMin if sense > 0 else b.XMax), y - b.Center.y, z - b.Center.z), rot)

pl_of = {name: spec[0] if len(spec) == 1 else place(*spec) for name, pn, *spec in parts}
pn_of = {name: pn for name, pn, *_ in parts}
h1123 = {s: x_holes(TRIM, pl_of['plate1123_' + s]) for s in ('front', 'back')}
extra = []
for side, sense in (('front', 1), ('back', -1)):
    h1108 = x_holes('1108-0001-0002', pl_of['plate1108_' + side])
    for i, (y, z) in enumerate(STANDOFF_HOLES):   # 1501-0006-0120: 1108 outer face to 1123 inner face
        extra.append((f'standoff12_{side}_{i}', '1501-0006-0120', axial('1501-0006-0120', y, z, sense * x_1108, sense, sense * x_in)))
        print(f'standoff12_{side}_{i} y={y:4} z={z:4}  nearest hole 1108 {nearest((y, z), h1108):.2f}  1123 {nearest((y, z), h1123[side]):.2f}')
for i, (y, z) in enumerate(SERVO_STANDOFF_HOLES):  # 1501-0006-0260: back 1123 outer face to servo plate
    extra.append((f'standoff26_{i}', '1501-0006-0260', axial('1501-0006-0260', y, z, -x_out, -1, x_sp_in)))
    print(f'standoff26_{i} y={y:4} z={z:4}  nearest hole 1123 back {nearest((y, z), h1123["back"]):.2f}  (1801 slot: check render)')
y, z = CROSS_HOLE
extra.append(('cross_spacer', '1502-0006-0430', axial('1502-0006-0430', y, z, -(x_in - SHIM_T), 1)))
print(f'cross_spacer y={y} z={z}  nearest hole 1123 front {nearest((y, z), h1123["front"]):.2f} back {nearest((y, z), h1123["back"]):.2f}')
ret = x_holes('1504-0032-0020', pl_of['retainer'], 1.6, 1.7)   # tapped M4 holes
print('retainer tapped holes to 1123 front holes:', [round(nearest(p, h1123['front']), 2) for p in ret])
spline_top = x_sp_out + (5.7 - SERVO_EAR_TOP)          # servo spline end (STEP z 5.7)
socket_open = x_cpl - (CPL_FACE - CPL_SOCKET[0])        # coupler spline-end face
print(f'wrist spline engagement in Link 4 coupler {spline_top - socket_open:.2f} mm of {CPL_SOCKET[1] - CPL_SOCKET[0]:.2f} socket depth')
print(f'elbow shaft back end {ELBOW_CPL_FACE + CPL_BORE - 70:.2f} (Link 2 back plate outer face -27.5, back bearing body end -29.0)')
print(f'faces x: hub {x_hub} 1108 out {x_1108} 1123 in {x_in} out {x_out}  servo plate {x_sp_in}/{x_sp_out}  coupler face {x_cpl}')

for name, pn, *spec in parts + extra:
    src_shape(pn); src = srcs[pn].Objects[0]
    lk = doc.addObject('App::Link', name)
    lk.LinkedObject = src
    lk.Placement = spec[0] if len(spec) == 1 else place(*spec)
    part.addObject(lk)
    lk.Visibility = True
    if not src.Placement.isIdentity():   # links ignore the source placement; positions assume identity
        print(f'WARNING {pn} source placement is not identity: {src.Placement}')
    shp = src.Shape.copy(); shp.Placement = lk.Placement
    b = shp.BoundBox
    print(f'{name:18s} x[{b.XMin:6.1f},{b.XMax:6.1f}] y[{b.YMin:6.1f},{b.YMax:6.1f}] z[{b.ZMin:6.1f},{b.ZMax:6.1f}]')
# Shims (not goBILDA): one each end of the cross spacer
for side, x0 in (('front', x_in - SHIM_T), ('back', -x_in)):
    ring = Part.makeCylinder(SHIM_OD/2, SHIM_T, V(x0, *CROSS_HOLE), V(1,0,0)).cut(
           Part.makeCylinder(SHIM_ID/2, SHIM_T, V(x0, *CROSS_HOLE), V(1,0,0)))
    o = doc.addObject('Part::Feature', f'shim_{side}')
    o.Label = f'shim_{side} ({SHIM_T} x {SHIM_ID} ID x {SHIM_OD} OD, assumed)'
    o.Shape = ring
    part.addObject(o)
    o.Visibility = True
doc.recompute()
doc.save()

# freecadcmd writes no GuiDocument.xml, and the GUI then opens every object hidden.
# Add a minimal one: the Part and its contents visible, origin axes and planes hidden.
import zipfile, shutil
fn = doc.FileName
shown = lambda o: o.Name == part.Name or o.TypeId in ('App::Link', 'Part::Feature')
vps = ''.join(
    f'<ViewProvider name="{o.Name}" expanded="{1 if o.Name == part.Name else 0}"><Properties Count="1">'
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
