# Build Link 2 (shoulder to elbow) as links to converted goBILDA part documents.
# Frame: origin on the shoulder axis; X front (along the shoulder and elbow axes), Y left, Z up the link.
# Elbow axis at (0, 0, ELBOW_Z). The elbow servo and the shoulder gear are at the front (+X).
# Boundaries (DECISIONS.md): parts fixed to an actuator output go with the child link. So Link 2 has
# the shoulder output parts (tube, both clamps, gear, spacer, shims) but not the gearbox housing,
# HS-785HB or pinion (Link 1); and the elbow servo, its plate and the elbow bearings, but not the elbow
# D-shaft, coupler or collar (Link 3, build_link3.py).
# Usage: freecad.cmd build_link2.py -- <cad_dir>
import sys, os, math, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
mods = os.path.join(cad, 'vendor', 'modified')            # local modified copies of goBILDA parts

# Dimensions (mm): goBILDA geometry unless marked measured
ELBOW_Z = 96.0      # 1123 1x5 end holes, 4 x 24 mm (measured ~98.7)
GAP = 50.0          # plate inner faces: cross-brace spacers 7 + 43 (measured 49.6)
PL_T = 2.5          # 1123 thickness (STEP)
CLAMP_T = 8.0       # 1302 clamp faces (STEP; measured 7.8)
SHIM_T, SHIMS = 1.0, 2          # 1500-0010-0032 plastic shims, in the housing recess behind the back clamp (assumed; hidden)
SHIM_ID, SHIM_OD = 32.0, 34.0   # goBILDA listing
TUBE_OD, TUBE_ID = 32.0, 27.0   # 4100-2732-0100, cut to fit between the plates (length assumed = GAP)
ROD_D, ROD_L = 4.0, 70.0        # M4 threaded rod (measured length)
NUT_AF, NUT_T = 7.0, 3.2        # M4 nut (ISO 4032)
ROD_Z, ROD_Y = 56.0, 16.0       # cross-brace holes: one 8 mm step from the centre hole towards the elbow, outer rows (photo)
SPACER_SHORT = 7.0              # 1502-0006-0070 at the front, 1502-0006-0430 behind it
SERVO_STANDOFF = 26.0  # front plate outer face to servo plate (iteration 1 list; as Link 3)
SERVO_PLATE_T = 3.0    # 1801 thickness (STEP)
SERVO_EAR_TOP = -8.5   # servo local z of the ear face towards the spline (STEP)
BRG_FLANGE = (4.0, 5.0)  # 1611 local y of flange faces (STEP); body y 0..4
CPL_FACE = 14.02    # 4001 local y of the 6 mm bore end face (STEP)
CPL_SOCKET = (-1.48, 1.42)  # 4001 local y of the spline socket (STEP)
CHAMFER = 5.0       # 45 deg trim on the elbow-end corners of both 1123s (as Link 3; photo)
SERVO_STANDOFF_HOLES = [(y, z) for y in (-16, 16) for z in (ELBOW_Z - 16, ELBOW_Z + 16)]  # as Link 3's wrist servo
# 3206 gearbox STEP solids (indices checked against volumes below)
GB = {'gear': (18, 14, 15, 16, 17), 'clamp': (11, 12), 'spacer': (13,), 'bearing': (8,)}   # 8, 9: output bearings

x_in = GAP / 2                       # plate inner faces at +-x_in
x_out = x_in + PL_T
x_sp_in = x_out + SERVO_STANDOFF     # servo plate inner face (front)
x_sp_out = x_sp_in + SERVO_PLATE_T   # servo plate outer face; servo ears sit on it
spline_tip = x_sp_out - (5.7 - SERVO_EAR_TOP)   # servo spline end (STEP z 5.7), pointing -X
x_cpl = spline_tip + (CPL_SOCKET[1] - CPL_SOCKET[0]) - (CPL_FACE - CPL_SOCKET[0])  # coupler fully on the spline

def place(cols, local, world):
    m = FreeCAD.Matrix(cols[0][0], cols[1][0], cols[2][0], 0,
                       cols[0][1], cols[1][1], cols[2][1], 0,
                       cols[0][2], cols[1][2], cols[2][2], 0, 0, 0, 0, 1)
    r = FreeCAD.Placement(m).Rotation
    return FreeCAD.Placement(V(*world) - r.multVec(V(*local)), r)

RZm90 = ((0,-1,0),(1,0,0),(0,0,1))    # local y -> +X
RZp90 = ((0,1,0),(-1,0,0),(0,0,1))    # local y -> -X
RPLATE = ((1,0,0),(0,0,1),(0,-1,0))   # 1123: thickness x -> X, length y -> Z (up), width z -> -Y
RSERVO = ((0,0,-1),(0,-1,0),(-1,0,0)) # spline (local z) -> -X, body length (local x) -> -Z
R1801 = ((0,0,-1),(-1,0,0),(0,1,0))   # thickness y -> -X, length x -> -Z (as the servo)
RGB = ((0,0,-1),(1,0,0),(0,-1,0))     # 3206 STEP: output axis y -> X (gear side front), pinion side x -> -Z (down)
servo_cz = ELBOW_Z - 9.85             # servo body centre: spline at servo local x = -9.85 (STEP)

# Modified parts, saved in cad/vendor/modified/:
os.makedirs(mods, exist_ok=True)
def save_mod(name, label, shape):
    mdoc = FreeCAD.newDocument(name.replace('-', '_'))
    o = mdoc.addObject('Part::Feature', 'P' + name.replace('-', '_'))
    o.Label = label
    o.Shape = shape
    mdoc.recompute()
    mdoc.saveAs(os.path.join(mods, name + '.FCStd'))

# 1) 1123 1x5 with both elbow-end corners (local y = 144 end) trimmed at 45 degrees.
TRIM = '1123-0048-0144-trim'
sh = FreeCAD.openDocument(os.path.join(vend, '1123-0048-0144.FCStd')).Objects[0].Shape
bb = sh.BoundBox
cut = None
for zc, s in ((bb.ZMax, -1), (bb.ZMin, 1)):
    x0, y1 = bb.XMin - 1, bb.YMax
    tri = Part.Face(Part.makePolygon([V(x0, y1 + 1, zc + s * (CHAMFER + 1)), V(x0, y1 - CHAMFER - 1, zc - s),
                                      V(x0, y1 + 1, zc - s), V(x0, y1 + 1, zc + s * (CHAMFER + 1))]))
    p = tri.extrude(V(bb.XLength + 2, 0, 0))
    cut = p if cut is None else cut.fuse(p)
save_mod(TRIM, '1123-0048-0144 Pattern Plate (1x5), elbow-end corners trimmed 5 mm x 45 deg', sh.cut(cut))

# 2) Output-side pieces of the 3206 gearbox STEP (gear with its 4 screws, kit clamp = 1302-0032-0032,
#    kit spacer = 1506-0032-0004). The housing, servo, pinion and stock hub-shaft are not used here.
gb_all = FreeCAD.openDocument(os.path.join(vend, '3206-0002-0009.FCStd')).Objects[0].Shape
gb = gb_all.Solids
vols = {k: round(sum(gb[i].Volume for i in idx) / 1000, 2) for k, idx in GB.items()}
print('3206 piece volumes cm3:', vols, '(expect gear 15.67, clamp 5.61, spacer 0.84, bearing 1.9)')
for k, label in (('gear', 'gear (hub-mount, 32 mm bore) with 4 screws'), ('clamp', 'clamping hub (= 1302-0032-0032)'),
                 ('spacer', 'spacer (= 1506-0032-0004)')):
    save_mod('3206-0002-0009-' + k, '3206-0002-0009 ' + label + ', from the gearbox STEP',
             Part.makeCompound([gb[i] for i in GB[k]]))
gear_bore = [f.Surface for f in gb[GB['gear'][0]].Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 16.02) < 0.01][0]
AX, AZ = gear_bore.Center.x, gear_bore.Center.z      # output axis in STEP coords (along STEP y)
def yfaces(i):
    return sorted({round(f.CenterOfMass.y, 3) for f in gb[i].Faces if isinstance(f.Surface, Part.Plane) and abs(abs(f.Surface.Axis.y) - 1) < 1e-6})
# The housing (1803-0043-0002) is in the STEP as a closed shell, not a solid. Its back face stands 3.3 mm
# proud of the back bearing; the back clamp sits flush on it (photo).
housing = max(gb_all.Shells, key=lambda s: len(s.Faces))
u_housing = min(f.CenterOfMass.y for f in housing.Faces
                if isinstance(f.Surface, Part.Plane) and abs(f.Surface.Axis.y) > 0.999 and f.Area > 100)
u_clamp = (yfaces(GB['clamp'][0])[0], yfaces(GB['clamp'][0])[-1])
u_web = yfaces(GB['gear'][0])[1]                       # gear web face towards the clamp (rim is 3 mm proud of it)
u_spacer = yfaces(GB['spacer'][0])[0]
u_brg = yfaces(GB['bearing'][0] + 1)[-1]               # front bearing outer face, which the gear spacer rides on (solid 9)
def gb_place(u_at, x_at):
    """Placement of a 3206 piece: STEP y = u_at goes to X = x_at, output axis onto the link X axis."""
    return place(RGB, (AX, u_at, AZ), (x_at, 0, 0))
x_web = x_in - CLAMP_T                                 # front clamp bolted to the front plate, gear bolted to the clamp
pl_gear = gb_place(u_web, x_web)

parts = [
 ('plate_front',   TRIM, RPLATE, (-24, 24, -21.5), (x_in, 0, 0)),     # plate holes y = 24 (shoulder), 120 (elbow)
 ('plate_back',    TRIM, RPLATE, (-21.5, 24, -21.5), (-x_in, 0, 0)),
 ('gear',          '3206-0002-0009-gear', pl_gear),
 ('gear_spacer',   '3206-0002-0009-spacer', pl_gear),                  # rides with the gear, against its web
 ('clamp_front',   '3206-0002-0009-clamp', gb_place(u_clamp[1], x_in)),
 ('clamp_back',    '3206-0002-0009-clamp', gb_place(u_clamp[0], -x_in)),
 ('bearing_front', '1611-0514-0006', RZp90, (0, BRG_FLANGE[0], 0), (x_in, 0, ELBOW_Z)),    # flange inside
 ('bearing_back',  '1611-0514-0006', RZm90, (0, BRG_FLANGE[0], 0), (-x_in, 0, ELBOW_Z)),   # flange inside
 ('retainer',      '1504-0032-0020', place(RZp90, (0,1,0), (-x_in, 0, ELBOW_Z))
                   .multiply(FreeCAD.Placement(V(), FreeCAD.Rotation(V(0,1,0), 45)))),     # over the back bearing flange
 ('servo_plate',   '1801-0040-0001', R1801, (0,0,0), (x_sp_out, 0, servo_cz)),
 ('servo',         '2000-0025-0002', RSERVO, (-9.85, 0, SERVO_EAR_TOP), (x_sp_out, 0, ELBOW_Z)),
]
doc = FreeCAD.newDocument('link2_shoulder_elbow')
doc.saveAs(os.path.join(cad, 'link2-shoulder-elbow.FCStd'))
part = doc.addObject('App::Part', 'Link2')
part.Label = 'Link 2 (shoulder to elbow)'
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
h_plate = {s: x_holes(TRIM, pl_of['plate_' + s]) for s in ('front', 'back')}
extra = []
for i, (y, z) in enumerate(SERVO_STANDOFF_HOLES):  # 1501-0006-0260: front plate outer face to servo plate
    extra.append((f'standoff26_{i}', '1501-0006-0260', axial('1501-0006-0260', y, z, x_out, 1, x_sp_in)))
    print(f'standoff26_{i} y={y:4} z={z:5}  nearest hole plate front {nearest((y, z), h_plate["front"]):.2f}  (1801 slot: check render)')
for i, y in enumerate((-ROD_Y, ROD_Y)):           # cross brace: 7 mm spacer at the front, 43 mm behind it
    extra.append((f'brace_spacer7_{i}', '1502-0006-0070', axial('1502-0006-0070', y, ROD_Z, x_in, -1)))
    extra.append((f'brace_spacer43_{i}', '1502-0006-0430', axial('1502-0006-0430', y, ROD_Z, x_in - SPACER_SHORT, -1)))
    print(f'brace y={y} z={ROD_Z}  nearest hole plate front {nearest((y, ROD_Z), h_plate["front"]):.2f} back {nearest((y, ROD_Z), h_plate["back"]):.2f}')
h_clamp = x_holes('3206-0002-0009-clamp', pl_of['clamp_front'], 1.5, 2.1)
print('front clamp threaded holes to plate holes:', sorted(round(nearest(p, h_plate['front']), 2) for p in h_clamp))
ret = x_holes('1504-0032-0020', pl_of['retainer'], 1.6, 1.7)   # tapped M4 holes
print('retainer tapped holes to back plate holes:', [round(nearest(p, h_plate['back']), 2) for p in ret])
x_spacer_in = x_web - (u_web - u_spacer)                 # gear spacer face towards the housing
x_hback = -x_in + CLAMP_T                               # housing back face, flush with the back clamp
x_brg = x_hback + (u_brg - u_housing)                   # front bearing outer face
print(f'shoulder: gear web {x_web:.2f}, gear rim to front plate {x_in - (x_web + 3.0):.2f}, '
      f'gear spacer to front bearing {x_spacer_in - x_brg:.2f} (negative = overlap: the stack is 50.6 mm in the 50 mm gap), '
      f'housing back face at x {x_hback:.2f}')
print(f'elbow: servo plate {x_sp_in}/{x_sp_out}, spline tip {spline_tip:.2f}, coupler bore face {x_cpl:.2f} '
      f'(front bearing body ends at {x_in + BRG_FLANGE[0]:.2f}; gap {x_cpl - (x_in + BRG_FLANGE[0]):.2f}). '
      f'build_link3.py uses ELBOW_CPL_FACE = {x_cpl:.2f}, ELBOW_COLLAR_FACE = {x_in - (BRG_FLANGE[1] - BRG_FLANGE[0]):.2f}')
print(f'faces x: plate in {x_in} out {x_out}')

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

# Simple non-goBILDA or cut parts, as plain solids
def feature(name, label, shape):
    o = doc.addObject('Part::Feature', name)
    o.Label = label
    o.Shape = shape
    part.addObject(o)
    o.Visibility = True
ring = lambda od, idia, x0, l: Part.makeCylinder(od/2, l, V(x0, 0, 0), V(1,0,0)).cut(Part.makeCylinder(idia/2, l, V(x0, 0, 0), V(1,0,0)))
feature('tube', f'4100-2732-0100 tube, cut to {GAP:g} mm (length assumed)', ring(TUBE_OD, TUBE_ID, -x_in, GAP))
for i in range(SHIMS):
    feature(f'shim_{i}', f'1500-0010-0032 shim ({SHIM_T} x {SHIM_ID:g} ID x {SHIM_OD:g} OD)',
            ring(SHIM_OD, SHIM_ID, x_hback + i * SHIM_T, SHIM_T))
for i, y in enumerate((-ROD_Y, ROD_Y)):
    feature(f'brace_rod_{i}', f'M4 threaded rod, {ROD_L:g} mm', Part.makeCylinder(ROD_D/2, ROD_L, V(-ROD_L/2, y, ROD_Z), V(1,0,0)))
    for side, x0 in (('front', x_out), ('back', -x_out - NUT_T)):
        r = NUT_AF / math.sqrt(3)   # hexagon corner radius
        hexagon = Part.makePolygon([V(x0, y + r * math.cos(a * math.pi / 3), ROD_Z + r * math.sin(a * math.pi / 3)) for a in range(7)])
        nut = Part.Face(hexagon).extrude(V(NUT_T, 0, 0)).cut(Part.makeCylinder(ROD_D/2, NUT_T, V(x0, y, ROD_Z), V(1,0,0)))
        feature(f'brace_nut_{side}_{i}', 'M4 nut', nut)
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
