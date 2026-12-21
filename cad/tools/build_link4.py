# Build Link 4 (wrist rotation) as links to converted goBILDA part documents.
# Frame: origin on the wrist pitch axis; X front (along pitch axis), Y left, Z up.
# Usage: freecad.cmd build_link4.py -- <cad_dir>
import sys, os, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')

# Measured / derived values (mm)
GAP = 28.0          # inside faces of side plates: hub end faces 16 + 2 x 6 mm spacers (goBILDA; measured 27.8)
PLATE_T = 2.4       # 1108 thickness from STEP
CH_TOP = 96.0       # pitch axis to channel top surface: plate and channel holes coaxial (goBILDA; measured 95.5, 96.4)
CH_WALL = 2.5      # 1120 channel wall thickness (STEP)
CH_ROW2 = CH_TOP - 16.0  # second row of channel wall holes, 16 mm below top surface (goBILDA grid)
FRAME_TOP = CH_ROW2 + 3.3  # servo frame bolted through row 2; its side holes are mid-thickness (6.7 mm)
SERVO_EAR_TOP = -8.7   # servo local z of mounting-ear top face (STEP; ears sit under the frame)
CLAMP_HUB_TOP = CH_TOP + 16.5  # clamping hub top face (measured from channel top)
SHAFT_TOP = CH_TOP + 28.0      # 1911 servo shaft top end (measured from channel top)
PROTRUDE_LEFT = 16  # servo frame past channel left side (measured, about)
STANDOFF_HOLES = [(y, z) for y in (-16, 16) for z in (56, 64)]  # plate holes with 5 mm standoffs (photo, as built)
HUB_TURN = 45      # pitch hub turned about X: its 16 mm square holes on the plate's on-axis holes (as built)
HUB_SHIFT = 0.88   # centres the hub end faces (STEP: x -8.88 and +7.12 before shift) between the plates
# Wrist pitch output parts (on Link 3's wrist servo), placed from Link 3's geometry (build_link3.py)
WRIST_SHAFT_FRONT = 26.4   # D-shaft front end, flush with Link 3's front bearing (x_in + 4)
WRIST_CPL_FACE = -26.9     # coupler 6 mm bore end face (build_link3.py x_cpl)
SHAFT_TURN = 90            # D-flat on the pitch hub's D-bore (least overlap with the hub)
CPL_FACE = 14.02           # 4001 local y of the 6 mm bore end face (STEP)
CPL_AXIS = (-51.86, 22.04) # 4001 local (x, z) of its axis (STEP)

def place(cols, local, world):
    m = FreeCAD.Matrix(cols[0][0], cols[1][0], cols[2][0], 0,
                       cols[0][1], cols[1][1], cols[2][1], 0,
                       cols[0][2], cols[1][2], cols[2][2], 0, 0, 0, 0, 1)
    r = FreeCAD.Placement(m).Rotation
    return FreeCAD.Placement(V(*world) - r.multVec(V(*local)), r)

RZm90 = ((0,-1,0),(1,0,0),(0,0,1))
RZp90 = ((0,1,0),(-1,0,0),(0,0,1))
pc = GAP/2 + PLATE_T/2
frame_bottom = FRAME_TOP - 6.7
servo_off = frame_bottom - SERVO_EAR_TOP   # servo local origin height
parts = [
 ('plate_front', '1108-0001-0002', RZm90, (0,0,0), (pc,0,0)),
 ('plate_back',  '1108-0001-0002', RZm90, (0,0,0), (-pc,0,0)),
 ('channel',     '1120-0001-0048', ((1,0,0),(0,1,0),(0,0,1)), (0,24,2.5), (0,0,CH_TOP)),
 ('servo_frame', '1802-0043-0001', ((0,1,0),(0,0,1),(1,0,0)), (31.2,6.3,0), (0,24+PROTRUDE_LEFT,FRAME_TOP)),
 ('servo',       '2000-0025-0002', ((0,1,0),(-1,0,0),(0,0,1)), (-9.9,0,0), (0,0,servo_off)),
 ('pillow_upper','1603-0032-0010', ((1,0,0),(0,0,1),(0,-1,0)), (-41,18.7,6.9), (0,0,CH_TOP)),
 ('pillow_lower','1603-0032-0010', ((1,0,0),(0,0,-1),(0,1,0)), (-41,18.7,6.9), (0,0,CH_TOP-CH_WALL)),  # upper one turned over, under the web
 ('servo_shaft', '1911-0025-1036', ((1,0,0),(0,0,-1),(0,1,0)), (0,-1.5,0), (0,0,SHAFT_TOP)),  # spline end down on servo
 ('clamp_hub',   '1301-0016-0010', ((1,0,0),(0,0,1),(0,-1,0)), (-28,-4.44,24), (0,0,CLAMP_HUB_TOP)),  # local point is the 10 mm bore axis
 ('pitch_hub',   '1312-0016-1006', FreeCAD.Placement(V(HUB_SHIFT,0,0), FreeCAD.Rotation(V(1,0,0), HUB_TURN))
                 .multiply(place(((0,0,-1),(0,1,0),(1,0,0)), (-23.5,-17.2,24.6), (0,0,0)))),
 ('pitch_shaft', '2101-0006-0060', FreeCAD.Placement(V(), FreeCAD.Rotation(V(1,0,0), SHAFT_TURN))
                 .multiply(place(RZp90, (0,0,0), (WRIST_SHAFT_FRONT, 0, 0)))),
 ('pitch_coupler', '4001-0025-0006', RZm90, (CPL_AXIS[0], CPL_FACE, CPL_AXIS[1]), (WRIST_CPL_FACE, 0, 0)),
]  # wrist pitch bearings are in Link 3's side plates; the wrist servo is Link 3's (build_link3.py)
doc = FreeCAD.newDocument('link4_wrist')
doc.saveAs(os.path.join(cad, 'link4-wrist.FCStd'))
part = doc.addObject('App::Part', 'Link4')
part.Label = 'Link 4 (wrist rotation)'
part.Visibility = True  # freecadcmd has no GUI; set explicitly so the model shows when opened
srcs = {}
def src_shape(pn):
    if pn not in srcs:
        srcs[pn] = FreeCAD.openDocument(os.path.join(vend, pn + '.FCStd'))
    return srcs[pn].Objects[0].Shape

def x_holes(pn, pl, rmin=1.5, rmax=2.4):
    """World (y, z) of M4-size hole axes parallel to X in part pn placed at pl."""
    found = []
    for f in src_shape(pn).Faces:
        c = f.Surface
        if isinstance(c, Part.Cylinder) and rmin <= c.Radius <= rmax and abs(pl.Rotation.multVec(c.Axis).x) > 0.99:
            w = pl.multVec(c.Center)
            if not coaxial([(w.y, w.z)], found, 0.1):   # split faces and both ends of one hole count once
                found.append((w.y, w.z))
    return found

def coaxial(a, b, tol=0.3):
    return [p for p in a if any(abs(p[0] - q[0]) < tol and abs(p[1] - q[1]) < tol for q in b)]

def axial(pn, y, z, x_near, sense):
    """Placement putting pn's axis on (y, z) along X, near end at x_near, extending in +X (sense 1) or -X (-1)."""
    sh = src_shape(pn)
    axis = max((f for f in sh.Faces if isinstance(f.Surface, Part.Cylinder)), key=lambda f: f.Area).Surface.Axis
    rot = FreeCAD.Rotation(axis, V(sense, 0, 0))
    tmp = sh.copy(); tmp.Placement = FreeCAD.Placement(V(), rot)
    bb = tmp.BoundBox
    return FreeCAD.Placement(V(x_near - (bb.XMin if sense > 0 else bb.XMax), y - bb.Center.y, z - bb.Center.z), rot)

# Standoffs and spacers go on every hole axis shared by the parts they join (printed for checking).
pl_of = {name: spec[0] if len(spec) == 1 else place(*spec) for name, pn, *spec in parts}
pn_of = {name: pn for name, pn, *_ in parts}
extra = []
for side, sense in (('front', 1), ('back', -1)):
    plate = x_holes(pn_of['plate_' + side], pl_of['plate_' + side])
    # 1501-0006-0050 M4 x 5 mm standoffs: plate outer face to channel side wall, on the plate holes
    # in STANDOFF_HOLES (as built); prints the offset to the nearest channel hole as a check
    chan = x_holes(pn_of['channel'], pl_of['channel'])
    for i, (y, z) in enumerate(sorted(coaxial(plate, STANDOFF_HOLES))):
        extra.append((f'standoff5_{side}_{i}', '1501-0006-0050', axial('1501-0006-0050', y, z, sense * (GAP/2 + PLATE_T), sense)))
        d = min(((q[0] - y)**2 + (q[1] - z)**2) ** 0.5 for q in chan)
        print(f'standoff5_{side}_{i}  hole axis y={y:6.1f} z={z:6.1f}  nearest channel hole {d:.2f} mm')
    # 1502-0006-0060 6 mm spacers: plate inner face to pitch hub end face
    for i, (y, z) in enumerate(sorted(coaxial(plate, x_holes(pn_of['pitch_hub'], pl_of['pitch_hub'])))):
        extra.append((f'spacer6_{side}_{i}', '1502-0006-0060', axial('1502-0006-0060', y, z, sense * GAP/2, -sense)))
        print(f'spacer6_{side}_{i}    hole axis y={y:6.1f} z={z:6.1f}')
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
    bb = shp.BoundBox
    print(f'{name:18s} x[{bb.XMin:6.1f},{bb.XMax:6.1f}] y[{bb.YMin:6.1f},{bb.YMax:6.1f}] z[{bb.ZMin:6.1f},{bb.ZMax:6.1f}]')
doc.recompute()
doc.save()

# freecadcmd writes no GuiDocument.xml, and the GUI then opens every object hidden.
# Add a minimal one: the Part and its links visible, origin axes and planes hidden.
import zipfile, shutil
fn = doc.FileName
vps = ''.join(
    f'<ViewProvider name="{o.Name}" expanded="{1 if o.Name == part.Name else 0}"><Properties Count="1">'
    f'<Property name="Visibility" type="App::PropertyBool"><Bool value="{"true" if (o.Name == part.Name or o.TypeId == "App::Link") else "false"}"/></Property>'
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
