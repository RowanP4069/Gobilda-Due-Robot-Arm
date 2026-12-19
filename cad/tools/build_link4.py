# Build Link 4 (wrist rotation) as links to converted goBILDA part documents.
# Frame: origin on the wrist pitch axis; X front (along pitch axis), Y left, Z up.
# Usage: freecad.cmd build_link4.py -- <cad_dir>
import sys, os, FreeCAD, Mesh, MeshPart
from FreeCAD import Vector as V
cad = sys.argv[sys.argv.index('--') + 1]
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
rdir = os.path.join(cad, 'vendor', 'render'); os.makedirs(rdir, exist_ok=True)

# Measured / derived values (mm)
GAP = 27.8          # inside faces of side plates (measured)
PLATE_T = 2.4       # 1108 thickness from STEP
CH_TOP = 95.5       # pitch axis to channel top surface (measured)
CH_ROW2 = CH_TOP - 16.0  # second row of channel wall holes, 16 mm below top surface (goBILDA grid)
FRAME_TOP = CH_ROW2 + 3.3  # servo frame bolted through row 2; its side holes are mid-thickness (6.7 mm)
SERVO_EAR_TOP = -8.7   # servo local z of mounting-ear top face (STEP; ears sit under the frame)
CLAMP_HUB_TOP = CH_TOP + 16.5  # clamping hub top face (measured from channel top)
SHAFT_TOP = CH_TOP + 28.0      # 1911 servo shaft top end (measured from channel top)
PROTRUDE_LEFT = 16  # servo frame past channel left side (measured, about)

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
 ('pillow_block','1603-0032-0010', ((1,0,0),(0,0,1),(0,-1,0)), (-41,18.7,6.9), (0,0,CH_TOP)),
 ('servo_shaft', '1911-0025-1036', ((1,0,0),(0,0,-1),(0,1,0)), (0,-1.5,0), (0,0,SHAFT_TOP)),  # spline end down on servo
 ('clamp_hub',   '1301-0016-0010', ((1,0,0),(0,0,1),(0,-1,0)), (-28,-4.44,24), (0,0,CLAMP_HUB_TOP)),  # local point is the 10 mm bore axis
 ('pitch_hub',   '1312-0016-1006', ((0,0,-1),(0,1,0),(1,0,0)), (-23.5,-17.2,24.6), (0,0,0)),
 ('bearing_front','1611-0514-0006', RZm90, (0,4.4,0), (GAP/2+PLATE_T,0,0)),
 ('bearing_back', '1611-0514-0006', RZp90, (0,4.4,0), (-(GAP/2+PLATE_T),0,0)),
]
doc = FreeCAD.newDocument('link4_wrist')
doc.saveAs(os.path.join(cad, 'link4-wrist.FCStd'))
part = doc.addObject('App::Part', 'Link4')
part.Label = 'Link 4 (wrist rotation)'
part.Visibility = True  # freecadcmd has no GUI; set explicitly so the model shows when opened
srcs = {}
for name, pn, cols, loc, wld in parts:
    if pn not in srcs:
        srcs[pn] = FreeCAD.openDocument(os.path.join(vend, pn + '.FCStd'))
    src = srcs[pn].Objects[0]
    lk = doc.addObject('App::Link', name)
    lk.LinkedObject = src
    lk.Placement = place(cols, loc, wld)
    part.addObject(lk)
    lk.Visibility = True
    shp = src.Shape.copy(); shp.Placement = lk.Placement
    msh = MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.3, AngularDeflection=0.5)
    msh.write(os.path.join(rdir, name + '.stl'))
    bb = shp.BoundBox
    print(f'{name:14s} x[{bb.XMin:6.1f},{bb.XMax:6.1f}] y[{bb.YMin:6.1f},{bb.YMax:6.1f}] z[{bb.ZMin:6.1f},{bb.ZMax:6.1f}]')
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
