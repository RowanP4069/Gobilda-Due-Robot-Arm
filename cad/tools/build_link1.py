# Build Link 1 (base rotation to shoulder) as links to converted goBILDA part documents.
# Frame: origin on the base rotation axis, at the underside of the channel; X front, Y left, Z up.
# Shoulder axis (parallel to X) at Z = SHOULDER_Z. Link 2's origin is X = shoulder offset on that axis (printed).
# Boundaries (DECISIONS.md): Link 1 has the shoulder gearbox housing with its bearings, servo and pinion, and the
# base servo's body. The base servo's output is fixed to the baseplate, so its shaft (1911) and hub (1301) are in
# the base, with the thrust bearing. The shoulder gear, spacer, clamps and tube are in Link 2.
# Not modelled: screws and nuts, the two nylon screws in the right wall, the cable grommet in the left wall.
# Usage: freecad.cmd build_link1.py -- <cad_dir>
import sys, os, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
mods = os.path.join(cad, 'vendor', 'modified')            # local modified copies of goBILDA parts

# Dimensions (mm): goBILDA geometry unless marked measured
WEB_T = 2.5            # 1111 thickness (STEP)
FRAME_Z = 16.0         # 1802 side holes in the channel holes 8 mm below the lowest large hole, X +-16 (photo)
HOUSING_HOLE_Z = 88.0  # 3206 housing's upper screws, 16 mm above the top large hole; lower pair at 56 (photo)
CHAMFER = 5.0          # 45 deg trim on the four top corners (photo; size as the 1123 plates)
CLAMP_T, GAP = 8.0, 50.0       # Link 2: 1302 thickness, plate gap (build_link2.py)
THRUST_T = 5.0         # 1613-0521-0012 (STEP), between the lower pillow block and the baseplate
SERVO_EAR = -8.5       # 2000 servo local z of the ear face towards the spline (STEP)
SERVO_SPLINE_X = -9.85 # 2000 servo local x of the spline (STEP)
FRAME_AXIS = (-10.0, 3.0, 0.0)          # 1802 local: midway between its side holes (x -26, 6), mid thickness (STEP)
BLOCK_FACE, BLOCK_END = 18.67, 24.67    # 1603 local y of mounting face and boss end (STEP)
BLOCK_AXIS = (-41.0, 6.91)              # 1603 local x, z of the bore (STEP)
CHANNEL_C = (-45.5, 96.0, -21.5)        # 1111 local: centre of the web's outer face (STEP)
GB_BODY = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 19, 20)  # 3206 STEP solids: servo and its screws, output bearings (8, 9), pinion

def place(cols, local, world):
    m = FreeCAD.Matrix(cols[0][0], cols[1][0], cols[2][0], 0,
                       cols[0][1], cols[1][1], cols[2][1], 0,
                       cols[0][2], cols[1][2], cols[2][2], 0, 0, 0, 0, 1)
    r = FreeCAD.Placement(m).Rotation
    return FreeCAD.Placement(V(*world) - r.multVec(V(*local)), r)

# Columns: world directions of local x, y, z
RCHAN = ((0,1,0),(0,0,-1),(-1,0,0))   # 1111: web (y = 96) down, walls left and right
RFRAME = ((-1,0,0),(0,0,1),(0,1,0))   # 1802: square end (four tapped holes) to the front (photo)
RSERVO = ((-1,0,0),(0,1,0),(0,0,-1))  # base servo: spline down, long end to the back
RB_UP = ((1,0,0),(0,0,1),(0,-1,0))    # 1603 above the web, boss up
RB_DN = ((1,0,0),(0,0,-1),(0,1,0))    # 1603 below the web, boss down
RGB = ((0,0,-1),(1,0,0),(0,-1,0))     # 3206 STEP: output axis y -> X (gear side front), pinion side x -> -Z (as Link 2)

# Modified parts, saved in cad/vendor/modified/:
os.makedirs(mods, exist_ok=True)
def save_mod(name, label, shape):
    mdoc = FreeCAD.newDocument(name.replace('-', '_'))
    o = mdoc.addObject('Part::Feature', 'P' + name.replace('-', '_'))
    o.Label = label
    o.Shape = shape
    mdoc.recompute()
    mdoc.saveAs(os.path.join(mods, name + '.FCStd'))

# 1) 1111 with the four top corners (local y = 0 end) trimmed at 45 degrees.
TRIM = '1111-0004-0001-trim'
sh = FreeCAD.openDocument(os.path.join(vend, '1111-0004-0001.FCStd')).Objects[0].Shape
bb = sh.BoundBox
for zc, s in ((bb.ZMax, -1), (bb.ZMin, 1)):
    x0 = bb.XMin - 1
    tri = Part.Face(Part.makePolygon([V(x0, -1, zc + s * (CHAMFER + 1)), V(x0, CHAMFER + 1, zc - s),
                                      V(x0, -1, zc - s), V(x0, -1, zc + s * (CHAMFER + 1))]))
    sh = sh.cut(tri.extrude(V(bb.XLength + 2, 0, 0)))
save_mod(TRIM, '1111-0004-0001 Angle Pattern Bracket (4-1), top corners trimmed 5 mm x 45 deg', sh)

# 2) Parent-side pieces of the 3206 gearbox. The housing (1803-0043-0002) is a closed shell in the STEP: make it a solid.
BODY = '3206-0002-0009-body'
gb = FreeCAD.openDocument(os.path.join(vend, '3206-0002-0009.FCStd')).Objects[0].Shape
housing = Part.makeSolid(max(gb.Shells, key=lambda s: len(s.Faces)))
print(f'3206 housing: valid {housing.isValid()}, {housing.Volume / 1000:.2f} cm3 (expect 28.84); '
      f'back bearing {gb.Solids[8].Volume / 1000:.2f} (expect 1.90), servo {gb.Solids[0].Volume / 1000:.2f} (expect 82.66)')
save_mod(BODY, '3206-0002-0009 housing with bearings, servo (HS-788HB model) and pinion, from the gearbox STEP',
         Part.makeCompound([housing] + [gb.Solids[i] for i in GB_BODY]))
side = sorted({(round(f.Surface.Center.x, 2), round(f.Surface.Center.y, 2)) for f in housing.Faces
               if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.65) < 0.01 and abs(f.Surface.Axis.z) > 0.999
               and f.Surface.Center.x > 50})                       # tapped side holes at the servo end
hole_x = min(p[0] for p in side)                                    # upper pair, nearest the output axis
hole_y = (min(p[1] for p in side) + max(p[1] for p in side)) / 2   # middle row, on the channel centreline
bore = next(f.Surface for f in gb.Solids[8].Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 16.0) < 0.01)
AX, AZ = bore.Center.x, bore.Center.z                               # output axis in STEP coords (along STEP y)
u_back = min(f.CenterOfMass.y for f in housing.Faces
             if isinstance(f.Surface, Part.Plane) and abs(f.Surface.Axis.y) > 0.999 and f.Area > 100)
SHOULDER_Z = HOUSING_HOLE_Z + (hole_x - AX)
SHOULDER_X = (u_back - hole_y) - CLAMP_T + GAP / 2  # back clamp flush on the housing's back face (photo); Link 2 origin mid-gap
print(f'housing side holes (STEP x, y): {side}')
print(f'shoulder: Link 2 origin at X {SHOULDER_X:.2f}, Z {SHOULDER_Z:.2f} (measured X ~6.5)')
z_plate = -(BLOCK_END - BLOCK_FACE) - THRUST_T
print(f'baseplate top at Z {z_plate:.2f}; shoulder axis {SHOULDER_Z - z_plate:.2f} above it (ruler photo ~164.6; recheck)')

parts = [
 ('channel',      TRIM, RCHAN, CHANNEL_C, (0, 0, 0)),
 ('gearbox_body', BODY, RGB, (hole_x, hole_y, AZ), (0, 0, HOUSING_HOLE_Z)),
 ('servo_frame',  '1802-0043-0001', RFRAME, FRAME_AXIS, (0, 0, FRAME_Z)),
 ('servo',        '2000-0025-0002', RSERVO, (SERVO_SPLINE_X, 0, SERVO_EAR), (0, 0, FRAME_Z + 3.0)),   # ears on top of the frame
 ('block_upper',  '1603-0032-0010', RB_UP, (BLOCK_AXIS[0], BLOCK_FACE, BLOCK_AXIS[1]), (0, 0, WEB_T)),
 ('block_lower',  '1603-0032-0010', RB_DN, (BLOCK_AXIS[0], BLOCK_FACE, BLOCK_AXIS[1]), (0, 0, 0)),
]
doc = FreeCAD.newDocument('link1_base_shoulder')
doc.saveAs(os.path.join(cad, 'link1-base-shoulder.FCStd'))
part = doc.addObject('App::Part', 'Link1')
part.Label = 'Link 1 (base rotation to shoulder)'
part.Visibility = True  # freecadcmd has no GUI; set explicitly so the model shows when opened
srcs, placed = {}, {}
for name, pn, *spec in parts:
    if pn not in srcs:
        d = mods if os.path.exists(os.path.join(mods, pn + '.FCStd')) else vend
        srcs[pn] = FreeCAD.openDocument(os.path.join(d, pn + '.FCStd'))
    src = srcs[pn].Objects[0]
    lk = doc.addObject('App::Link', name)
    lk.LinkedObject = src
    lk.Placement = place(*spec)
    part.addObject(lk)
    lk.Visibility = True
    if not src.Placement.isIdentity():   # links ignore the source placement; positions assume identity
        print(f'WARNING {pn} source placement is not identity: {src.Placement}')
    shp = src.Shape.copy(); shp.Placement = lk.Placement
    placed[name] = shp
    b = shp.BoundBox
    print(f'{name:14s} x[{b.XMin:6.1f},{b.XMax:6.1f}] y[{b.YMin:6.1f},{b.YMax:6.1f}] z[{b.ZMin:6.1f},{b.ZMax:6.1f}]')

def hole_axes(shape, k, rmin, rmax):
    """Hole centres (the two coordinates other than k) of cylinders along world axis k (0 X, 1 Y, 2 Z)."""
    keep = [i for i in range(3) if i != k]
    return [tuple(f.Surface.Center[i] for i in keep) for f in shape.Faces
            if isinstance(f.Surface, Part.Cylinder) and rmin <= f.Surface.Radius <= rmax and abs(f.Surface.Axis[k]) > 0.999]
def nearest(p, holes):
    return min(((q[0] - p[0])**2 + (q[1] - p[1])**2) ** 0.5 for q in holes)
walls, web = hole_axes(placed['channel'], 1, 1.9, 2.1), hole_axes(placed['channel'], 2, 1.9, 2.1)
gbh, frh = hole_axes(placed['gearbox_body'], 1, 1.6, 2.1), hole_axes(placed['servo_frame'], 1, 1.6, 2.1)
print('screw holes, channel / part miss (mm):')
for z in (HOUSING_HOLE_Z, HOUSING_HOLE_Z - 32):
    for x in (-8, 8):
        print(f'  gearbox x={x:3} z={z:4}: {nearest((x, z), walls):.2f} / {nearest((x, z), gbh):.2f}')
for x in (-16, 16):
    print(f'  servo frame x={x:3} z={FRAME_Z}: {nearest((x, FRAME_Z), walls):.2f} / {nearest((x, FRAME_Z), frh):.2f}')
for n in ('block_upper', 'block_lower'):
    h = hole_axes(placed[n], 2, 1.9, 2.1)
    print(f'  {n}:', [f'{nearest((x, y), web):.2f} / {nearest((x, y), h):.2f}' for x in (-16, 16) for y in (-16, 16)])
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
