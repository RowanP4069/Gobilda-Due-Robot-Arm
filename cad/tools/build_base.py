# Build the base (fixed link) as links to converted goBILDA part documents, plus the steel plate and brass standoffs.
# Frame: origin on the base rotation axis, at the underside of the steel plate; X front, Y left, Z up.
# Link 1's origin (channel underside) is on the same axis at Z = LINK1_Z (printed).
# Boundaries (DECISIONS.md): the base servo's output is fixed to the baseplate, so its shaft (1911) and hub (1301)
# are here, with the thrust bearing. The servo body and both pillow blocks are in Link 1.
# Not modelled: screws, controller and electronics, base encoder parts, cables.
# Usage: freecad.cmd build_base.py -- <cad_dir>
import sys, os, math, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly
vend = os.path.join(cad, 'vendor', 'gobilda-fcstd')
mods = os.path.join(cad, 'vendor', 'modified')            # local modified copies of goBILDA parts

# Dimensions (mm): goBILDA geometry (STEP) unless marked
STEEL_L, STEEL_T = 150.0, 20.0   # steel plate, square (measured, roughly; photo fit: 148-153 a side, centred within 0.5)
STANDOFF_L = 70.0      # brass hex standoffs, female-female (measured)
STANDOFF_AF = 5.9      # across flats (measured)
STANDOFF_BORE = 3.3    # M4 tapping size, drawn as a plain through hole: ASSUMED
STANDOFF_HOLES = [p for s in (1, -1) for d in (8, -8) for p in ((56 * s, d), (d, 56 * s))]
                       # baseplate (x, z): outer two holes of each corner cluster (photos; steel plate underside shows all 8)
STEEL_CB_D = 8.0       # counterbores in the steel's underside (photo fit)
STEEL_CB_H, STEEL_HOLE_D = 5.0, 4.3   # counterbore depth and M4 clearance: ASSUMED
PLATE_TURN = 45.0      # baseplate hole grid to the steel plate's edges (photos). Front square to the steel plate is a
                       # modelling choice: base zero is not calibrated yet
PLATE_T = 6.0          # 1140 thickness; counterbores (local y = 6 face) up
THRUST_T = 5.0         # 1613-0521-0012
BLOCK_BOSS = 6.0       # Link 1's lower pillow block, channel underside to boss end (build_link1.py)
HUB_TURN = -45.0       # hub's 16 mm square holes on the baseplate's on-axis holes; clamp slot to -Y (photo)
HUB_T = 8.0            # 1301 flange thickness, below the baseplate
SHAFT_RECESS = 0.4     # shortened 1911's lower end above the hub's lower face (photo fit, +-0.5)
SPLINE_ABOVE = 7.8     # 1911 spline end above Link 1's origin, seated on the base servo: servo ears as build_link1.py,
                       # engagement as build_link4.py

PLATE_Z = STEEL_T + STANDOFF_L                          # baseplate underside
PLATE_TOP = PLATE_Z + PLATE_T
LINK1_Z = PLATE_TOP + THRUST_T + BLOCK_BOSS
SHAFT_L = LINK1_Z + SPLINE_ABOVE - (PLATE_Z - HUB_T + SHAFT_RECESS)   # as shortened; 36 mm new
print(f'servo shaft shortened to {SHAFT_L:.1f} mm')
print(f'baseplate top Z {PLATE_TOP:.1f}; Link 1 origin Z {LINK1_Z:.1f}')

# Modified part, saved in cad/vendor/modified/: 1911 servo shaft cut down at the end away from the spline.
SHORT = '1911-0025-1036-short'
os.makedirs(mods, exist_ok=True)
sh = FreeCAD.openDocument(os.path.join(vend, '1911-0025-1036.FCStd')).Objects[0].Shape
SPLINE_Y = sh.BoundBox.YMax                                                 # spline end, local y
sh = sh.cut(Part.makeBox(20, 20, 20, V(-10, SPLINE_Y - SHAFT_L - 20, -10)))
mdoc = FreeCAD.newDocument(SHORT.replace('-', '_'))
o = mdoc.addObject('Part::Feature', 'P' + SHORT.replace('-', '_'))
o.Label = f'1911-0025-1036 Servo Shaft, shortened to about {SHAFT_L:.0f} mm'
o.Shape = sh
mdoc.recompute()
mdoc.saveAs(os.path.join(mods, SHORT + '.FCStd'))

def rz(deg): return FreeCAD.Rotation(V(0, 0, 1), deg)
UP = FreeCAD.Rotation(V(1, 0, 0), 90)      # local y -> world Z
DOWN = FreeCAD.Rotation(V(1, 0, 0), -90)   # local y -> world -Z
def at(rot, local, world): return FreeCAD.Placement(V(*world) - rot.multVec(V(*local)), rot)

plate_pl = at(rz(PLATE_TURN) * UP, (0, 0, 0), (0, 0, PLATE_Z))
parts = [
 ('baseplate',      '1140-0006-0144', plate_pl),
 ('hub',            '1301-0016-0010', at(rz(PLATE_TURN + HUB_TURN) * DOWN, (-28, -12.76, 24), (0, 0, PLATE_Z))),  # flange on the underside, boss up in the 14 mm bore
 ('servo_shaft',    SHORT, at(UP, (0, SPLINE_Y, 0), (0, 0, LINK1_Z + SPLINE_ABOVE))),   # spline end up, on the servo
 ('thrust_bearing', '1613-0521-0012', at(UP, (4.54, 9.44, -9.235), (0, 0, PLATE_TOP))),
]
doc = FreeCAD.newDocument('base')
doc.saveAs(os.path.join(cad, 'base.FCStd'))
part = doc.addObject('App::Part', 'Base')
part.Label = 'Base (fixed)'
part.Visibility = True  # freecadcmd has no GUI; set explicitly so the model shows when opened
placed = {}
def report(name, shp):
    placed[name] = shp
    b = shp.BoundBox
    print(f'{name:14s} x[{b.XMin:6.1f},{b.XMax:6.1f}] y[{b.YMin:6.1f},{b.YMax:6.1f}] z[{b.ZMin:6.1f},{b.ZMax:6.1f}]')
srcs = {}
for name, pn, pl in parts:
    srcs[pn] = FreeCAD.openDocument(os.path.join(mods if pn == SHORT else vend, pn + '.FCStd'))
    src = srcs[pn].Objects[0]
    lk = doc.addObject('App::Link', name)
    lk.LinkedObject = src
    lk.Placement = pl
    part.addObject(lk)
    lk.Visibility = True
    if not src.Placement.isIdentity():   # links ignore the source placement; positions assume identity
        print(f'WARNING {pn} source placement is not identity: {src.Placement}')
    shp = src.Shape.copy(); shp.Placement = lk.Placement
    report(name, shp)

# Non-goBILDA parts: geometry kept in this document
def own(name, label, shape):
    o = doc.addObject('Part::Feature', name)
    o.Label = label
    o.Shape = shape
    part.addObject(o)
    o.Visibility = True
    report(name, o.Shape)
steel = Part.makeBox(STEEL_L, STEEL_L, STEEL_T, V(-STEEL_L / 2, -STEEL_L / 2, 0))
for hx, hz in STANDOFF_HOLES:
    c = plate_pl.multVec(V(hx, 0, hz)); c.z = 0
    steel = steel.cut(Part.makeCylinder(STEEL_HOLE_D / 2, STEEL_T, c)).cut(Part.makeCylinder(STEEL_CB_D / 2, STEEL_CB_H, c))
own('steel_plate', f'Steel plate {STEEL_L:.0f} x {STEEL_L:.0f} x {STEEL_T:.0f}', steel)
print(f'steel plate {placed["steel_plate"].Volume * 7.85e-6:.2f} kg at 7850 kg/m3 (write-up: about 3.5)')
r = STANDOFF_AF / math.sqrt(3)
for i, (hx, hz) in enumerate(STANDOFF_HOLES):
    c = plate_pl.multVec(V(hx, 0, hz)); c.z = STEEL_T
    hexa = Part.Face(Part.makePolygon([c + V(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k)), 0) for k in range(7)]))
    own(f'standoff70_{i}', f'Brass hex standoff M4 x {STANDOFF_L:.0f} F-F',
        hexa.extrude(V(0, 0, STANDOFF_L)).cut(Part.makeCylinder(STANDOFF_BORE / 2, STANDOFF_L, c)))

# Checks: hub and standoffs on baseplate holes; no overlaps
def z_holes(shape, rmin, rmax):
    return [(f.Surface.Center.x, f.Surface.Center.y) for f in shape.Faces
            if isinstance(f.Surface, Part.Cylinder) and rmin <= f.Surface.Radius <= rmax and abs(f.Surface.Axis.z) > 0.999]
def nearest(p, holes): return min(math.hypot(q[0] - p[0], q[1] - p[1]) for q in holes)
ph, hh = z_holes(placed['baseplate'], 1.95, 2.05), z_holes(placed['hub'], 1.6, 1.7)
hub4 = {(round(x, 1), round(y, 1)) for x, y in hh if abs(math.hypot(x, y) - 11.31) < 0.1}
print('hub screw holes to nearest baseplate hole (mm):', [round(nearest(p, ph), 2) for p in sorted(hub4)])
print('standoffs to nearest baseplate hole (mm):',
      [round(nearest((s.BoundBox.Center.x, s.BoundBox.Center.y), ph), 2) for n, s in placed.items() if n.startswith('standoff')])
names = list(placed)
for i, a in enumerate(names):
    for b in names[i + 1:]:
        if placed[a].BoundBox.intersect(placed[b].BoundBox):
            v = placed[a].common(placed[b]).Volume
            if v > 0.5: print(f'OVERLAP {a} / {b}: {v:.1f} mm3')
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
