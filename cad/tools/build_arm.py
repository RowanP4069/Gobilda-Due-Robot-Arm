# Build the whole arm as links to the six assemblies (base, Links 1-4, gripper), posed by joint angles.
# Frame: the base's (origin on the base rotation axis, underside of the steel plate); X front, Y left, Z up.
# Joints are nested App::Parts, each with its origin on its joint axis, so moving one carries everything beyond it.
# Pose: vertical (every joint at 0) with the gripper shut. To change it in FreeCAD, select "Pose" in the tree and
# edit its angles in the Data tab. The angles are bound by expressions; a joint's own Placement can't be edited.
# Angles are right-handed about the arm frame's axes: base and wrist rotation about +Z, shoulder, elbow and wrist
# pitch about +X. They are not servo angles, and no joint limits are applied.
# Gripper: links to its three sub-assemblies, so the fingers can move without changing gripper.FCStd.
# Run the six link scripts first. Usage: freecad.cmd build_arm.py -- <cad_dir>
import sys, os, FreeCAD, Part
from FreeCAD import Vector as V
cad = os.path.abspath(sys.argv[sys.argv.index('--') + 1])  # absolute, so links are saved relative to the assembly

# Joint origins in the parent link's frame (mm), from the link scripts
LINK1_Z = 107.0        # build_base.py LINK1_Z
CLAMP_T, GAP = 8.0, 50.0   # build_link2.py: the back clamp sits flush on the gearbox housing; Link 2's origin is mid-gap
ELBOW_Z = 96.0         # build_link2.py
WRIST_Z = 104.0        # build_link3.py
GRIPPER_Z = 111.0      # build_link4.py

def part_of(fn, name):
    o = FreeCAD.openDocument(os.path.join(cad, fn)).getObject(name)
    if o is None: raise SystemExit(f'{fn}: no object {name}')
    return o
base = part_of('base.FCStd', 'Base')
l1 = part_of('link1-base-shoulder.FCStd', 'Link1')
l2 = part_of('link2-shoulder-elbow.FCStd', 'Link2')
l3 = part_of('link3-elbow-wrist.FCStd', 'Link3')
l4 = part_of('link4-wrist.FCStd', 'Link4')
body, driven, idle = (part_of('gripper.FCStd', n) for n in ('Body', 'DrivenFinger', 'IdleFinger'))

# Shoulder axis, measured from the gearbox housing in Link 1
gb = Part.getShape(l1.Document.getObject('gearbox_body'))
bore = next(f.Surface for f in gb.Faces if isinstance(f.Surface, Part.Cylinder)
            and abs(f.Surface.Radius - 16.0) < 0.01 and abs(f.Surface.Axis.x) > 0.999)
housing = max(gb.Solids, key=lambda s: len(s.Faces))
back = min(f.CenterOfMass.x for f in housing.Faces
           if isinstance(f.Surface, Part.Plane) and abs(f.Surface.Axis.x) > 0.999 and f.Area > 100)
shoulder = V(back - CLAMP_T + GAP / 2, bore.Center.y, bore.Center.z)
print(f'shoulder axis in Link 1: X {shoulder.x:.2f}, Y {shoulder.y:.2f}, Z {shoulder.z:.2f}')

# Gripper: closing turns the fingers equally and oppositely about X, from their drawn (parallel) positions.
# Shut = the first contact between the fingers' foam and arms; the foam outline is approximate and it compresses.
def drawn(o):
    r = o.Placement.Rotation
    return o.Placement.Base, r.Angle * r.Axis.x * 180 / 3.141592653589793
(p_drv, a_drv), (p_idl, a_idl) = drawn(driven), drawn(idle)
def pad(o, prefix):
    return Part.makeCompound([Part.getShape(o.Document.getObject(prefix + n)) for n in ('arm', 'foam_front', 'foam_back')])
pads = pad(driven, 'driven_'), pad(idle, 'idle_')
def gap(close):
    s = []
    for shp, p, a in ((pads[0], p_drv, a_drv + close), (pads[1], p_idl, a_idl - close)):
        c = shp.copy(); c.Placement = FreeCAD.Placement(p, FreeCAD.Rotation(V(1, 0, 0), a))
        s.append(c)
    return s[0].distToShape(s[1])[0]
shut = 0.0
while gap(shut + 0.5) > 0.01:
    shut += 0.5
    if shut > 45: raise SystemExit('the fingers never meet')
lo, hi = shut, shut + 0.5
while hi - lo > 0.01:
    mid = (lo + hi) / 2
    lo, hi = (mid, hi) if gap(mid) > 0.01 else (lo, mid)
shut = round(lo, 2)
print(f'gripper shut: each finger closes {shut:.2f} degrees from parallel (gap {gap(0):.1f} mm drawn, {gap(shut):.2f} mm shut)')

doc = FreeCAD.newDocument('arm')
doc.saveAs(os.path.join(cad, 'arm.FCStd'))
pose = doc.addObject('App::VarSet', 'Pose')
pose.Label = 'Pose'
def angle(name, value, tip):
    pose.addProperty('App::PropertyAngle', name, 'Pose', tip)
    setattr(pose, name, value)
angle('BaseRotation', 0, 'About +Z; 0 = X square to the steel plate (not calibrated)')
angle('Shoulder', 0, 'About +X; 0 = vertical')
angle('Elbow', 0, 'About +X; 0 = in line with Link 2')
angle('WristPitch', 0, 'About +X; 0 = in line with Link 3')
angle('WristRotation', 0, 'About +Z; 0 is a modelling choice')
angle('GripperClose', shut, f'Each finger, from parallel: 0 = parallel, {shut:.2f} = first contact')

arm = doc.addObject('App::Part', 'Arm')
arm.Label = 'Arm'
def bind(o, p, axis, expr):
    o.setExpression('Placement', f'create(<<placement>>; create(<<vector>>; {p.x:.6f}; {p.y:.6f}; {p.z:.6f}); '
                                 f'create(<<rotation>>; create(<<vector>>; {axis}); {expr}))')
def joint(name, label, parent, p, axis, prop):
    j = doc.addObject('App::Part', name)
    j.Label = label
    parent.addObject(j)
    bind(j, p, axis, f'Pose.{prop}')
    j.Visibility = True
    return j
def link(parent, name, src):
    lk = doc.addObject('App::Link', name)
    lk.LinkedObject = src
    lk.Label = src.Label
    parent.addObject(lk)
    lk.Visibility = True
    return lk
X, Z = '1; 0; 0', '0; 0; 1'
arm.Visibility = True
j1 = joint('BaseJoint', 'Base rotation', arm, V(0, 0, LINK1_Z), Z, 'BaseRotation')
j2 = joint('ShoulderJoint', 'Shoulder', j1, shoulder, X, 'Shoulder')
j3 = joint('ElbowJoint', 'Elbow', j2, V(0, 0, ELBOW_Z), X, 'Elbow')
j4 = joint('WristPitchJoint', 'Wrist pitch', j3, V(0, 0, WRIST_Z), X, 'WristPitch')
j5 = joint('WristRotationJoint', 'Wrist rotation', j4, V(0, 0, GRIPPER_Z), Z, 'WristRotation')
links = [link(arm, 'base', base), link(j1, 'link1', l1), link(j2, 'link2', l2), link(j3, 'link3', l3),
         link(j4, 'link4', l4), link(j5, 'gripper_body', body),
         link(j5, 'gripper_driven', driven), link(j5, 'gripper_idle', idle)]
bind(links[6], p_drv, X, f'{a_drv:.6f} deg + Pose.GripperClose')
bind(links[7], p_idl, X, f'{a_idl:.6f} deg - Pose.GripperClose')
doc.recompute()

# Checks. World placement of each link: the joints above it, then its own.
def world(lk):
    p, o = lk.Placement, lk.getParentGeoFeatureGroup()
    while o is not None:
        p, o = o.Placement.multiply(p), o.getParentGeoFeatureGroup()
    return p
def contents(lk):
    """name -> shape in the arm frame, for every part in the linked assembly."""
    out = {}
    for o in lk.LinkedObject.Group:
        if o.TypeId in ('App::Link', 'Part::Feature'):
            s = Part.getShape(o)
            s.Placement = world(lk).multiply(s.Placement)
            out[o.Name] = s
    return out

# 1) the expressions move the arm: elbow at 90 about +X puts the wrist pitch axis WRIST_Z to the right (-Y) of the elbow
pose.Elbow = 90
doc.recompute()
e, w = world(links[3]).Base, world(links[4]).Base
ok = (w - e - V(0, -WRIST_Z, 0)).Length < 1e-6
print('pose check, elbow at 90:', 'ok' if ok else f'WRONG: {w - e}')
pose.Elbow = 0
doc.recompute()

# 2) shafts line up with their bearings or bores in the next link
placed = [(lk.Name, contents(lk)) for lk in links]
where = dict(placed)
def miss(shaft, other):
    """Distance from the shaft's axis to the nearest parallel cylinder axis (radius over 2.5) in the other part."""
    s = max((f for f in shaft.Faces if isinstance(f.Surface, Part.Cylinder)), key=lambda f: f.Area).Surface
    return min((f.Surface.Center - s.Center).cross(s.Axis).Length for f in other.Faces
               if isinstance(f.Surface, Part.Cylinder) and f.Surface.Radius > 2.5 and abs(f.Surface.Axis.dot(s.Axis)) > 0.9999)
for a, pa, b, pb in (('base', 'servo_shaft', 'link1', 'block_lower'), ('link2', 'tube', 'link1', 'gearbox_body'),
                     ('link3', 'elbow_shaft', 'link2', 'bearing_front'), ('link4', 'pitch_shaft', 'link3', 'bearing_front'),
                     ('gripper_body', 'wrist_shaft', 'link4', 'pillow_upper')):
    print(f'{a}.{pa} to {b}.{pb}: axes {miss(where[a][pa], where[b][pb]):.3f} mm apart')

# 3) overlaps between different links (those inside a link are checked by its own script where it does so)
for i, (la, pa) in enumerate(placed):
    for lb, pb in placed[i + 1:]:
        for na, sa in pa.items():
            for nb, sb in pb.items():
                if sa.BoundBox.intersect(sb.BoundBox):
                    v = sum(p.common(q).Volume for p in sa.Solids for q in sb.Solids if p.BoundBox.intersect(q.BoundBox))
                    if v > 0.5: print(f'OVERLAP {la}.{na} / {lb}.{nb}: {v:.1f} mm3')
bb = FreeCAD.BoundBox()
for _, parts in placed:
    for s in parts.values(): bb.add(s.BoundBox)
print(f'arm: x[{bb.XMin:.1f},{bb.XMax:.1f}] y[{bb.YMin:.1f},{bb.YMax:.1f}] z[{bb.ZMin:.1f},{bb.ZMax:.1f}]')
doc.save()

# freecadcmd writes no GuiDocument.xml, and the GUI then opens every object hidden.
# Add a minimal one: the joints and links visible, origin axes and planes hidden.
import zipfile, shutil
fn = doc.FileName
shown = lambda o: o.TypeId in ('App::Part', 'App::Link')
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
