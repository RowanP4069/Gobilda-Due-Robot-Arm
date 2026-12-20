# Save PNG views of the active FreeCAD document, in the arm frame, to cad/renders/<document name>/.
# Run inside the FreeCAD GUI (it needs the 3D view): open the assembly, then
#   Macro > Macros... > select this file > Execute,  or in the Python console:
#   exec(open('cad/tools/render_views.py').read())   (path relative to FreeCAD's working directory)
# Frame (REP 103): X front, Y left, Z up. Views: front = looking from +X, left = from +Y,
# top = from +Z with X right, iso = from front-left-above.
import os, math
import FreeCAD, FreeCADGui
from FreeCAD import Vector as V

SIZE = 1200
VIEWS = {  # name: (elevation, azimuth) in degrees; azimuth 0 = from +X
    'front': (0, 0),
    'left':  (0, 90),
    'top':   (90, -90),
    'iso':   (25, 35),
}

def orientation(elev, azim):
    e, a = math.radians(elev), math.radians(azim)
    d = V(math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))  # towards the viewer
    r = V(-math.sin(a), math.cos(a), 0)                                        # screen right
    u = d.cross(r)                                                             # screen up
    m = FreeCAD.Matrix(r.x, u.x, d.x, 0,
                       r.y, u.y, d.y, 0,
                       r.z, u.z, d.z, 0,
                       0, 0, 0, 1)   # camera x, y, z axes = right, up, towards viewer
    return FreeCAD.Rotation(m)

doc = FreeCAD.ActiveDocument
gdoc = FreeCADGui.ActiveDocument
if doc is None or gdoc is None:
    raise SystemExit('open the assembly first')
cad_dir = os.path.dirname(os.path.abspath(doc.FileName))   # assemblies live in cad/
out = os.path.join(cad_dir, 'renders', os.path.splitext(os.path.basename(doc.FileName))[0])
os.makedirs(out, exist_ok=True)
view = gdoc.ActiveView
view.setCameraType('Orthographic')
try:
    view.setAxisCross(True)   # RGB axis cross at the document origin (= link origin)
except Exception:
    pass
FreeCADGui.Selection.clearSelection()
# With navigation animation on, setCameraOrientation returns before the camera has turned and the
# images catch it part-way; switch it off for the run and restore the user's setting afterwards.
prefs = FreeCAD.ParamGet('User parameter:BaseApp/Preferences/View')
animate = prefs.GetBool('UseNavigationAnimations', True)
prefs.SetBool('UseNavigationAnimations', False)
try:
    for name, (elev, azim) in VIEWS.items():
        view.setCameraOrientation(orientation(elev, azim))
        view.fitAll()
        FreeCADGui.updateGui()
        path = os.path.join(out, name + '.png')
        view.saveImage(path, SIZE, SIZE, 'White')
        FreeCAD.Console.PrintMessage(path + '\n')
finally:
    prefs.SetBool('UseNavigationAnimations', animate)
