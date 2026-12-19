# Report solids, volume, bounding box and principal axes of converted part documents.
# Usage: freecad.cmd report_parts.py -- <fcstd_dir>
import sys, os, glob, FreeCAD
d = sys.argv[sys.argv.index('--') + 1]
for f in sorted(glob.glob(os.path.join(d, '*.FCStd'))):
    doc = FreeCAD.openDocument(f)
    s = doc.Objects[0].Shape
    bb = s.BoundBox
    print(f'{os.path.basename(f)[:-6]}\tsolids={len(s.Solids)}\tvol_cm3={s.Volume/1000:.3f}\tbbox={bb.XLength:.1f}x{bb.YLength:.1f}x{bb.ZLength:.1f}\tcentre=({bb.Center.x:.1f},{bb.Center.y:.1f},{bb.Center.z:.1f})')
    FreeCAD.closeDocument(doc.Name)
