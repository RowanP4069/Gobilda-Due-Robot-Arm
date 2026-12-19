# List cylindrical faces (radius, axis direction, axis point, length) per part, grouped.
# Usage: freecad.cmd bores.py -- <fcstd_dir> <part_number> [...]
import sys, os, FreeCAD
a = sys.argv[sys.argv.index('--') + 1:]
d, pns = a[0], a[1:]
for pn in pns:
    doc = FreeCAD.openDocument(os.path.join(d, pn + '.FCStd'))
    s = doc.Objects[0].Shape
    bb = s.BoundBox
    print(f'== {pn} bbox x[{bb.XMin:.1f},{bb.XMax:.1f}] y[{bb.YMin:.1f},{bb.YMax:.1f}] z[{bb.ZMin:.1f},{bb.ZMax:.1f}]')
    seen = {}
    for f in s.Faces:
        srf = f.Surface
        if srf.__class__.__name__ != 'Cylinder': continue
        r = round(srf.Radius, 2)
        ax = tuple(round(abs(c), 2) for c in srf.Axis)
        c = f.BoundBox.Center
        key = (r, ax)
        seen.setdefault(key, []).append((round(c.x, 1), round(c.y, 1), round(c.z, 1)))
    for (r, ax), pts in sorted(seen.items(), key=lambda kv: -kv[0][0]):
        if r < 1.4: continue
        pts = sorted(set(pts))
        print(f'  r={r:<6} axis={ax} n={len(pts)} pts={pts[:8]}{" ..." if len(pts) > 8 else ""}')
    FreeCAD.closeDocument(doc.Name)
