# Convert goBILDA STEP files to one FreeCAD document per part.
# Usage: freecad.cmd step_to_fcstd.py -- <step_dir> <out_dir> <part_number> [...]
import sys, os, glob
import FreeCAD, Part
args = sys.argv[sys.argv.index('--') + 1:]
src, out, pns = args[0], args[1], args[2:]
os.makedirs(out, exist_ok=True)
for pn in pns:
    files = glob.glob(os.path.join(src, pn + '*.STEP'))
    if len(files) != 1:
        print(f'{pn}\tERROR: {len(files)} STEP files match'); continue
    shape = Part.read(files[0])
    doc = FreeCAD.newDocument(pn.replace('-', '_'))
    obj = doc.addObject('Part::Feature', 'P' + pn.replace('-', '_'))
    obj.Label = os.path.basename(files[0])[:-5]
    obj.Shape = shape
    doc.recompute()
    path = os.path.join(out, pn + '.FCStd')
    doc.saveAs(path)
    bb = shape.BoundBox
    print(f'{pn}\tsolids={len(shape.Solids)}\tvalid={shape.isValid()}\tvol_cm3={shape.Volume/1000:.3f}'
          f'\tbbox_mm={bb.XLength:.1f}x{bb.YLength:.1f}x{bb.ZLength:.1f}')
    FreeCAD.closeDocument(doc.Name)
