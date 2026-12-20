# Render a link's part meshes (STL, already placed in the link frame) to PNG views.
# Input: the STLs that build_linkN.py writes to cad/vendor/render/.
# Usage: python3 render_link.py <stl_dir> <out_dir> <title> [size_px]
# Needs numpy and matplotlib only (no FreeCAD, no GPU). Orthographic projection.
# Frame (REP 103): X front, Y left, Z up. Axis triad at the link origin: X red, Y green, Z blue.
import sys, os, glob, struct
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

VIEWS = {  # name: (elevation, azimuth) in degrees; azimuth 0 looks from +X (front)
    'front': (0, 0),
    'left':  (0, 90),
    'top':   (90, -90),
    'iso':   (25, 35),
}
PALETTE = ['#8a96a3', '#c9a227', '#4f7cac', '#b5651d', '#6b8f71', '#9b6fa8', '#5f6b75', '#c45b5b']

def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:  # binary
        rec = np.frombuffer(data[84:], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        return rec['v'].astype(float)
    v = [list(map(float, l.split()[1:4])) for l in data.decode(errors='ignore').splitlines()
         if l.strip().startswith('vertex')]
    return np.array(v, dtype=float).reshape(-1, 3, 3)

def shade(tris, colour, elev, azim):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    e, a = np.radians(elev), np.radians(azim)
    view = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    key = view + np.array([0.3, 0.3, 0.6]); key /= np.linalg.norm(key)
    lam = 0.35 + 0.65 * np.abs(n @ key)  # two-sided: STL winding is not always consistent
    rgb = np.array(matplotlib.colors.to_rgb(colour))
    return np.clip(lam[:, None] * rgb, 0, 1)

def main():
    stl_dir, out_dir, title = sys.argv[1:4]
    size = int(sys.argv[4]) if len(sys.argv) > 4 else 1200
    files = sorted(glob.glob(os.path.join(stl_dir, '*.stl')))
    if not files:
        sys.exit(f'no STL files in {stl_dir}')
    parts = [(os.path.basename(f)[:-4], read_stl(f)) for f in files]
    allv = np.concatenate([t.reshape(-1, 3) for _, t in parts] + [np.zeros((1, 3))])
    lo, hi = allv.min(0), allv.max(0)
    centre, half = (lo + hi) / 2, (hi - lo).max() / 2 * 1.08
    tri_len = max(10.0, round(half * 0.35 / 5) * 5)
    os.makedirs(out_dir, exist_ok=True)
    for vname, (elev, azim) in VIEWS.items():
        fig = plt.figure(figsize=(size / 100, size / 100), dpi=100)
        ax = fig.add_subplot(projection='3d', proj_type='ortho')
        for i, (name, tris) in enumerate(parts):
            pc = Poly3DCollection(tris, facecolors=shade(tris, PALETTE[i % len(PALETTE)], elev, azim),
                                  edgecolors='none', linewidths=0)
            ax.add_collection3d(pc)
        for vec, c in ((np.eye(3)[0], 'red'), (np.eye(3)[1], 'green'), (np.eye(3)[2], 'blue')):
            p = vec * tri_len
            ax.plot([0, p[0]], [0, p[1]], [0, p[2]], color=c, lw=2.5, zorder=10)
        for k in range(3):
            getattr(ax, 'set_' + 'xyz'[k] + 'lim')(centre[k] - half, centre[k] + half)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=elev, azim=azim)
        ax.set_axis_off()
        fig.subplots_adjust(0, 0, 1, 1)
        fig.text(0.02, 0.97, f'{title} — {vname}', fontsize=14, va='top')
        fig.text(0.02, 0.02, f'axes at link origin: X red, Y green, Z blue ({tri_len:.0f} mm)', fontsize=10)
        out = os.path.join(out_dir, f'{vname}.png')
        fig.savefig(out, dpi=100)
        plt.close(fig)
        print(out)

if __name__ == '__main__':
    main()
