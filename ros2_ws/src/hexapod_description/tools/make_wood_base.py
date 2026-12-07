#!/usr/bin/env python3
"""
make_wood_base.py - the real robot uses a WOODEN lower plate instead of the
3D-printed (PLA) one in the CAD. This splits the CAD frame mesh:

    meshes/base_frame.stl        (from stl_to_urdf.py, unchanged)
      -> meshes/base_frame_upper.stl   frame without the PLA lower plate
      -> meshes/wood_base.stl          the wooden plate: a flat plate whose outline joins the
                                       two outer corners of every leg tab (the convex hull of
                                       the PLA plate), no separate tabs, as thick as the wood

Run it after stl_to_urdf.py (and again whenever the wood thickness changes):

    python3 tools/make_wood_base.py                 # 8 mm wood
    python3 tools/make_wood_base.py --thickness 10  # mm
    python3 tools/make_wood_base.py --scale 0.9     # smaller outline (1.0 = through the tab corners)

The top of the wood stays where the top of the PLA plate was, so the legs and
everything above keep their positions; the extra thickness goes downward.
"""

import argparse
import os
import struct

import numpy as np

PLATE_BOTTOM = -0.0237   # m, PLA lower plate in base_link (CAD)
PLATE_TOP = -0.0207


def load(path):
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(np.float64)


def save(path, tris, name):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
    out = np.zeros(len(tris), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    out['n'] = n
    out['v'] = tris.reshape(-1, 9)
    with open(path, 'wb') as fh:
        fh.write(name.encode()[:80].ljust(80, b' '))
        fh.write(struct.pack('<I', len(tris)))
        fh.write(out.tobytes())


def convex_hull(pts):
    """Andrew's monotone chain, 2D, counter-clockwise."""
    pts = sorted(set(map(tuple, np.round(pts, 6))))
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def extrude(poly, z0, z1):
    """Closed prism from a convex CCW polygon: bottom z0, top z1."""
    c = poly.mean(axis=0)
    tris = []
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        tris.append([[c[0], c[1], z1], [a[0], a[1], z1], [b[0], b[1], z1]])      # top (up)
        tris.append([[c[0], c[1], z0], [b[0], b[1], z0], [a[0], a[1], z0]])      # bottom (down)
        tris.append([[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1]])      # side
        tris.append([[a[0], a[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]])
    return np.array(tris, dtype=np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--thickness', type=float, default=8.0, help='wood thickness in mm')
    ap.add_argument('--scale', type=float, default=0.78,
                    help='outline size compared with the leg-tab corners (1.0 = through the corners)')
    pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument('--meshes', default=os.path.join(pkg, 'meshes'))
    args = ap.parse_args()

    tris = load(os.path.join(args.meshes, 'base_frame.stl'))
    z = tris[:, :, 2]
    plate = z.max(axis=1) <= PLATE_TOP + 0.0002          # triangles of the PLA lower plate only

    save(os.path.join(args.meshes, 'base_frame_upper.stl'), tris[~plate], 'hexapod frame without lower plate')

    hull = convex_hull(tris[plate][:, :, :2].reshape(-1, 2))
    hull = hull * args.scale                              # body centre is the origin
    wood = extrude(hull, PLATE_TOP - args.thickness / 1000.0, PLATE_TOP)
    save(os.path.join(args.meshes, 'wood_base.stl'), wood, f'wooden base {args.thickness:g} mm')
    print(f'wood outline: {len(hull)} corners, {np.ptp(hull[:, 0]) * 1000:.0f} x {np.ptp(hull[:, 1]) * 1000:.0f} mm')

    print(f'frame: {len(tris)} triangles -> upper {int((~plate).sum())}')
    print(f'wood: {args.thickness:g} mm thick, z {PLATE_TOP - args.thickness / 1000:.4f} .. {PLATE_TOP:.4f} m in base_link')


if __name__ == '__main__':
    main()
