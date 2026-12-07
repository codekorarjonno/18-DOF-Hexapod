#!/usr/bin/env python3
"""
make_foot_pads.py - the real robot has a thin red rubber cover pulled over the
tip of every leg. This makes it from the CAD: the bottom of each tibia mesh
(meshes/legN_tibia_print.stl), pushed outward by a thin skin, saved in the
foot frame as meshes/legN_foot_pad.stl (used by the legN_foot link).

    python3 tools/make_foot_pads.py                  # 25 mm tall, 1.2 mm thick
    python3 tools/make_foot_pads.py --height 30 --skin 1.5

Run it again after stl_to_urdf.py if the legs change. Needs numpy only.
"""
import argparse
import os
import re

import numpy as np

from make_wood_base import load, save


def clip_below(tris, z):
    """Keep the part of every triangle that is below height z."""
    out = []
    for t in tris:
        poly = []
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if a[2] <= z:
                poly.append(a)
            if (a[2] <= z) != (b[2] <= z):
                poly.append(a + (b - a) * (z - a[2]) / (b[2] - a[2]))
        out += [[poly[0], poly[i], poly[i + 1]] for i in range(1, len(poly) - 1)]
    return np.array(out)


def push_out(tris, skin):
    """Move every vertex outward along its average normal."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    _, idx = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0, return_inverse=True)
    idx = idx.ravel()
    vn = np.zeros((idx.max() + 1, 3))
    np.add.at(vn, idx, np.repeat(n, 3, axis=0))            # area-weighted
    vn /= np.linalg.norm(vn, axis=1, keepdims=True) + 1e-15
    return tris + (vn[idx] * skin).reshape(-1, 3, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--height', type=float, default=25.0, help='cover height in mm')
    ap.add_argument('--skin', type=float, default=1.2, help='cover thickness in mm')
    args = ap.parse_args()
    pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    urdf = open(os.path.join(pkg, 'urdf', 'hexapod.urdf.xacro')).read()
    for leg in range(6):
        m = re.search(rf'<joint name="leg{leg}_foot_joint".*?<origin xyz="([^"]+)"', urdf, re.S)
        foot = np.array([float(v) for v in m.group(1).split()])
        tris = load(os.path.join(pkg, 'meshes', f'leg{leg}_tibia_print.stl'))
        pad = clip_below(tris, tris[:, :, 2].min() + args.height / 1000.0)
        pad = push_out(pad, args.skin / 1000.0) - foot
        save(os.path.join(pkg, 'meshes', f'leg{leg}_foot_pad.stl'), pad, f'leg {leg} rubber foot cover')
        print(f'leg{leg}: {len(pad)} triangles, size mm', np.round(np.ptp(pad.reshape(-1, 3), axis=0) * 1000, 1))


if __name__ == '__main__':
    main()
