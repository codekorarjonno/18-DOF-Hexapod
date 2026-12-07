#!/usr/bin/env python3
"""
render_synthetic.py  -  make thousands of labelled training images from the STL.

Every image shows the object
  - at a random 3D angle (any side: top, bottom, every side),
  - at a random size / distance and position in the frame,
  - in a random shade of green, with random light direction,
  - on a random background (your photos, or generated ones),
  - sometimes partly hidden, cut off at the edge, blurred, noisy or dark,
  - next to green "distractor" blobs that are NOT labelled,
so the detector learns the SHAPE, not just "green thing".

The label (YOLO box) is computed from the render itself, so no hand labelling.

Usage (laptop):
  python3 render_synthetic.py --stl object.stl --out data/synth --count 4000 \
      --bg-dir data/backgrounds

  --bg-dir    folder of background photos (jpg/png). Strongly recommended:
              rooms, floors, lab benches, the places the robot will work.
              capture_webcam.py --mode backgrounds makes these for you.
              Without it, generated backgrounds are used.
  --hue       centre hue of your object's green, OpenCV scale 0-179
              (default 60). Measure it with capture_webcam.py (press h).
  --hue-range how far the green may vary (default 15)
  --upright   share of images (default 0.6) with the object STANDING, seen
              from the side at robot height (the robot's usual view); the rest
              are at completely random angles
  --cut       share of images (default 0.3) that are close-ups with the TOP of
              the object out of the picture (tall object, robot close to it)
  --robot-view  share of images (default 0.6) rendered exactly as the
              hexapod's front camera sees it: object standing on the floor
              0.12-2.5 m ahead, Pi Camera v2 lens, --cam-height / --cam-tilt,
              real object size from the STL (--units mm), floor in perspective.
              Close up, the top leaves the picture by itself.
  --noir      the robot camera is a Pi NoIR (no IR filter): many images get
              its washed-out / pinkish / grey colours, so colour matters less
              and SHAPE matters more
  --workers   CPU processes (default: all cores)

  --any-colour  paint the object a random colour in every image (also white,
              grey, black, some black-and-white images): the model learns
              only the SHAPE, so the same object in any colour is found.
              --hue is then ignored.

The STL has no colour: the colour is painted on here, so that is fine.

Output:  out/images/*.jpg, out/labels/*.txt, out/preview.jpg
"""

import argparse
import glob
import math
import os
import random
from multiprocessing import Pool

import cv2
import numpy as np
import trimesh

MAX_FACES = 20000
FLIP_UP = False      # --flip-up: the STL's top is its -Y / -Z end
SS = 2          # supersampling for smooth edges


# ------------------------------------------------------------------ mesh

def load_mesh(path):
    mesh = trimesh.load(path, force='mesh')
    if len(mesh.faces) > MAX_FACES:
        try:
            mesh = mesh.simplify_quadric_decimation(face_count=MAX_FACES)
        except Exception:
            print(f'note: mesh has {len(mesh.faces)} faces; install '
                  f'fast-simplification to speed rendering up')
    v = np.asarray(mesh.vertices, dtype=np.float64)
    v -= v.mean(axis=0)
    # turn the mesh so its longest axis is +y: then "upright" = standing on its end
    _, _, vt = np.linalg.svd(v - v.mean(axis=0), full_matrices=False)
    k = int(np.argmax(np.abs(vt[0])))     # keep the STL's own top (+Y or +Z, as in CAD) up
    if (vt[0, k] < 0) != FLIP_UP:
        vt[0] *= -1
    axes = vt[[1, 0, 2]]                            # 2nd, longest, 3rd -> x, y, z
    if np.linalg.det(axes) < 0:
        axes[2] *= -1
    v = v @ axes.T
    v /= np.linalg.norm(v, axis=1).max()           # fits in unit sphere
    f = np.asarray(mesh.faces, dtype=np.int64)
    return v, f


def random_rotation(rng):
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_x(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def rot_y(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])


def rot_z(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])


def upright_rotation(rng):
    """Standing object seen like the robot sees it: from the side, camera about
    level with it or a little above, any side facing the camera."""
    R = rot_y(rng.uniform(0, 2 * math.pi))          # any side towards the camera
    if rng.random() < G.get('flip', 0.15):
        R = rot_z(math.pi) @ R                      # upside down (standing on its top)
    R = rot_z(math.radians(rng.uniform(-8, 8))) @ R  # slight lean / camera roll
    R = rot_x(math.radians(rng.uniform(-10, 35))) @ R  # camera level .. a bit above
    return R


def object_colour(rng, hue, hue_range, any_colour):
    if any_colour:
        r = rng.random()
        if r < 0.15:                                    # white / grey / black plastic
            v = rng.uniform(20, 245)
            return np.array([v, v, v]) * rng.uniform(0.95, 1.05, 3)
        h, s, val = rng.uniform(0, 180), rng.uniform(60, 255), rng.uniform(70, 245)
    else:
        h = (hue + rng.uniform(-hue_range, hue_range)) % 180
        s, val = rng.uniform(110, 255), rng.uniform(110, 245)
    return cv2.cvtColor(np.uint8([[[h, s, val]]]), cv2.COLOR_HSV2BGR)[0, 0].astype(np.float64)


def render_object(verts, faces, size, rng, hue, hue_range, any_colour=False, upright=False):
    """Render one object. Returns (bgr, mask) on a size x size canvas
    (object centred, roughly filling it)."""
    S = size * SS
    R = upright_rotation(rng) if upright else random_rotation(rng)
    v = verts @ R.T

    # mild perspective: camera at distance d (in object radii)
    d = rng.uniform(2.5, 7.0)
    z = v[:, 2] + d
    f = S * 0.45 * (d - 1.0)
    px = v[:, 0] * f / z + S / 2
    py = -v[:, 1] * f / z + S / 2

    tri = faces
    p0, p1, p2 = v[tri[:, 0]], v[tri[:, 1]], v[tri[:, 2]]
    n = np.cross(p1 - p0, p2 - p0)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    centre = (p0 + p1 + p2) / 3
    centre[:, 2] += d
    # make every normal face the camera (STL winding is not always reliable)
    flip = np.sum(n * centre, axis=1) > 0
    n[flip] *= -1

    # light: mostly from the camera side and above
    light = np.array([rng.uniform(-1, 1), rng.uniform(-0.2, 1.2), -rng.uniform(0.3, 1.5)])
    light /= np.linalg.norm(light)
    ambient = rng.uniform(0.25, 0.55)
    diffuse = np.clip(n @ light, 0, 1)              # light points from the surface to the lamp
    view = -centre / np.linalg.norm(centre, axis=1, keepdims=True)
    half = view + light
    half /= np.linalg.norm(half, axis=1, keepdims=True)
    spec = np.clip(np.sum(n * half, axis=1), 0, 1) ** rng.uniform(8, 40) * rng.uniform(0, 0.5)
    shade = np.clip(ambient + (1 - ambient) * diffuse, 0, 1.2)

    base = object_colour(rng, hue, hue_range, any_colour)

    order = np.argsort(-centre[:, 2])               # far first (painter's algorithm)
    img = np.zeros((S, S, 3), np.uint8)
    mask = np.zeros((S, S), np.uint8)
    pts = np.stack([px, py], axis=1)
    pts16 = np.round(pts * 16).astype(np.int32)
    noise = rng.normal(1.0, 0.03, size=len(tri))

    for i in order:
        c = np.clip(base * shade[i] * noise[i] + 255 * spec[i], 0, 255)
        poly = pts16[tri[i]].reshape(1, 3, 2)
        cv2.fillPoly(img, poly, c.tolist(), lineType=cv2.LINE_8, shift=4)
        cv2.fillPoly(mask, poly, 255, lineType=cv2.LINE_8, shift=4)

    img = cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA)
    mask = cv2.resize(mask, (size, size), interpolation=cv2.INTER_AREA)
    return img, mask


# ------------------------------------------------------------ backgrounds

def procedural_background(size, rng):
    kind = rng.integers(0, 5)
    if kind == 0:                                   # smooth colour clouds
        small = rng.integers(0, 256, (rng.integers(2, 8), rng.integers(2, 8), 3), dtype=np.uint8)
        bg = cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC)
    elif kind == 1:                                 # tiles / checker floor
        bg = np.zeros((size, size, 3), np.uint8)
        t = int(rng.integers(20, 160))
        c1, c2 = rng.integers(0, 256, 3), rng.integers(0, 256, 3)
        for y in range(0, size, t):
            for x in range(0, size, t):
                bg[y:y + t, x:x + t] = c1 if ((x // t + y // t) % 2) else c2
        cv2.line(bg, (0, 0), (0, 0), (0, 0, 0))
        M = cv2.getRotationMatrix2D((size / 2, size / 2), rng.uniform(0, 90), 1.5)
        bg = cv2.warpAffine(bg, M, (size, size), borderMode=cv2.BORDER_REFLECT)
    elif kind == 2:                                 # wood-like stripes
        x = np.linspace(0, rng.uniform(10, 60), size)
        stripes = (np.sin(x[None, :] + 3 * np.sin(np.linspace(0, 6, size))[:, None]) + 1) / 2
        c1, c2 = rng.integers(40, 256, 3), rng.integers(0, 200, 3)
        bg = (c1 * stripes[..., None] + c2 * (1 - stripes[..., None])).astype(np.uint8)
    elif kind == 3:                                 # clutter of random shapes
        bg = np.full((size, size, 3), rng.integers(0, 256, 3), np.uint8)
        for _ in range(rng.integers(10, 60)):
            col = rng.integers(0, 256, 3).tolist()
            if rng.random() < 0.5:
                p1 = rng.integers(0, size, 2)
                p2 = p1 + rng.integers(-150, 150, 2)
                cv2.rectangle(bg, tuple(map(int, p1)), tuple(map(int, p2)), col, -1)
            else:
                cv2.circle(bg, tuple(map(int, rng.integers(0, size, 2))), int(rng.integers(5, 80)), col, -1)
    else:                                           # noise texture (carpet, concrete)
        small = rng.integers(0, 256, (size // 4, size // 4, 1), dtype=np.uint8)
        g = cv2.resize(small, (size, size), interpolation=cv2.INTER_LINEAR)[..., None]
        tint = rng.uniform(0.3, 1.0, 3)
        bg = (np.repeat(g, 3, axis=2) * tint).astype(np.uint8)
    return cv2.GaussianBlur(bg, (0, 0), rng.uniform(0.1, 2.0))


def photo_background(path, size, rng):
    img = cv2.imread(path)
    if img is None:
        return None
    h, w = img.shape[:2]
    crop = int(min(h, w) * rng.uniform(0.4, 1.0))
    y = rng.integers(0, h - crop + 1)
    x = rng.integers(0, w - crop + 1)
    img = cv2.resize(img[y:y + crop, x:x + crop], (size, size), interpolation=cv2.INTER_AREA)
    if rng.random() < 0.5:
        img = cv2.flip(img, 1)
    return img


def add_green_distractors(img, rng, hue, any_colour=False):
    """Blobs / sticks in the object's colour that are NOT the object (teaches shape over colour)."""
    size = img.shape[0]
    for _ in range(rng.integers(1, 4)):
        h = rng.uniform(0, 180) if any_colour else (hue + rng.uniform(-20, 20)) % 180
        col = cv2.cvtColor(np.uint8([[[h, rng.uniform(80, 255), rng.uniform(60, 240)]]]),
                           cv2.COLOR_HSV2BGR)[0, 0].tolist()
        c = tuple(map(int, rng.integers(0, size, 2)))
        k = rng.integers(0, 3)
        if k == 0:
            cv2.ellipse(img, c, (int(rng.integers(10, 120)), int(rng.integers(5, 60))),
                        rng.uniform(0, 180), 0, 360, col, -1)
        elif k == 1:
            cv2.line(img, c, tuple(map(int, rng.integers(0, size, 2))), col, int(rng.integers(3, 25)))
        else:
            pts = rng.integers(-80, 80, (rng.integers(3, 7), 2)) + np.array(c)
            cv2.fillPoly(img, [pts.astype(np.int32)], col)


# ============================================================ robot view
#
# The object stands on the floor in front of the hexapod; a virtual Pi Camera
# v2 (62.2 x 48.8 deg, 4:3) sits on the robot's front at cam_height, tilted
# down by cam_tilt. Everything is in metres and uses the STL's real size, so
# what the picture shows is what the robot's camera would see, including the
# top leaving the picture when the robot is close.

def load_mesh_real(path, units):
    mesh = trimesh.load(path, force='mesh')
    if len(mesh.faces) > MAX_FACES:
        try:
            mesh = mesh.simplify_quadric_decimation(face_count=MAX_FACES)
        except Exception:
            pass
    v = np.asarray(mesh.vertices, dtype=np.float64) * units
    v -= v.mean(axis=0)
    _, _, vt = np.linalg.svd(v, full_matrices=False)
    k = int(np.argmax(np.abs(vt[0])))     # keep the STL's own top (+Y or +Z, as in CAD) up
    if (vt[0, k] < 0) != FLIP_UP:
        vt[0] *= -1
    axes = vt[[1, 2, 0]]                 # longest axis -> z (world up)
    if np.linalg.det(axes) < 0:
        axes[0] *= -1
    return v @ axes.T, np.asarray(mesh.faces, dtype=np.int64)


def world_pose(rng, stand_frac):
    """Rotation of the object in the world (z up)."""
    if rng.random() < stand_frac:                           # standing on its end
        R = np.eye(3)
        if rng.random() < G.get('flip', 0.15):
            R = rot_x(math.pi) @ R                          # upside down (on its top)
        R = rot_x(math.radians(rng.uniform(-4, 4))) @ R     # slight lean
    else:                                                   # lying on its side
        R = rot_y(math.pi / 2) @ rot_z(rng.uniform(0, 2 * math.pi))
    return rot_z(rng.uniform(0, 2 * math.pi)) @ R           # any side to the robot


def camera_frame(height, tilt):
    fwd = np.array([math.cos(tilt), 0.0, -math.sin(tilt)])
    right = np.array([0.0, -1.0, 0.0])
    down = np.cross(fwd, right)
    return np.array([0.0, 0.0, height]), np.stack([right, down, fwd])


def floor_image(bg_tex, W, H, f, C, M, rng):
    """Perspective floor from a texture photo (tiles repeat with BORDER_WRAP)."""
    u, v = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    rays_cam = np.stack([(u - W / 2) / f, (v - H / 2) / f, np.ones_like(u)], axis=-1)
    rays = rays_cam @ M                                    # to world
    t = -C[2] / np.minimum(rays[..., 2], -1e-6)            # hit z = 0
    floor = rays[..., 2] < -1e-4
    X = C[0] + t * rays[..., 0]
    Y = C[1] + t * rays[..., 1]
    tile = rng.uniform(0.3, 1.5)                            # metres per texture image
    ang = rng.uniform(0, math.pi)
    Xr = X * math.cos(ang) - Y * math.sin(ang)
    Yr = X * math.sin(ang) + Y * math.cos(ang)
    th, tw = bg_tex.shape[:2]
    mx = ((Xr / tile) % 1.0 * tw).astype(np.float32)
    my = ((Yr / tile) % 1.0 * th).astype(np.float32)
    img = cv2.remap(bg_tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
    # far floor fades a little (haze / blur)
    far = np.clip((t - 3.0) / 10.0, 0, 1)[..., None] * rng.uniform(0.2, 0.6)
    img = (img * (1 - far) + cv2.GaussianBlur(img, (0, 0), 3) * far).astype(np.uint8)
    return img, floor


def make_robot_view(rng):
    W, H = 640, 480
    f = (W / 2) / math.tan(math.radians(62.2) / 2)
    height = G['cam_h'] * rng.uniform(0.75, 1.25)          # body bobbing while walking
    tilt = math.radians(G['cam_tilt'] + rng.uniform(-8, 8))
    C, M = camera_frame(height, tilt)
    roll = math.radians(rng.uniform(-4, 4))                  # robot rocking side to side

    # --- background: floor texture + something behind (or one photo only)
    bgs = G['bgs']
    def photo():
        if bgs:
            img = cv2.imread(bgs[rng.integers(len(bgs))])
            if img is not None:
                return img
        return procedural_background(640, rng)
    if rng.random() < 0.8:
        floor, mask_floor = floor_image(photo(), W, H, f, C, M, rng)
        back = cv2.resize(photo(), (W, H))
        img = np.where(mask_floor[..., None], floor, back)
        # soft line where floor meets the wall
        img = cv2.GaussianBlur(img, (3, 3), 0)
    else:
        img = cv2.resize(photo(), (W, H))

    labels = []
    if rng.random() < G['neg']:
        n_obj = 0
    else:
        n_obj = 1 if rng.random() < 0.9 else 2
    for _ in range(n_obj):
        # distance in front (more often close: that is where grabbing happens)
        d = math.exp(rng.uniform(math.log(G['dmin']), math.log(G['dmax'])))
        side = d * math.tan(math.radians(31.1) * rng.uniform(-1.2, 1.2))
        R = world_pose(rng, G['stand'])
        v = G['rverts'] @ R.T * rng.uniform(0.9, 1.1)
        v[:, 2] -= v[:, 2].min()                               # on the floor
        v[:, 0] += d
        v[:, 1] += side
        pc = (v - C) @ M.T                                     # camera coords
        z = pc[:, 2]
        tri = G['rfaces']
        ok = (z[tri] > 0.02).all(axis=1)
        if not ok.any():
            continue
        tri = tri[ok]
        S = SS
        px = (f * pc[:, 0] / np.maximum(z, 1e-3) + W / 2)
        py = (f * pc[:, 1] / np.maximum(z, 1e-3) + H / 2)
        # camera roll
        cx, cy = W / 2, H / 2
        rx = cx + (px - cx) * math.cos(roll) - (py - cy) * math.sin(roll)
        ry = cy + (px - cx) * math.sin(roll) + (py - cy) * math.cos(roll)

        p0, p1, p2 = pc[tri[:, 0]], pc[tri[:, 1]], pc[tri[:, 2]]
        n = np.cross(p1 - p0, p2 - p0)
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        cen = (p0 + p1 + p2) / 3
        n[np.sum(n * cen, axis=1) > 0] *= -1
        light = np.array([rng.uniform(-1, 1), -rng.uniform(0.3, 1.5), -rng.uniform(0.2, 1.0)])
        light /= np.linalg.norm(light)
        amb = rng.uniform(0.25, 0.55)
        shade = np.clip(amb + (1 - amb) * np.clip(n @ light, 0, 1), 0, 1.2)
        base = object_colour(rng, G['hue'], G['hue_range'], G['any'])
        noise = rng.normal(1.0, 0.03, len(tri))

        layer = np.zeros((H * S, W * S, 3), np.uint8)
        omask = np.zeros((H * S, W * S), np.uint8)
        pts16 = np.round(np.stack([rx, ry], 1) * S * 16).astype(np.int32)
        for i in np.argsort(-cen[:, 2]):
            col = np.clip(base * shade[i] * noise[i], 0, 255).tolist()
            poly = pts16[tri[i]].reshape(1, 3, 2)
            cv2.fillPoly(layer, poly, col, lineType=cv2.LINE_8, shift=4)
            cv2.fillPoly(omask, poly, 255, lineType=cv2.LINE_8, shift=4)
        layer = cv2.resize(layer, (W, H), interpolation=cv2.INTER_AREA)
        omask = cv2.resize(omask, (W, H), interpolation=cv2.INTER_AREA)
        if (omask > 127).sum() < 30:
            continue

        # contact shadow on the floor
        if rng.random() < 0.7:
            sh = cv2.GaussianBlur(omask, (0, 0), 4 + 40 / max(d, 0.1) * 0.05)
            sh = np.roll(sh, int(rng.uniform(2, 8)), axis=0).astype(np.float32) / 255 * rng.uniform(0.2, 0.5)
            img = (img * (1 - sh[..., None])).astype(np.uint8)
        a = omask.astype(np.float32)[..., None] / 255
        img = (layer * a + img * (1 - a)).astype(np.uint8)

        vis = omask > 127
        ys_, xs_ = np.where(vis)
        x0, x1, y0, y1 = xs_.min(), xs_.max() + 1, ys_.min(), ys_.max() + 1
        if x1 - x0 < 5 or y1 - y0 < 5:
            continue
        labels.append(((x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H))

    if rng.random() < 0.3:
        add_green_distractors(img, rng, G['hue'], G['any'])
    return img, labels


# ---------------------------------------------------------------- photo fx

def noir_look(img, rng):
    """Pi NoIR camera: no IR filter, so colours wash out and drift to pink/magenta,
    plants and some greens look pale or grey. Mimic that on part of the images."""
    img = img.astype(np.float32)
    grey = img.mean(axis=2, keepdims=True)
    k = rng.uniform(0.2, 0.8)                                   # how much colour is lost
    img = img * (1 - k) + grey * k
    ir = rng.uniform(10, 60)                                    # IR adds light to red and blue
    img[..., 2] += ir * rng.uniform(0.8, 1.2)                   # red
    img[..., 0] += ir * rng.uniform(0.4, 1.0)                   # blue
    img[..., 1] += ir * rng.uniform(0.0, 0.4)                   # green (less)
    return np.clip(img, 0, 255).astype(np.uint8)


def camera_effects(img, rng, noir=False, any_colour=False):
    if any_colour and rng.random() < 0.15:                      # black and white: shape only
        img = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    elif noir:
        r = rng.random()
        if r < 0.55:
            img = noir_look(img, rng)
        elif r < 0.65:                                          # sometimes almost no colour at all
            img = cv2.cvtColor(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    img = img.astype(np.float32)
    img = img * rng.uniform(0.5, 1.4) + rng.uniform(-40, 40)            # brightness/contrast
    img *= rng.uniform(0.85, 1.15, 3)                                    # white balance
    img = np.clip(img, 0, 255)
    gamma = rng.uniform(0.7, 1.4)
    img = 255 * (img / 255) ** gamma
    if rng.random() < 0.5:
        img += rng.normal(0, rng.uniform(2, 12), img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    r = rng.random()
    if r < 0.25:
        img = cv2.GaussianBlur(img, (0, 0), rng.uniform(0.5, 2.0))
    elif r < 0.45:                                                       # motion blur (walking robot)
        k = int(rng.integers(3, 13))
        kern = np.zeros((k, k), np.float32)
        kern[k // 2, :] = 1.0 / k
        M = cv2.getRotationMatrix2D((k / 2 - 0.5, k / 2 - 0.5), rng.uniform(0, 180), 1)
        kern = cv2.warpAffine(kern, M, (k, k))
        img = cv2.filter2D(img, -1, kern / max(kern.sum(), 1e-6))
    q = int(rng.integers(35, 96))
    ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


# ------------------------------------------------------------------ worker

G = {}


def init_worker(stl, bgs, size, hue, hue_range, noir, any_colour, upright, cut, robot):
    global FLIP_UP
    FLIP_UP = robot.get('flip_up', False)
    G['verts'], G['faces'] = load_mesh(stl)
    G.update(robot)
    if robot['robot'] > 0:
        G['rverts'], G['rfaces'] = load_mesh_real(stl, robot['units'])
    G['noir'], G['any'] = noir, any_colour
    G['upright'], G['cut'] = upright, cut
    G['bgs'], G['size'], G['hue'], G['hue_range'] = bgs, size, hue, hue_range


def make_one(job):
    idx, seed, out, neg_frac = job
    rng = np.random.default_rng(seed)
    size = G['size']

    if rng.random() < G['robot']:                     # what the robot's camera sees
        G['neg'] = neg_frac
        img, labels = make_robot_view(rng)
        img = camera_effects(img, rng, G['noir'], G['any'])
        name = f'synth_{idx:06d}'
        cv2.imwrite(os.path.join(out, 'images', name + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(out, 'labels', name + '.txt'), 'w') as fh:
            for cx, cy, w, h in labels:
                fh.write(f'0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n')
        return name

    bg = None
    if G['bgs'] and rng.random() < 0.85:
        bg = photo_background(G['bgs'][rng.integers(len(G['bgs']))], size, rng)
    if bg is None:
        bg = procedural_background(size, rng)
    img = bg.copy()

    if rng.random() < 0.4:
        add_green_distractors(img, rng, G['hue'], G['any'])

    labels = []
    n_obj = 0 if rng.random() < neg_frac else (1 if rng.random() < 0.85 else 2)
    for _ in range(n_obj):
        upright = rng.random() < G['upright']
        cut = n_obj == 1 and rng.random() < G['cut']
        if cut:
            # close-up: object bigger than the view, top (sometimes a side) cut off
            diam = int(size * rng.uniform(0.6, 1.8))
        else:
            # object diameter in pixels: 10% .. 90% of the frame (log-uniform)
            diam = int(size * math.exp(rng.uniform(math.log(0.10), math.log(0.90))))
        diam = max(diam, 16)
        obj, mask = render_object(G['verts'], G['faces'], diam, rng, G['hue'], G['hue_range'],
                                  G['any'], upright)

        if cut:
            ys_, xs_ = np.where(mask > 127)
            if not len(ys_):
                continue
            top, bot = ys_.min(), ys_.max()
            left, right = xs_.min(), xs_.max()
            # show the bottom 30..90 % of the object; its top goes out of the frame
            show = rng.uniform(0.3, 0.9) * (bot - top)
            show = min(show, size * rng.uniform(0.6, 1.0))   # its foot stays in the picture
            y0 = int(show - bot)
            # horizontally: mostly inside, sometimes cut at a side too
            cx = rng.uniform(0.2, 0.8) * size if rng.random() < 0.8 else rng.uniform(-0.1, 1.1) * size
            x0 = int(cx - (left + right) / 2)
        else:
            # position, sometimes partly outside the frame
            lo, hi = (-diam // 3, size - 2 * diam // 3) if rng.random() < 0.15 else (0, size - diam)
            x0 = int(rng.integers(lo, max(lo + 1, hi)))
            y0 = int(rng.integers(lo, max(lo + 1, hi)))

        full = np.zeros((size, size), np.uint8)
        layer = np.zeros_like(img)
        xs, ys = max(0, x0), max(0, y0)
        xe, ye = min(size, x0 + diam), min(size, y0 + diam)
        if xe <= xs or ye <= ys:
            continue
        full[ys:ye, xs:xe] = mask[ys - y0:ye - y0, xs - x0:xe - x0]
        layer[ys:ye, xs:xe] = obj[ys - y0:ye - y0, xs - x0:xe - x0]
        total_area = (mask > 127).sum()

        # soft shadow under it
        if rng.random() < 0.5:
            sh = cv2.GaussianBlur(full, (0, 0), diam * 0.06 + 1)
            M = np.float32([[1, 0, rng.uniform(-0.05, 0.05) * diam], [0, 1, rng.uniform(0.02, 0.1) * diam]])
            sh = cv2.warpAffine(sh, M, (size, size)).astype(np.float32) / 255 * rng.uniform(0.2, 0.6)
            img = (img * (1 - sh[..., None])).astype(np.uint8)

        a = full.astype(np.float32)[..., None] / 255
        img = (layer * a + img * (1 - a)).astype(np.uint8)

        visible = full > 127
        # occluder in front (hand, box, cable ...)
        if rng.random() < 0.25:
            ys_, xs_ = np.where(visible)
            if len(ys_):
                bx0, bx1, by0, by1 = xs_.min(), xs_.max(), ys_.min(), ys_.max()
                ow = int((bx1 - bx0) * rng.uniform(0.2, 0.5)) + 1
                oh = int((by1 - by0) * rng.uniform(0.2, 0.5)) + 1
                side = rng.integers(0, 4)
                ox = bx0 if side == 0 else bx1 - ow if side == 1 else int(rng.integers(bx0, bx1 + 1))
                oy = by0 if side == 2 else by1 - oh if side == 3 else int(rng.integers(by0, by1 + 1))
                col = rng.integers(0, 256, 3).tolist()
                cv2.rectangle(img, (ox, oy), (ox + ow, oy + oh), col, -1)
                visible[oy:oy + oh + 1, ox:ox + ow + 1] = False

        min_vis = 0.2 if cut else 0.4
        if visible.sum() < min_vis * max(total_area, 1):
            continue                                    # too hidden to label fairly
        ys_, xs_ = np.where(visible)
        bx0, bx1, by0, by1 = xs_.min(), xs_.max() + 1, ys_.min(), ys_.max() + 1
        if bx1 - bx0 < 6 or by1 - by0 < 6:
            continue
        labels.append(((bx0 + bx1) / 2 / size, (by0 + by1) / 2 / size,
                       (bx1 - bx0) / size, (by1 - by0) / size))

    img = camera_effects(img, rng, G['noir'], G['any'])
    name = f'synth_{idx:06d}'
    cv2.imwrite(os.path.join(out, 'images', name + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    with open(os.path.join(out, 'labels', name + '.txt'), 'w') as fh:
        for cx, cy, w, h in labels:
            fh.write(f'0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n')
    return name


def preview(out, n=16):
    names = sorted(glob.glob(os.path.join(out, 'images', '*.jpg')))[:n]
    tiles = []
    for p in names:
        img = cv2.imread(p)
        h, w = img.shape[:2]
        lab = os.path.join(out, 'labels', os.path.basename(p)[:-4] + '.txt')
        for line in open(lab):
            _, cx, cy, bw, bh = map(float, line.split())
            cv2.rectangle(img, (int((cx - bw / 2) * w), int((cy - bh / 2) * h)),
                          (int((cx + bw / 2) * w), int((cy + bh / 2) * h)), (0, 0, 255), 2)
        tiles.append(cv2.resize(img, (240, 240)))
    while len(tiles) % 4:
        tiles.append(np.zeros((240, 240, 3), np.uint8))
    rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
    cv2.imwrite(os.path.join(out, 'preview.jpg'), np.vstack(rows))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stl', required=True)
    ap.add_argument('--out', default='data/synth')
    ap.add_argument('--count', type=int, default=4000)
    ap.add_argument('--bg-dir', default='')
    ap.add_argument('--size', type=int, default=640)
    ap.add_argument('--hue', type=float, default=60)
    ap.add_argument('--hue-range', type=float, default=15)
    ap.add_argument('--any-colour', '--any-color', dest='any_colour', action='store_true',
                    help='paint the object in every colour, so the model learns only the SHAPE')
    ap.add_argument('--robot-view', type=float, default=0.6,
                    help='share of images rendered from the robot camera (object on the floor in front)')
    ap.add_argument('--cam-height', type=float, default=0.15, help='camera height above the floor (m)')
    ap.add_argument('--cam-tilt', type=float, default=10, help='camera tilted down by (degrees)')
    ap.add_argument('--dist-min', type=float, default=0.12, help='closest object distance (m)')
    ap.add_argument('--dist-max', type=float, default=2.5, help='farthest object distance (m)')
    ap.add_argument('--stand', type=float, default=0.85, help='robot view: share standing (rest lying)')
    ap.add_argument('--upside-down', type=float, default=0.15,
                    help='share of standing objects shown upside down (rest the normal way up)')
    ap.add_argument('--flip-up', action='store_true',
                    help='use if the preview shows the object upside down most of the time')
    ap.add_argument('--units', choices=['mm', 'cm', 'm', 'in'], default='mm', help='STL units')
    ap.add_argument('--upright', type=float, default=0.6,
                    help='share of images with the object standing, seen from the side at robot height')
    ap.add_argument('--cut', type=float, default=0.3,
                    help='share of close-ups with the top of the object out of the picture')
    ap.add_argument('--noir', action='store_true',
                    help='robot uses a Pi NoIR camera: add washed-out / pink / grey colour versions')
    ap.add_argument('--neg-frac', type=float, default=0.12, help='share of images with no object')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--start', type=int, default=0, help='first image number (to add more later)')
    ap.add_argument('--workers', type=int, default=os.cpu_count())
    args = ap.parse_args()

    os.makedirs(os.path.join(args.out, 'images'), exist_ok=True)
    os.makedirs(os.path.join(args.out, 'labels'), exist_ok=True)

    bgs = []
    if args.bg_dir:
        for ext in ('jpg', 'jpeg', 'png', 'JPG', 'PNG'):
            bgs += glob.glob(os.path.join(args.bg_dir, '**', f'*.{ext}'), recursive=True)
        print(f'{len(bgs)} background photos')

    units = {'mm': 0.001, 'cm': 0.01, 'm': 1.0, 'in': 0.0254}[args.units]
    robot = dict(flip_up=args.flip_up, flip=args.upside_down, robot=args.robot_view, units=units, cam_h=args.cam_height, cam_tilt=args.cam_tilt,
                 dmin=args.dist_min, dmax=args.dist_max, stand=args.stand)
    if args.robot_view > 0:
        ext = np.ptp(trimesh.load(args.stl, force='mesh').vertices, axis=0) * units
        print(f'object size: {ext[0]*100:.1f} x {ext[1]*100:.1f} x {ext[2]*100:.1f} cm '
              f'(check this is right; else fix --units)')

    jobs = [(args.start + i, args.seed * 1_000_003 + args.start + i, args.out, args.neg_frac)
            for i in range(args.count)]
    with Pool(args.workers, initializer=init_worker,
              initargs=(args.stl, bgs, args.size, args.hue, args.hue_range, args.noir, args.any_colour,
                        args.upright, args.cut, robot)) as pool:
        for k, _ in enumerate(pool.imap_unordered(make_one, jobs, chunksize=8), 1):
            if k % 200 == 0 or k == len(jobs):
                print(f'  {k}/{len(jobs)}', flush=True)

    preview(args.out)
    print(f'done -> {args.out}  (check {args.out}/preview.jpg)')


if __name__ == '__main__':
    main()
