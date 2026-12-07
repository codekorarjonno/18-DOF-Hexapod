#!/usr/bin/env python3
"""
object_detect.py  -  detector + approach logic for object_pick (no ROS here).

Detector    runs the trained YOLO model (ONNX) with onnxruntime, so the Pi
            needs no PyTorch. Optional green check rejects detections whose
            box holds too little of the object's green.
decide()    one step of the approach: turn / walk / back off / grasp,
            from where the object is in the image vs the calibrated grasp spot.
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np


# How the distance is judged from the box:
#   'width' (default): box width. Right for a TALL object seen from the front:
#                      when the robot is close the top leaves the picture and the
#                      box gets shorter, but its width stays true.
#   'area':            sqrt(width * height), for objects that stay fully in view.
SIZE_BY = 'width'


@dataclass
class Det:
    cx: float      # box centre, 0..1 of image width
    cy: float      # box centre, 0..1 of image height
    w: float       # box width, 0..1
    h: float       # box height, 0..1
    conf: float
    green: float = 1.0   # share of green pixels inside the box

    @property
    def size(self):
        if SIZE_BY == 'width':
            return self.w
        return math.sqrt(self.w * self.h)     # does not change when the object rotates


class Detector:

    def __init__(self, model_path, imgsz=320, conf=0.5, iou=0.45, threads=2):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        self.sess = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
        self.inp = self.sess.get_inputs()[0].name
        shape = self.sess.get_inputs()[0].shape
        self.imgsz = shape[2] if isinstance(shape[2], int) else imgsz
        self.conf = conf
        self.iou = iou
        self.hue = None            # (lo, hi) OpenCV hue range, None = no green check
        self.min_green = 0.0

    def set_green(self, hue_centre, hue_tol, min_green):
        if hue_centre is None or min_green <= 0:
            self.hue = None
            return
        self.hue = ((hue_centre - hue_tol) % 180, (hue_centre + hue_tol) % 180)
        self.min_green = min_green

    def letterbox(self, img):
        h, w = img.shape[:2]
        s = self.imgsz / max(h, w)
        nh, nw = int(round(h * s)), int(round(w * s))
        canvas = np.full((self.imgsz, self.imgsz, 3), 114, np.uint8)
        top, left = (self.imgsz - nh) // 2, (self.imgsz - nw) // 2
        canvas[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        return canvas, s, left, top

    def green_share(self, bgr, x0, y0, x1, y1):
        roi = bgr[max(0, y0):y1, max(0, x0):x1]
        if roi.size == 0 or self.hue is None:
            return 1.0
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        hh, ss, vv = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        lo, hi = self.hue
        inside = (hh >= lo) & (hh <= hi) if lo <= hi else (hh >= lo) | (hh <= hi)
        return float(np.mean(inside & (ss > 50) & (vv > 35)))

    def detect(self, bgr):
        """All detections in the frame, best first."""
        H, W = bgr.shape[:2]
        canvas, s, left, top = self.letterbox(bgr)
        x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.inp: np.ascontiguousarray(x)})[0][0]   # (4+nc, N)
        if out.shape[0] > out.shape[1]:
            out = out.T
        scores = out[4:].max(axis=0)
        keep = scores > self.conf
        if not np.any(keep):
            return []
        b, scores = out[:4, keep].T, scores[keep]
        x0 = (b[:, 0] - b[:, 2] / 2 - left) / s
        y0 = (b[:, 1] - b[:, 3] / 2 - top) / s
        bw, bh = b[:, 2] / s, b[:, 3] / s
        rects = [[float(a), float(c), float(d), float(e)] for a, c, d, e in zip(x0, y0, bw, bh)]
        idx = cv2.dnn.NMSBoxes(rects, scores.astype(float).tolist(), self.conf, self.iou)
        dets = []
        for i in np.array(idx).flatten():
            rx, ry, rw, rh = rects[i]
            rx0, ry0 = max(0.0, rx), max(0.0, ry)
            rx1, ry1 = min(W, rx + rw), min(H, ry + rh)
            if rx1 - rx0 < 2 or ry1 - ry0 < 2:
                continue
            g = self.green_share(bgr, int(rx0), int(ry0), int(rx1), int(ry1))
            if self.hue is not None and g < self.min_green:
                continue
            dets.append(Det((rx0 + rx1) / 2 / W, (ry0 + ry1) / 2 / H,
                            (rx1 - rx0) / W, (ry1 - ry0) / H, float(scores[i]), g))
        dets.sort(key=lambda d: -d.conf)
        return dets


def median_det(dets):
    """Median of several looks at the same object (removes one-frame jitter)."""
    if not dets:
        return None
    a = np.array([[d.cx, d.cy, d.w, d.h, d.conf, d.green] for d in dets])
    m = np.median(a, axis=0)
    return Det(*m.tolist())


def measure_hue(bgr, det):
    """Median hue of the saturated pixels in the middle of the box."""
    H, W = bgr.shape[:2]
    x0, x1 = int((det.cx - det.w / 4) * W), int((det.cx + det.w / 4) * W)
    y0, y1 = int((det.cy - det.h / 4) * H), int((det.cy + det.h / 4) * H)
    hsv = cv2.cvtColor(bgr[max(0, y0):y1, max(0, x0):x1], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    hsv = hsv[(hsv[:, 1] > 60) & (hsv[:, 2] > 40)]
    return float(np.median(hsv[:, 0])) if len(hsv) else None


@dataclass
class Target:
    """Where the object appears in the image when the gripper can grab it."""
    cx: float
    cy: float
    size: float


def decide(det, target, x_tol=0.05, size_tol=0.12, fine_ratio=0.65):
    """
    One approach step.  Returns (action, fine, info)
      action: 'search' | 'left' | 'right' | 'closer' | 'away' | 'grasp'
      fine:   True = use the small step (close to the object / small error)
    Turning rule works for a front OR back camera: the camera turns with the
    body, so "object right of the target spot -> turn right" is always right.
    """
    if det is None:
        return 'search', False, 'no object'

    ratio = det.size / target.size          # 1.0 = at grasp distance
    err = det.cx - target.cx                # + = object is to the right
    # far away a small sideways error does not matter yet
    tol = x_tol * (2.0 if ratio < 0.5 else 1.0)
    info = f'x err {err:+.3f} (tol {tol:.3f})  size {ratio:.2f}'

    if abs(err) > tol:
        fine = abs(err) < 3 * x_tol
        return ('right' if err > 0 else 'left'), fine, info
    if ratio < 1.0 - size_tol:
        return 'closer', ratio > fine_ratio, info
    if ratio > 1.0 + 1.5 * size_tol:
        return 'away', True, info
    return 'grasp', True, info
