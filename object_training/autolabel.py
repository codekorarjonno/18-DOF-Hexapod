#!/usr/bin/env python3
"""
autolabel.py  -  let the model draw the boxes on your real photos, so you only
check and fix them (review_labels.py) instead of drawing every box by hand.

  python3 autolabel.py --model runs/synth/weights/best.pt --images data/real/images

Writes data/real/labels/<name>.txt (YOLO format). Photos you already checked
in review_labels.py are left alone.
"""

import argparse
import glob
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True)
    ap.add_argument('--images', default='data/real/images')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--imgsz', type=int, default=640)
    args = ap.parse_args()

    root = os.path.dirname(os.path.normpath(args.images))
    labels = os.path.join(root, 'labels')
    os.makedirs(labels, exist_ok=True)
    reviewed_file = os.path.join(root, 'reviewed.txt')
    reviewed = set(open(reviewed_file).read().split()) if os.path.exists(reviewed_file) else set()

    paths = sorted(p for e in ('jpg', 'jpeg', 'png') for p in glob.glob(os.path.join(args.images, f'*.{e}')))
    todo = [p for p in paths if os.path.basename(p) not in reviewed]
    print(f'{len(todo)} photos to label ({len(paths) - len(todo)} already reviewed)')

    model = YOLO(args.model)
    found = 0
    for i in range(0, len(todo), 32):
        for r in model.predict(todo[i:i + 32], conf=args.conf, imgsz=args.imgsz, verbose=False):
            name = os.path.splitext(os.path.basename(r.path))[0]
            boxes = r.boxes.xywhn.cpu().numpy() if r.boxes is not None else []
            # keep only the best box: there is one object (the review tool can add more)
            if len(boxes):
                best = int(r.boxes.conf.argmax())
                boxes = boxes[best:best + 1]
                found += 1
            with open(os.path.join(labels, name + '.txt'), 'w') as fh:
                for cx, cy, w, h in boxes:
                    fh.write(f'0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n')
        print(f'  {min(i + 32, len(todo))}/{len(todo)}')
    print(f'object found in {found}/{len(todo)}. Now check them: python3 review_labels.py')


if __name__ == '__main__':
    main()
