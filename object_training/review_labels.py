#!/usr/bin/env python3
"""
review_labels.py  -  check / fix the boxes on your real photos.

  python3 review_labels.py --images data/real/images

Keys
  Enter / space   box is right -> next
  b               draw the box again (drag with the mouse, then Enter)
  a               add another box (if the object is there twice)
  n               no object in this photo (removes the box)
  d               delete this photo (blurry / useless)
  Backspace / ,   go back one photo
  u               jump to the first photo not checked yet
  q               save and quit (you can continue later)

Only photos you have checked are used for training.
"""

import argparse
import glob
import os

import cv2

WIN = 'review  (Enter ok | b redraw | a add | n none | d delete | , back | q quit)'


def read_boxes(path):
    if not os.path.exists(path):
        return []
    out = []
    for line in open(path):
        p = line.split()
        if len(p) == 5:
            out.append(tuple(map(float, p[1:])))
    return out


def write_boxes(path, boxes):
    with open(path, 'w') as fh:
        for cx, cy, w, h in boxes:
            fh.write(f'0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='data/real/images')
    ap.add_argument('--max-height', type=int, default=800)
    args = ap.parse_args()

    root = os.path.dirname(os.path.normpath(args.images))
    labels = os.path.join(root, 'labels')
    os.makedirs(labels, exist_ok=True)
    reviewed_file = os.path.join(root, 'reviewed.txt')
    reviewed = set(open(reviewed_file).read().split()) if os.path.exists(reviewed_file) else set()

    paths = sorted(p for e in ('jpg', 'jpeg', 'png') for p in glob.glob(os.path.join(args.images, f'*.{e}')))
    if not paths:
        raise SystemExit('no photos found')
    i = next((k for k, p in enumerate(paths) if os.path.basename(p) not in reviewed), 0)

    def save_reviewed():
        with open(reviewed_file, 'w') as fh:
            fh.write('\n'.join(sorted(reviewed)))

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    while 0 <= i < len(paths):
        p = paths[i]
        name = os.path.basename(p)
        lab = os.path.join(labels, os.path.splitext(name)[0] + '.txt')
        img = cv2.imread(p)
        if img is None:
            i += 1
            continue
        H, W = img.shape[:2]
        s = min(1.0, args.max_height / H)
        base = cv2.resize(img, (int(W * s), int(H * s)))
        boxes = read_boxes(lab)

        view = base.copy()
        for cx, cy, w, h in boxes:
            x0, y0 = int((cx - w / 2) * W * s), int((cy - h / 2) * H * s)
            x1, y1 = int((cx + w / 2) * W * s), int((cy + h / 2) * H * s)
            cv2.rectangle(view, (x0, y0), (x1, y1), (0, 0, 255), 2)
        done = sum(1 for q in paths if os.path.basename(q) in reviewed)
        tag = 'checked' if name in reviewed else 'NEW'
        cv2.putText(view, f'{i + 1}/{len(paths)}  [{tag}]  {len(boxes)} box  ({done} checked)',
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(WIN, view)
        k = cv2.waitKey(0) & 0xFF

        if k in (13, 10, 32):
            write_boxes(lab, boxes)
            reviewed.add(name)
            i += 1
        elif k in (ord('b'), ord('a')):
            r = cv2.selectROI(WIN, base, showCrosshair=False)
            if r[2] > 3 and r[3] > 3:
                x, y, w, h = [v / s for v in r]
                new = ((x + w / 2) / W, (y + h / 2) / H, w / W, h / H)
                boxes = (boxes if k == ord('a') else []) + [new]
                write_boxes(lab, boxes)
                if k == ord('b'):
                    reviewed.add(name)
                    i += 1
        elif k == ord('n'):
            write_boxes(lab, [])
            reviewed.add(name)
            i += 1
        elif k == ord('d'):
            os.remove(p)
            if os.path.exists(lab):
                os.remove(lab)
            reviewed.discard(name)
            paths.pop(i)
        elif k in (8, ord(',')):
            i = max(0, i - 1)
        elif k == ord('u'):
            i = next((n for n, q in enumerate(paths) if os.path.basename(q) not in reviewed), i)
        elif k == ord('q'):
            break
        save_reviewed()

    save_reviewed()
    cv2.destroyAllWindows()
    print(f'{len(reviewed)} photos checked')


if __name__ == '__main__':
    main()
