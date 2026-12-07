#!/usr/bin/env python3
"""
train.py  -  build the dataset, train YOLO11n, export the ONNX file for the Pi.

Stage 1 (synthetic only, no labelling needed):
  python3 train.py --stage synth
Stage 2 (synthetic + your checked real photos + background photos):
  python3 train.py --stage full --init runs/synth/weights/best.pt

Output:  runs/<stage>/weights/best.pt   (for autolabel.py)
         models/object.onnx             (copy this to the Pi)
"""

import argparse
import glob
import os
import random
import shutil

from ultralytics import YOLO

IMG_EXT = ('jpg', 'jpeg', 'png')


def images_in(folder, recursive=False):
    pat = os.path.join(folder, '**', '*.{}') if recursive else os.path.join(folder, '*.{}')
    return sorted(p for e in IMG_EXT for p in glob.glob(pat.format(e), recursive=recursive))


def link(src_img, src_lab, dst_root, split, name):
    di = os.path.join(dst_root, 'images', split)
    dl = os.path.join(dst_root, 'labels', split)
    ext = os.path.splitext(src_img)[1]
    os.symlink(os.path.abspath(src_img), os.path.join(di, name + ext))
    if src_lab and os.path.exists(src_lab):
        shutil.copy(src_lab, os.path.join(dl, name + '.txt'))
    else:
        open(os.path.join(dl, name + '.txt'), 'w').close()      # empty = no object


def build(args):
    random.seed(0)
    root = os.path.abspath(f'data/dataset_{args.stage}')
    shutil.rmtree(root, ignore_errors=True)
    for a in ('images', 'labels'):
        for s in ('train', 'val'):
            os.makedirs(os.path.join(root, a, s))

    counts = {'train': 0, 'val': 0}

    # synthetic
    synth = images_in(os.path.join(args.synth, 'images'))
    random.shuffle(synth)
    n_val = max(1, int(len(synth) * (0.1 if args.stage == 'synth' else 0.03)))
    for k, p in enumerate(synth):
        split = 'val' if k < n_val else 'train'
        name = os.path.splitext(os.path.basename(p))[0]
        link(p, os.path.join(args.synth, 'labels', name + '.txt'), root, split, name)
        counts[split] += 1

    if args.stage == 'full':
        # real photos you checked in review_labels.py
        rev_file = os.path.join(args.real, 'reviewed.txt')
        reviewed = set(open(rev_file).read().split()) if os.path.exists(rev_file) else set()
        real = [p for p in images_in(os.path.join(args.real, 'images')) if os.path.basename(p) in reviewed]
        if not real:
            raise SystemExit('no checked real photos: run autolabel.py and review_labels.py first')
        random.shuffle(real)
        n_val = max(1, int(len(real) * 0.15))
        for k, p in enumerate(real):
            name = os.path.splitext(os.path.basename(p))[0]
            lab = os.path.join(args.real, 'labels', name + '.txt')
            if k < n_val:
                link(p, lab, root, 'val', 'real_' + name)
                counts['val'] += 1
            else:
                # Pi camera photos (pi_*) count most: that is the camera the robot uses
                reps = args.pi_repeat if name.startswith('pi_') else args.real_repeat
                for r in range(reps):          # real photos count more
                    link(p, lab, root, 'train', f'real_{name}_r{r}')
                    counts['train'] += 1
        print(f'real photos: {len(real)} ({n_val} for checking)')

        # background photos = "nothing here" examples
        bgs = images_in(args.bg, recursive=True)          # your rooms + downloaded sets
        random.shuffle(bgs)
        bgs = bgs[:int(0.15 * counts['train'])]
        for p in bgs:
            sub = os.path.basename(os.path.dirname(p))
            link(p, None, root, 'train', f'bg_{sub}_' + os.path.splitext(os.path.basename(p))[0])
            counts['train'] += 1
        print(f'background photos: {len(bgs)}')

    yaml_path = os.path.join(root, 'data.yaml')
    with open(yaml_path, 'w') as fh:
        fh.write(f'path: {root}\ntrain: images/train\nval: images/val\nnames:\n  0: object\n')
    print(f'dataset: {counts["train"]} train, {counts["val"]} val -> {yaml_path}')
    return yaml_path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--stage', choices=['synth', 'full'], default='synth')
    ap.add_argument('--synth', default='data/synth')
    ap.add_argument('--real', default='data/real')
    ap.add_argument('--bg', default='data/backgrounds')
    ap.add_argument('--model', default='yolo11n.pt', help='starting weights (downloaded once)')
    ap.add_argument('--init', default='', help='continue from these weights (stage full)')
    ap.add_argument('--epochs', type=int, default=0, help='0 = 60 for synth, 80 for full')
    ap.add_argument('--imgsz', type=int, default=320, help='320 is fast on the Pi; 416 sees farther')
    ap.add_argument('--batch', type=int, default=32, help='lower to 16 if the GPU runs out of memory')
    ap.add_argument('--device', default='0', help='0 = the RTX GPU, cpu = no GPU')
    ap.add_argument('--real-repeat', type=int, default=3)
    ap.add_argument('--pi-repeat', type=int, default=6, help='extra weight for Pi camera photos')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--any-colour', '--any-color', dest='any_colour', action='store_true',
                    help='also shift colours of real photos at random, so colour does not matter')
    args = ap.parse_args()

    data = build(args)
    epochs = args.epochs or (60 if args.stage == 'synth' else 80)
    model = YOLO(args.init or args.model)
    model.train(
        data=data, epochs=epochs, imgsz=args.imgsz, batch=args.batch, device=args.device,
        workers=args.workers, project=os.path.abspath('runs'), name=args.stage, exist_ok=True,
        patience=20, cos_lr=True, close_mosaic=10,
        # colour: --any-colour shifts the hue freely (shape only); otherwise keep the green
        hsv_h=0.5 if args.any_colour else 0.008, hsv_s=0.7, hsv_v=0.5,
        # geometry: any angle, any size, any place in the picture
        degrees=20, translate=0.15, scale=0.6, shear=3, perspective=0.0005,
        fliplr=0.5, flipud=0.3, mosaic=1.0, mixup=0.1, erasing=0.3,
    )

    best = os.path.join(str(model.trainer.save_dir), 'weights', 'best.pt')
    print(f'best weights: {best}')
    onnx = YOLO(best).export(format='onnx', imgsz=args.imgsz, opset=12, simplify=True, dynamic=False)
    os.makedirs('models', exist_ok=True)
    shutil.copy(onnx, 'models/object.onnx')
    shutil.copy(onnx, f'models/object_{args.stage}.onnx')
    print('\nfor the Pi:  scp models/object.onnx ariyan@hexapod.local:~/hexapod_models/')


if __name__ == '__main__':
    main()
