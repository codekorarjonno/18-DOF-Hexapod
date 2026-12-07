#!/usr/bin/env python3
"""
capture_webcam.py  -  collect real photos for training.

Sources
  --src 0                         phone as webcam (DroidCam / Iriun -> /dev/video0)
  --src http://PHONE_IP:8080/video  IP Webcam app (Android) over Wi-Fi
  --src picamera                  the robot's Pi camera (run on the Pi, use --headless)
  --video clip.mp4                frames from a video you recorded on the phone

Modes
  --mode object        photos WITH the object  -> data/real/images
  --mode backgrounds   photos WITHOUT the object -> data/backgrounds
                       (rooms, floors, benches; used by render_synthetic.py
                        and as "nothing here" examples)

Keys (window)
  space   save one photo
  b       burst on/off: saves one photo every --every seconds
  h       print the HSV colour of the centre square (point it at the object)
          -> use the H value as --hue for render_synthetic.py
  q       quit

Headless (no window, e.g. on the Pi over ssh):
  python3 capture_webcam.py --src picamera --headless --every 0.5 --seconds 120
"""

import argparse
import os
import time

import cv2
import numpy as np


def open_source(src, width, height, tuning=''):
    if src.startswith('picamera'):
        from picamera2 import Picamera2
        tun = Picamera2.load_tuning_file(tuning) if tuning else None
        cam = Picamera2(int(src[8:] or 0), tuning=tun)
        cam.configure(cam.create_video_configuration(main={'size': (width, height), 'format': 'RGB888'}))
        cam.start()
        return lambda: cam.capture_array()[:, :, :3], cam.stop
    cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not cap.isOpened():
        raise SystemExit(f'cannot open {src}')

    def read():
        ok, img = cap.read()
        return img if ok else None
    return read, cap.release


def next_index(folder, prefix):
    n = 0
    for f in os.listdir(folder):
        if f.startswith(prefix) and f[len(prefix):-4].isdigit():
            n = max(n, int(f[len(prefix):-4]) + 1)
    return n


def from_video(path, out, prefix, every_frames):
    cap = cv2.VideoCapture(path)
    i, saved = 0, 0
    n = next_index(out, prefix)
    while True:
        ok, img = cap.read()
        if not ok:
            break
        if i % every_frames == 0:
            cv2.imwrite(os.path.join(out, f'{prefix}{n:05d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            n += 1
            saved += 1
        i += 1
    print(f'saved {saved} frames from {path} -> {out}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', default='0')
    ap.add_argument('--video', default='')
    ap.add_argument('--mode', choices=['object', 'backgrounds'], default='object')
    ap.add_argument('--out', default='')
    ap.add_argument('--prefix', default='')
    ap.add_argument('--every', type=float, default=0.4, help='burst: seconds between photos')
    ap.add_argument('--every-frames', type=int, default=10, help='--video: keep 1 of every N frames')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--tuning', default='imx219_noir.json',
                    help='Pi camera colour tuning (NoIR camera v2 = imx219_noir.json, "" = default)')
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--seconds', type=float, default=60, help='headless: how long to record')
    args = ap.parse_args()

    out = args.out or ('data/real/images' if args.mode == 'object' else 'data/backgrounds')
    os.makedirs(out, exist_ok=True)
    prefix = args.prefix or ('pi_' if args.src.startswith('picamera') else 'cam_')
    if args.mode == 'backgrounds':
        prefix = 'bg_' + prefix

    if args.video:
        from_video(args.video, out, prefix + 'vid_', args.every_frames)
        return

    read, close = open_source(args.src, args.width, args.height, args.tuning)
    n = next_index(out, prefix)
    burst = args.headless
    last = 0.0
    t_start = time.time()
    print(f'saving to {out}  (space = one, b = burst, h = colour, q = quit)')

    try:
        while True:
            img = read()
            if img is None:
                time.sleep(0.05)
                continue
            now = time.time()
            save = burst and now - last >= args.every

            if not args.headless:
                view = img.copy()
                H, W = view.shape[:2]
                c = 20
                cv2.rectangle(view, (W // 2 - c, H // 2 - c), (W // 2 + c, H // 2 + c), (255, 255, 255), 1)
                cv2.putText(view, f'{n} saved  burst {"ON" if burst else "off"}  [{args.mode}]',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.imshow('capture', cv2.resize(view, (W * 720 // H, 720)) if H > 720 else view)
                k = cv2.waitKey(1) & 0xFF
                if k == ord('q'):
                    break
                if k == ord(' '):
                    save = True
                if k == ord('b'):
                    burst = not burst
                if k == ord('h'):
                    hsv = cv2.cvtColor(img[H // 2 - c:H // 2 + c, W // 2 - c:W // 2 + c], cv2.COLOR_BGR2HSV)
                    h, s, v = np.median(hsv.reshape(-1, 3), axis=0)
                    print(f'centre colour: H {h:.0f}  S {s:.0f}  V {v:.0f}   -> use --hue {h:.0f}')
            elif now - t_start > args.seconds:
                break

            if save:
                cv2.imwrite(os.path.join(out, f'{prefix}{n:05d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
                n += 1
                last = now
                if args.headless and n % 20 == 0:
                    print(f'  {n} saved')
    finally:
        close()
        if not args.headless:
            cv2.destroyAllWindows()
    print(f'done, {n} photos in {out}')


if __name__ == '__main__':
    main()
