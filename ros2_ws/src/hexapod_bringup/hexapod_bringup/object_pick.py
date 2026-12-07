#!/usr/bin/env python3
"""
object_pick.py  -  find the green object with the camera, walk to it, grab it.

Runs on the Pi next to serial_bridge (hexapod.launch.py). Reads the camera,
runs the trained detector, and sends normal firmware commands on
/hexapod/command, waiting for the replies on /hexapod/feedback.

Keys (type a letter, then Enter):
  c   calibrate: put the object where the gripper can grab it, then press c
  p   pick: search, turn, approach, correct the direction, grab
  n   do ONE step only (to watch it decide)
  x   stop now (robot stands)
  o   open gripper        g   close gripper
  s   show what it sees now
  q   quit

How it moves (servo-safe, like Nav2 mode):
  - one gait cycle at a time ("1 w", "1 a" ...), then it looks again
  - a stand ("x") before every change of direction
  - big steps when far / off-centre, small steps when close
  - when the object sits in the calibrated grasp spot: stand, lower the body,
    close the gripper, raise

camera_side:
  back        camera looks out of the gripper side (best: it sees the grab)
  front       camera and gripper both on the front
  front_turn  camera front, gripper back (your current build): approach with
              the camera, then turn 180 deg (turn_cycles_180) and walk backward
              back_cycles, then grab.  Calibrate c at the stopping distance.

Live view with boxes:  http://hexapod.local:8000   (stop hexstream first)
RViz view with boxes:  hexcam on the laptop (live video ~15 fps, /hexapod/camera/image/compressed
                       + /hexapod/camera/camera_info; needs ros-jazzy-image-transport-plugins)

Laptop test without the robot (phone as webcam):
  ros2 run hexapod_bringup object_pick --ros-args -p camera:=0 -p dry_run:=true \\
      -p model:=$HOME/object_training/models/object.onnx
"""

import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
import rclpy.executors
import yaml
from rclpy.node import Node
import math

from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from hexapod_bringup import object_detect
from hexapod_bringup.object_detect import Detector, Target, decide, measure_hue, median_det

CALIB_FILE = os.path.expanduser('~/.hexapod_grasp.yaml')


# ------------------------------------------------------------------ camera

class Camera:
    """Pi camera (picamera2) or any OpenCV source (index, URL, video file)."""

    def __init__(self, source, width, height, rotate, hflip, tuning=''):
        self.rotate, self.hflip = rotate, hflip
        self.picam = None
        self.cap = None
        if str(source).startswith('picamera'):
            from picamera2 import Picamera2
            num = int(str(source)[8:] or 0)            # picamera / picamera1
            # NoIR camera: its own colour tuning file gives truer colours
            tun = Picamera2.load_tuning_file(tuning) if tuning else None
            self.picam = Picamera2(num, tuning=tun)
            cfg = self.picam.create_video_configuration(
                main={'size': (width, height), 'format': 'RGB888'})   # BGR order for OpenCV
            self.picam.configure(cfg)
            self.picam.start()
        else:
            src = int(source) if str(source).isdigit() else source
            self.cap = cv2.VideoCapture(src)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not self.cap.isOpened():
                raise RuntimeError(f'cannot open camera {source}')

    def read(self):
        if self.picam is not None:
            img = self.picam.capture_array()
        else:
            ok, img = self.cap.read()
            if not ok:
                return None
        if img.ndim == 3 and img.shape[2] == 4:
            img = img[:, :, :3]
        if self.rotate == 180:
            img = cv2.rotate(img, cv2.ROTATE_180)
        elif self.rotate == 90:
            img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        elif self.rotate == 270:
            img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if self.hflip:
            img = cv2.flip(img, 1)
        return img

    def close(self):
        if self.picam is not None:
            self.picam.stop()
        if self.cap is not None:
            self.cap.release()


# ------------------------------------------------------------------ stream

class Stream:
    """Tiny MJPEG server so the laptop browser shows the annotated view."""

    def __init__(self, port):
        self.jpeg = None
        self.clients = 0
        self.cond = threading.Condition()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                outer.clients += 1
                try:
                    while True:
                        with outer.cond:
                            outer.cond.wait(timeout=2.0)
                            jpg = outer.jpeg
                        if jpg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    outer.clients -= 1

        self.server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def push(self, img):
        ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.cond:
                self.jpeg = enc.tobytes()
                self.cond.notify_all()


# ------------------------------------------------------------------ node

class Abort(Exception):
    pass


class ObjectPick(Node):

    def __init__(self):
        super().__init__('object_pick')
        P = self.declare_parameter
        P('model', os.path.expanduser('~/hexapod_models/object.onnx'))
        P('imgsz', 320)
        P('conf', 0.5)
        P('threads', 2)
        P('camera', 'picamera')         # picamera, picamera1, 0, http://phone:8080/video
        P('width', 640)
        P('height', 480)
        P('rotate', 0)                  # 0 / 90 / 180 / 270 if the camera is mounted turned
        P('hflip', False)
        P('tuning', 'imx219_noir.json')  # Pi NoIR camera v2 colour tuning ('' = default)
        P('stream_port', 8000)          # 0 = no browser stream
        P('image_scale', 0.5)           # size of the raw RViz image, 0.5 = 320x240
        P('view_fps', 8.0)              # live video rate to RViz / browser (detector runs separately)
        P('watch_detect_hz', 3.0)       # detector rate while someone watches the video (not fetching)
        P('idle_detect_hz', 0.0)        # detector rate when nobody watches and no fetch (0 = off, saves power)
        P('hfov_deg', 102.0)            # camera horizontal field of view (Camera Module 3 Wide = 102)
        P('camera_side', 'back')        # back = camera + gripper at the back (walks backward to it) / front / front_turn
        P('gait', 'tripod')             # fetch gait: tripod (default) or wave
        P('min_green', 0.0)             # 0 = no colour check (shape only); 0.05 = only the calibrated colour
        P('hue_tol', 15.0)
        P('size_by', 'width')           # width (tall object, top may be cut off) / area
        P('x_tol', 0.04)                # aligning: how centred before walking (share of image width)
        P('approach_x_tol', 0.09)       # walking: re-align only if it drifts more than this
        P('size_tol', 0.12)             # allowed distance error, share of grasp size
        P('fine_ratio', 0.65)           # closer than this -> small steps
        # stride values: normal (firmware defaults) and fine
        P('swing', 12)
        P('turn', 16)
        P('fine_swing', 6)
        P('fine_turn', 7)
        P('wswing', 8)                  # wave stride walking to the object (far)
        P('wturn', 12)                  # firmware default turn (restored after fetch)
        P('fine_wswing', 4)             # wave stride when close
        P('align_wturn', 5)             # SMALL coxa turn while aligning -> exact heading
        P('search_wturn', 12)           # bigger turn while searching for the object
        # tripod gait (default for fetch): smaller coxa angles than normal walking = shorter steps
        P('tswing', 7)                  # tripod stride walking to the object (far)   [normal 12]
        P('fine_tswing', 4)             # tripod stride when close
        P('align_tturn', 6)             # SMALL tripod turn while aligning            [normal 16]
        P('search_tturn', 12)           # tripod turn while searching
        P('settle', 0.6)                # s to wait after moving before looking
        P('looks', 5)                   # frames per look (median)
        P('search_turns', 0)            # 0 = never turn to search: not in view -> "not found"
        P('look_retries', 2)            # extra looks (no moving) before deciding it is not there
        P('max_steps', 80)
        P('use_lower', True)            # lower the body before closing the gripper
        P('grip_wait', 1.0)
        P('auto_grab', False)           # False = stop in reach and give control (lower / g / raise by hand)
        P('turn_cycles_180', 10)        # front_turn: turn cycles for half a turn
        P('turn_dir_180', 'a')
        P('back_cycles', 2)             # front_turn: backward cycles after the turn
        P('step_timeout', 25.0)
        P('dry_run', False)             # no robot: print commands, fake replies

        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.side = g('camera_side')
        self.gait = g('gait')
        self.dry = bool(g('dry_run'))

        object_detect.SIZE_BY = g('size_by')
        self.det = Detector(g('model'), g('imgsz'), g('conf'), threads=g('threads'))
        self.target = None
        self.hue = None
        self.load_calib()

        self.cam = Camera(g('camera'), g('width'), g('height'), int(g('rotate')), bool(g('hflip')),
                          g('tuning'))
        self.stream = Stream(int(g('stream_port'))) if int(g('stream_port')) > 0 else None

        self.log_pub = self.create_publisher(String, 'hexapod/fetch_log', 10)
        self.cmd_pub = self.create_publisher(String, 'hexapod/command', 10)
        self.obj_pub = self.create_publisher(String, 'hexapod/object', 10)
        self.state_pub = self.create_publisher(String, 'hexapod/pick_state', 10)
        self.img_pub = self.create_publisher(Image, 'hexapod/camera/image', 1)
        self.cimg_pub = self.create_publisher(CompressedImage, 'hexapod/camera/image/compressed', 1)
        self.info_pub = self.create_publisher(CameraInfo, 'hexapod/camera/camera_info', 1)
        # a 'camera' TF frame so the RViz Camera display (big video view) has a frame to use
        self.tf_static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'camera_view', 'camera'
        t.transform.rotation.w = 1.0
        self.tf_static.sendTransform(t)
        self.create_subscription(String, 'hexapod/feedback', self.on_feedback, 50)
        self.create_subscription(String, 'hexapod/fetch', self.on_fetch, 10)

        self.frame = None
        self.latest = None
        self.raw = None
        self.raw_id = 0
        self.calibrating = False
        self.frame_id = 0
        self.lock = threading.Lock()
        self.fb_lines = []
        self.fb_cond = threading.Condition()
        self.state = 'idle'
        self.info = ''
        self.stop_flag = threading.Event()
        self.busy = threading.Lock()
        self.last_dir = None
        self.fine_now = None
        self.cur_swing = None
        self.cur_turn = None
        self.aligned = False
        self.running = True

        threading.Thread(target=self.capture_loop, daemon=True).start()
        threading.Thread(target=self.camera_loop, daemon=True).start()
        if sys.stdin is not None and sys.stdin.isatty():
            threading.Thread(target=self.keyboard_loop, daemon=True).start()
        self.say(f'ready  side={self.side}  gait={self.gait}  stream :{g("stream_port")}'
                 f'  {"(DRY RUN)" if self.dry else ""}')
        self.say('in hexcon: fetch | fetch calib | fetch step | fetch see | x (stop)')
        if self.target is None:
            self.say('not calibrated yet: put the object where the gripper can grab it, then: fetch calib')

    # ---------------------------------------------------------- utilities

    def say(self, text):
        print(f'[fetch] {text}', flush=True)
        try:
            self.log_pub.publish(String(data=f'[fetch] {text}'))
        except Exception:
            pass

    def set_state(self, s, info=''):
        self.state, self.info = s, info
        try:
            self.state_pub.publish(String(data=f'{s} {info}'.strip()))
        except Exception:
            pass

    def load_calib(self):
        try:
            with open(CALIB_FILE) as fh:
                c = yaml.safe_load(fh)
            self.target = Target(c['cx'], c['cy'], c['size'])
            self.hue = c.get('hue')
            if c.get('size_by', 'area') != object_detect.SIZE_BY:
                self.say('size_by changed since calibration: calibrate again (c)')
                self.target = None
                return
            self.say(f'grasp spot loaded: x {self.target.cx:.2f} y {self.target.cy:.2f} '
                     f'size {self.target.size:.3f}  hue {self.hue}')
        except (OSError, KeyError, TypeError):
            self.target = None
        self.det.set_green(self.hue, self.g('hue_tol'), self.g('min_green'))

    def save_calib(self):
        with open(CALIB_FILE, 'w') as fh:
            yaml.safe_dump({'cx': self.target.cx, 'cy': self.target.cy,
                            'size': self.target.size, 'size_by': object_detect.SIZE_BY, 'hue': self.hue,
                            'camera_side': self.side}, fh)

    # ---------------------------------------------------------- camera

    def capture_loop(self):
        """Grab frames as fast as the camera gives them and send the live video
        (with the latest detection box drawn on it), so the view is smooth even
        though the detector itself only runs a few times a second."""
        period = 1.0 / max(1.0, float(self.g('view_fps')))
        last_pub = 0.0
        while self.running:
            img = self.cam.read()
            if img is None:
                time.sleep(0.05)
                continue
            with self.lock:
                self.raw, self.raw_id = img, self.raw_id + 1
                best = self.latest
            now = time.time()
            if now - last_pub >= period and self.watching():
                last_pub = now
                out = self.draw(img, best)
                if self.stream is not None:
                    self.stream.push(out)
                self.publish_image(out)
            else:
                time.sleep(0.01)

    def watching(self):
        """Is anyone looking at the video (RViz / rqt / browser)?"""
        try:
            n = self.img_pub.get_subscription_count() + self.cimg_pub.get_subscription_count()
        except Exception:
            n = 0
        if self.stream is not None:
            n += self.stream.clients
        return n > 0

    def detect_period(self):
        """Full speed while fetching / calibrating, slow while watched, off when idle (power)."""
        if self.busy.locked() or self.calibrating:
            return 0.0
        hz = float(self.g('watch_detect_hz')) if self.watching() else float(self.g('idle_detect_hz'))
        return None if hz <= 0 else 1.0 / hz

    def camera_loop(self):
        """Detector: always runs on the newest frame."""
        done = 0
        last = 0.0
        while self.running:
            period = self.detect_period()
            if period is None or time.time() - last < period:
                if period is None:
                    with self.lock:
                        self.latest = None          # idle: no stale box
                time.sleep(0.05)
                continue
            with self.lock:
                img, rid = self.raw, self.raw_id
            if img is None or rid == done:
                time.sleep(0.01)
                continue
            done = rid
            last = time.time()
            dets = self.det.detect(img)
            best = dets[0] if dets else None
            with self.lock:
                self.frame, self.latest = img, best
                self.frame_id += 1
            if best is not None:
                self.obj_pub.publish(String(data=json.dumps(
                    {'cx': round(best.cx, 3), 'cy': round(best.cy, 3),
                     'size': round(best.size, 3), 'conf': round(best.conf, 2)})))

    def publish_image(self, out):
        """Annotated frame for RViz (only built when someone is watching)."""
        try:
            stamp = self.get_clock().now().to_msg()
            if self.info_pub.get_subscription_count() > 0:
                h, w = out.shape[:2]
                f = (w / 2.0) / math.tan(math.radians(float(self.g('hfov_deg'))) / 2.0)
                ci = CameraInfo()
                ci.header.stamp, ci.header.frame_id = stamp, 'camera'
                ci.width, ci.height = w, h
                ci.distortion_model = 'plumb_bob'
                ci.d = [0.0] * 5
                ci.k = [f, 0.0, w / 2.0, 0.0, f, h / 2.0, 0.0, 0.0, 1.0]
                ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                ci.p = [f, 0.0, w / 2.0, 0.0, 0.0, f, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
                self.info_pub.publish(ci)
            if self.cimg_pub.get_subscription_count() > 0:
                ok, enc = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    m = CompressedImage()
                    m.header.stamp, m.header.frame_id = stamp, 'camera'
                    m.format = 'jpeg'
                    m.data = enc.tobytes()
                    self.cimg_pub.publish(m)
            if self.img_pub.get_subscription_count() > 0:
                sc = float(self.g('image_scale'))
                small = out if sc >= 1.0 else cv2.resize(
                    out, (int(out.shape[1] * sc), int(out.shape[0] * sc)), interpolation=cv2.INTER_AREA)
                m = Image()
                m.header.stamp, m.header.frame_id = stamp, 'camera'
                m.height, m.width = small.shape[:2]
                m.encoding = 'bgr8'
                m.is_bigendian = 0
                m.step = m.width * 3
                m.data = small.tobytes()
                self.img_pub.publish(m)
        except Exception as e:      # never let the view stop the detector
            self.get_logger().warn(f'image publish failed: {e}', throttle_duration_sec=5.0)

    def draw(self, img, d):
        out = img.copy()
        H, W = out.shape[:2]
        if self.target is not None:
            t = self.target
            s = t.size
            cv2.rectangle(out, (int((t.cx - s / 2) * W), int((t.cy - s / 2) * H)),
                          (int((t.cx + s / 2) * W), int((t.cy + s / 2) * H)), (255, 200, 0), 1)
            cv2.line(out, (int(t.cx * W), 0), (int(t.cx * W), H), (255, 200, 0), 1)
        if d is not None:
            cv2.rectangle(out, (int((d.cx - d.w / 2) * W), int((d.cy - d.h / 2) * H)),
                          (int((d.cx + d.w / 2) * W), int((d.cy + d.h / 2) * H)), (0, 0, 255), 2)
            cv2.putText(out, f'{d.conf:.2f}', (int((d.cx - d.w / 2) * W), int((d.cy - d.h / 2) * H) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.putText(out, f'{self.state} {self.info}', (6, H - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        return out

    def look(self):
        """Wait for the robot to settle, then take the median of several fresh frames."""
        time.sleep(self.g('settle'))
        with self.lock:
            start = self.frame_id
        seen, frames, t0 = [], 0, time.time()
        last = start
        while frames < self.g('looks') and time.time() - t0 < 5.0:
            with self.lock:
                fid, d = self.frame_id, self.latest
            if fid != last:
                last = fid
                frames += 1
                if d is not None:
                    seen.append(d)
            else:
                time.sleep(0.02)
        if len(seen) * 2 < max(frames, 1):        # seen in less than half the frames
            return None
        return median_det(seen)

    # ---------------------------------------------------------- robot link

    def on_feedback(self, msg):
        with self.fb_cond:
            self.fb_lines.append(msg.data)
            self.fb_lines = self.fb_lines[-50:]
            self.fb_cond.notify_all()

    def send(self, text, wait_for=None, timeout=None):
        """Send a firmware command; optionally wait for a reply containing one of wait_for."""
        if self.stop_flag.is_set() and text != 'x':
            raise Abort()
        with self.fb_cond:
            self.fb_lines.clear()
        self.cmd_pub.publish(String(data=text))
        self.say(f'-> {text}')
        if not wait_for:
            return True
        if self.dry:
            time.sleep(0.3)
            return True
        timeout = timeout or self.g('step_timeout')
        t_end = time.time() + timeout
        with self.fb_cond:
            while time.time() < t_end:
                for line in self.fb_lines:
                    if any(w in line for w in wait_for):
                        return True
                if self.stop_flag.is_set() and text != 'x':
                    raise Abort()
                self.fb_cond.wait(timeout=0.2)
        self.say(f'no reply to "{text}" (expected {wait_for}), stopping')
        raise Abort()

    def stand(self):
        self.send('x', wait_for=['stance'])
        self.last_dir = None

    def tripod(self):
        return str(self.gait).lower() == 'tripod'

    def st(self, what):
        """Stride / turn size for the fetch gait.
        far / near = walking stride, align / search = turn size,
        normal_swing / normal_turn = the firmware's usual values (put back after fetch)."""
        g = self.g
        if self.tripod():
            return {'far': g('tswing'), 'near': g('fine_tswing'), 'align': g('align_tturn'),
                    'search': g('search_tturn'), 'normal_swing': g('swing'),
                    'normal_turn': g('turn')}[what]
        return {'far': g('wswing'), 'near': g('fine_wswing'), 'align': g('align_wturn'),
                'search': g('search_wturn'), 'normal_swing': g('wswing'),
                'normal_turn': g('wturn')}[what]

    def set_stride(self, swing=None, turn=None):
        """Stride / turn size on the ESP32 for the fetch gait, only sent when it changes.
        tripod: swing / turn commands,  wave: wswing / wturn."""
        k_sw, k_tu = ('swing', 'turn') if self.tripod() else ('wswing', 'wturn')
        if swing is not None and swing != self.cur_swing:
            self.send(f'{k_sw} {swing}', ['gait='], 3)
            self.cur_swing = swing
        if turn is not None and turn != self.cur_turn:
            self.send(f'{k_tu} {turn}', ['gait='], 3)
            self.cur_turn = turn

    def set_fine(self, fine):          # kept for the old step() / front_turn path
        g = self.g
        self.set_stride(self.st('near') if fine else self.st('far'),
                        self.st('align') if fine else self.st('normal_turn'))
        self.fine_now = fine

    def cycle(self, key, swing=None, turn=None):
        """One gait cycle; a stand first if the direction changes."""
        if self.last_dir is not None and key != self.last_dir:
            self.stand()
        self.set_stride(swing, turn)
        self.send(f'1 {key}', wait_for=['cycle done'])
        self.last_dir = key

    # ---------------------------------------------------------- picking

    def approach_keys(self):
        # which walk key moves the CAMERA toward what it sees
        return ('s', 'w') if self.side == 'back' else ('w', 's')

    def fetch_step(self):
        """Look once, make one move. Returns 'search' / 'align' / 'approach' / 'grasp'."""
        g = self.g
        d = self.look()
        closer, away = self.approach_keys()
        if d is None:
            # look again a few times without moving (a missed frame is not "gone")
            for _ in range(int(g('look_retries'))):
                d = self.look()
                if d is not None:
                    break
        if d is None:
            if int(g('search_turns')) <= 0:              # default: never turn to search
                return 'notfound'
            self.set_state('search', 'no object, turning to look')
            self.say('search    no object -> turn left')
            self.cycle('a', turn=self.st('search'))
            self.aligned = False
            return 'search'

        t = self.target
        err = d.cx - t.cx                       # + = object right of the grab spot
        ratio = d.size / t.size                 # 1.0 = at grab distance
        info = f'x err {err:+.3f}  dist {ratio:.2f}'
        tol = g('approach_x_tol') if self.aligned else g('x_tol')

        # 1) rotate on the spot first (small coxa angle) until it faces the object
        if abs(err) > tol:
            self.aligned = False
            key = 'd' if err > 0 else 'a'
            self.set_state('align', info)
            self.say(f'align     {info} -> turn {"right" if key == "d" else "left"} (small)')
            self.cycle(key, turn=self.st('align'))
            return 'align'
        self.aligned = True

        # 2) walk to it (tripod by default, short strides; even shorter when close)
        if ratio < 1.0 - g('size_tol'):
            near = ratio > g('fine_ratio')
            self.set_state('approach', info)
            self.say(f'approach  {info} -> forward{" (short steps)" if near else ""}')
            self.cycle(closer, swing=self.st('near') if near else self.st('far'))
            return 'approach'
        if ratio > 1.0 + 1.5 * g('size_tol'):
            self.set_state('approach', info + ' too close')
            self.say(f'approach  {info} -> too close, one short step back')
            self.cycle(away, swing=self.st('near'))
            return 'approach'

        # 3) close enough
        self.set_state('grasp', info)
        self.say(f'grasp     {info} -> in reach')
        return 'grasp'

    def grasp(self):
        """Stand, lower the body, close the gripper, raise. The object stays held."""
        self.set_state('grasp')
        self.stand()
        if self.side == 'front_turn':           # gripper at the back: turn and back up
            self.say('turning around so the gripper faces the object')
            for _ in range(int(self.g('turn_cycles_180'))):
                self.cycle(self.g('turn_dir_180'), turn=self.st('normal_turn'))
            self.stand()
            for _ in range(int(self.g('back_cycles'))):
                self.cycle('s', swing=self.st('near'))
            self.stand()
        if self.g('use_lower'):
            self.send('lower', wait_for=['body: lowered'])
        self.send('g', wait_for=['gripper: grabbed'], timeout=3)
        time.sleep(self.g('grip_wait'))
        if self.g('use_lower'):
            self.send('raise', wait_for=['body: normal height'])
        self.set_state('done', 'object held')
        self.say('fetched: object is held (send r / release to let go)')

    def pick(self, single=False):
        """fetch: search, rotate to face it (small turns), walk to it (tripod, short steps), lower, grab, raise."""
        if self.target is None:
            self.say('calibrate first (fetch calib)')
            self.set_state('idle', 'not calibrated')
            return
        if not self.busy.acquire(blocking=False):
            self.say('already fetching')
            return
        self.stop_flag.clear()
        try:
            # look first: if the object is not in the camera view, do nothing at all
            seen = self.look()
            for _ in range(int(self.g('look_retries'))):
                if seen is not None:
                    break
                seen = self.look()
            if seen is None and int(self.g('search_turns')) <= 0:
                self.say('object not found in the camera view (robot did not move)')
                self.set_state('notfound', 'not in view')
                return
            if not single or self.cur_swing is None:
                self.send(self.gait, wait_for=['gait'], timeout=3)   # tripod / wave
                self.send('r', wait_for=['gripper: released'], timeout=3)   # open before reaching
                self.aligned = False
            searches, steps = 0, 0
            while True:
                action = self.fetch_step()
                steps += 1
                if action == 'grasp':
                    if self.g('auto_grab'):
                        self.grasp()
                    else:
                        self.stand()
                        self.set_state('done', 'in reach')
                        self.say('in reach: robot stopped. Your control now: lower, g, raise (r = release)')
                    break
                if action == 'notfound':
                    if steps == 1:
                        self.say('object not found in the camera view (robot did not move)')
                        self.set_state('notfound', 'not in view')
                    else:
                        self.say('object lost from view, stopping')
                        self.set_state('notfound', 'lost')
                        self.stand()
                    break
                searches = searches + 1 if action == 'search' else 0
                if searches > self.g('search_turns'):
                    self.say('object not found, giving up')
                    self.stand()
                    break
                if steps >= self.g('max_steps'):
                    self.say('too many steps, giving up')
                    self.stand()
                    break
                if single:
                    break
        except Abort:
            self.say('fetch stopped')
            self.stop_flag.clear()
            try:
                self.stand()
            except Abort:
                pass
        finally:
            if (not single or self.state == 'done') and (self.cur_swing is not None or self.cur_turn is not None):
                self.restore()
            self.busy.release()
            if self.state not in ('done', 'notfound'):
                self.set_state('idle')

    def restore(self):
        """Put the firmware's normal wave stride / turn back."""
        try:
            self.set_stride(self.st('normal_swing'), self.st('normal_turn'))
        except Abort:
            pass
        self.cur_swing = self.cur_turn = None

    def calibrate(self):
        self.say('calibrating: keep the object still in the grasp spot ...')
        self.calibrating = True
        time.sleep(0.3)
        looks, t0 = [], time.time()
        last = -1
        while len(looks) < 15 and time.time() - t0 < 8:
            with self.lock:
                fid, d, img = self.frame_id, self.latest, self.frame
            if fid != last and d is not None:
                last = fid
                looks.append((d, img))
            time.sleep(0.03)
        self.calibrating = False
        if len(looks) < 5:
            self.say('object not seen well enough; move it into view and try again')
            return
        m = median_det([d for d, _ in looks])
        self.target = Target(m.cx, m.cy, m.size)
        hues = [h for h in (measure_hue(img, d) for d, img in looks[-5:]) if h is not None]
        self.hue = float(sorted(hues)[len(hues) // 2]) if hues else None
        self.det.set_green(self.hue, self.g('hue_tol'), self.g('min_green'))
        self.save_calib()
        self.say(f'saved grasp spot: x {m.cx:.2f} y {m.cy:.2f} size {m.size:.3f} hue {self.hue}')

    def show(self):
        if self.detect_period() is None:            # detector idle: take one look now
            self.calibrating = True
            time.sleep(1.0)
            self.calibrating = False
        with self.lock:
            d = self.latest
        if d is None:
            self.say('nothing seen')
            return
        msg = f'object x {d.cx:.2f} y {d.cy:.2f} size {d.size:.3f} conf {d.conf:.2f} green {d.green:.2f}'
        if self.target is not None:
            msg += f'  |  x err {d.cx - self.target.cx:+.3f}  dist {d.size / self.target.size:.2f}'
        self.say(msg)
        self.set_state(self.state, msg)

    # ---------------------------------------------------------- keyboard

    def on_fetch(self, msg):
        """From hexcon: fetch / fetch stop / fetch calib / fetch step / fetch see"""
        k = msg.data.strip().lower()
        if k in ('fetch', 'start'):
            threading.Thread(target=self.pick, daemon=True).start()
        elif k in ('stop', 'x'):
            self.stop_flag.set()
        elif k == 'calib':
            threading.Thread(target=self.calibrate, daemon=True).start()
        elif k == 'step':
            threading.Thread(target=self.pick, kwargs={'single': True}, daemon=True).start()
        elif k == 'see':
            self.show()

    def keyboard_loop(self):
        while self.running:
            try:
                line = sys.stdin.readline()
            except Exception:
                return
            if not line:
                time.sleep(0.2)
                continue
            k = line.strip().lower()
            if k == 'x':
                self.stop_flag.set()
                if not self.busy.locked():
                    threading.Thread(target=lambda: self.safe(self.stand), daemon=True).start()
            elif k == 'p':
                threading.Thread(target=self.pick, daemon=True).start()
            elif k == 'n':
                threading.Thread(target=self.pick, kwargs={'single': True}, daemon=True).start()
            elif k == 'c':
                threading.Thread(target=self.calibrate, daemon=True).start()
            elif k == 'o':
                self.send('r')
            elif k == 'g':
                self.send('g')
            elif k == 's':
                self.show()
            elif k == 'q':
                self.running = False
                self.stop_flag.set()
                rclpy.try_shutdown()
                return
            elif k:
                self.say('c calibrate | p pick | n one step | x stop | o/g gripper | s see | q quit')

    def safe(self, fn):
        try:
            fn()
        except Abort:
            pass

    def shutdown(self):
        self.running = False
        if (self.cur_swing is not None or self.cur_turn is not None) and rclpy.ok():   # normal stride back
            k_sw, k_tu = ('swing', 'turn') if self.tripod() else ('wswing', 'wturn')
            for cmd in (f'{k_sw} {self.st("normal_swing")}', f'{k_tu} {self.st("normal_turn")}'):
                self.cmd_pub.publish(String(data=cmd))
        self.cam.close()


def main():
    rclpy.init()
    node = ObjectPick()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
