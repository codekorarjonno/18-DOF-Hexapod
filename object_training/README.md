# Object detection training + auto pick (hexapod)

Goal: the Pi camera finds the object (any colour) from any angle, on any background,
and the hexapod walks to it, corrects its direction and grabs it.

How: 3D-render thousands of labelled images from the STL (every angle, random
backgrounds), add real photos from the phone webcam, train a small YOLO11n
on the laptop GPU, run it on the Pi with ONNX.

## 0. Install (laptop)
```bash
cd ~/object_training
pip install ultralytics onnx onnxslim trimesh fast-simplification opencv-python
```
Put your STL here as `object.stl`.

## 1. Phone as webcam
- Easiest: **IP Webcam** app (Android) -> Start server -> use `--src http://PHONE_IP:8080/video`
- Or **DroidCam** (Linux client) -> it appears as `/dev/video0` -> use `--src 0`

## 2. Measure the green (once)
```bash
python3 capture_webcam.py --src http://PHONE_IP:8080/video
```
- Point the centre square at the object, press `h` -> note the `H` number (e.g. 58).
- NoIR camera: the green looks different on the robot. That's OK: `--noir` covers it, and
  the robot measures the colour again through its own camera when you press `c`.

## 3. Background photos (no object!)
```bash
python3 capture_webcam.py --src http://PHONE_IP:8080/video --mode backgrounds
```
- Press `b` (burst), walk slowly through every room/floor/bench the robot may work in.
- Aim for **300–1000** photos. Hold the phone low, at robot-camera height.
- Or record a video on the phone: `--mode backgrounds --video clip.mp4`

### 3b. Backgrounds of other places (download)
```bash
./get_backgrounds.sh
```
- Adds 5000 everyday places (COCO) + 5640 surfaces like floors, wood, carpet (DTD), ~1.6 GB.
- So it works in other places too, not only your rooms.

## 4. Synthetic images from the STL
```bash
python3 render_synthetic.py --stl object.stl --out data/synth --count 6000 \
    --bg-dir data/backgrounds --noir --any-colour
```
- **Robot camera view** (`--robot-view 0.6`): 60% of images are rendered as the hexapod's front Pi camera
  sees it: object standing on the floor 0.12–2.5 m ahead, real size from the STL, floor in perspective.
  Measure your camera and add e.g. `--cam-height 0.14 --cam-tilt 15` (metres above floor, degrees down).
  It prints the object size: if it's 1000x too big/small, fix `--units` (mm / cm / m).
- Standing objects are mostly the normal way up (`--upside-down 0.15` = 15% flipped).
  If the preview shows yours upside down most of the time, add `--flip-up`.
- Other images: 60% of images show the object **standing, seen from the side at robot height**
  (`--upright 0.6`), 30% are **close-ups with the top cut off** (`--cut 0.3`), the rest random angles.
- `--any-colour`: the object is painted a random colour in every image (also white/grey/black,
  some black-and-white), so the model learns only the **shape** and finds the same object in any colour.
- The STL has no colour: the green is painted on by the script (`--hue`).
- `--noir`: the robot has a Pi **NoIR** camera (no IR filter), so colours look washed-out/pinkish.
  Many images get that look, so the model learns the **shape** and not only the green.
- Open `data/synth/preview.jpg`: red boxes must sit tightly on the object.
- Takes a few minutes. No labelling needed.

## 5. First training (synthetic only)
```bash
python3 train.py --stage synth --any-colour
```
- ~30–60 min on the RTX 3060. Out of GPU memory -> add `--batch 16`.

## 6. Real photos of the object
```bash
python3 capture_webcam.py --src http://PHONE_IP:8080/video --mode object
```
Burst (`b`) and move around the object slowly. Cover:
- every side: top, bottom, lying down, standing, tilted
- near (fills the screen) and far (small, 2–3 m)
- 10+ different backgrounds, incl. **green / cluttered** ones
- bright, dim, lamp light, shadows; partly hidden by a hand/box
- some at the robot's camera height (low)

Aim for **800–1500** photos. Then the same with the **Pi NoIR camera** on the robot
(its colours differ a lot from the phone: this part matters most, aim for **300+**,
in daylight AND under room lights, because IR changes the colours with the light):
```bash
# on the Pi (stop hexstream first)
python3 capture_webcam.py --src picamera --headless --every 0.5 --seconds 120 --width 640 --height 480
# copy back to the laptop
scp 'ariyan@hexapod.local:~/data/real/images/*' data/real/images/
```

## 7. Let the model label, you only check
```bash
python3 autolabel.py --model runs/synth/weights/best.pt
python3 review_labels.py
```
- `Enter` ok · `b` redraw box · `n` no object · `d` delete photo · `,` back · `q` quit (resume later)

## 8. Final training
```bash
python3 train.py --stage full --init runs/synth/weights/best.pt --any-colour
scp models/object.onnx ariyan@hexapod.local:~/hexapod_models/
```
- Check `runs/full/results.png`: mAP50 should end above ~0.9.
- Still misses some angle/background? Take more photos of exactly that, repeat 7–8.

---

## On the Pi
```bash
pip install --break-system-packages onnxruntime
mkdir -p ~/hexapod_models
# copy object_detect.py, object_pick.py, config/pick.yaml, setup.py into hexapod_bringup
cd ~/ros2_ws && colcon build --packages-select hexapod_bringup && source install/setup.bash
```
Run (terminal 1: `hexapod` bridge as usual; terminal 2):
```bash
ros2 run hexapod_bringup object_pick --ros-args --params-file \
    ~/ros2_ws/src/hexapod_bringup/config/pick.yaml
```
- Live view with boxes: `http://hexapod.local:8000`
- `tuning: imx219_noir.json` in `pick.yaml` uses the NoIR colour tuning (better colours).
  Photos from `capture_webcam.py --src picamera` use the same tuning automatically.
- `min_green: 0` (default): no colour check, any colour of the object is found.
  Set `0.05` only if you want it to accept just the colour seen at calibration (`c`).

Keys (letter + Enter):
- `c` calibrate: place the object where the gripper can grab it, press `c`
- `n` one step (watch it decide) · `p` full pick · `x` stop · `o`/`g` gripper · `s` show · `q` quit

## Camera vs gripper (important)
Your gripper is at the **back**, the camera at the **front**:
- `camera_side: front_turn` (default): walks to the object with the camera, then turns 180° and backs up.
  - Calibrate `c` with the object in FRONT at the stop distance.
  - Measure `turn_cycles_180` (how many `1 a` make a half turn) and `back_cycles`.
  - Works, but the blind turn is the weak point.
- `camera_side: back` (**best**): a second Pi camera at the back (Pi 5 has 2 camera ports), `camera: picamera1`.
  - It sees the gripper the whole way and corrects until the grab.
  - Calibrate `c` with the object inside the open gripper.
- `camera_side: front`: if the gripper is moved to the front again.

Mount the grasp camera tilted down so the object is still visible when it is in the gripper.

## Test on the laptop first (no robot)
```bash
ros2 run hexapod_bringup object_pick --ros-args -p camera:=http://PHONE_IP:8080/video \
    -p dry_run:=true -p model:=$HOME/object_training/models/object.onnx -p camera_side:=back
```
- It prints the commands it would send; open `http://localhost:8000`.
