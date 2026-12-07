# 3D-Printed Hexapod for Semi-autonomous Navigation and Manipulation

**A fully 3D-printed, 18-DOF hexapod that walks in two gaits, maps a room, navigates to a goal after you approve its plan, and fetches an object with its camera and gripper.**

[📄 Report (PDF)](docs/Hexapod_Report.pdf) · [📝 Report (Word)](docs/Hexapod_Report.docx) · [📊 Presentation](docs/Hexapod_Presentation.pptx) · [▶ Demo video](video/demo_video.mp4) · [⚙ Setup guide](SETUP.md)

| | |
|---|---|
| **Developed by** | Ariyan Alam, Roll 2231021, Department of Mechatronics Engineering, KUET |
| **Supervised by** | Dr. Md. Helal-An-Nahiyan, Professor, Department of Mechanical Engineering; Head, Department of Mechatronics Engineering, KUET |
| **Course** | MTE 3200, Khulna University of Engineering & Technology (KUET) |

<p align="center">
  <img src="images/10_model_and_robot.png" width="760" alt="The hexapod as modelled in SolidWorks and as fabricated"><br>
  <em>The hexapod as modelled in SolidWorks and as fabricated</em>
</p>

## See it work

<table>
<tr><td align="center"><img src="images/gifs/tripod_gait.gif" width="270" alt="Tripod gait"><br><b>Tripod gait</b><br>three legs at a time, fast</td><td align="center"><img src="images/gifs/wave_gait.gif" width="270" alt="Wave gait"><br><b>Wave gait</b><br>one leg at a time, steady</td><td align="center"><img src="images/gifs/digital_twin.gif" width="270" alt="Digital twin"><br><b>Digital twin</b><br>RViz copies the real robot live</td></tr>
<tr><td align="center"><img src="images/gifs/slam_mapping.gif" width="270" alt="SLAM mapping"><br><b>SLAM mapping</b><br>LiDAR only, no wheel encoders</td><td align="center"><img src="images/gifs/navigation.gif" width="270" alt="Navigation"><br><b>Navigation</b><br>walks only after you type <code>go</code></td><td align="center"><img src="images/gifs/autonomous_fetch.gif" width="270" alt="Autonomous fetch"><br><b>Autonomous fetch</b><br>camera finds it, gripper takes it</td></tr>
</table>

## Why this robot

Student-built hexapods usually show one part of the picture: some walk with a camera, others map and navigate. This project brings **walking, mapping, navigation, a digital twin and manipulation together on one robot**. It is aimed at flat indoor floors with small loose material, such as warehouse aisles, where a single cable can stop a wheeled robot.

**Main contributions**

- **Gait-aware navigation bridge:** lets the standard Nav2 stack, written for wheeled robots, drive a servo hexapod safely.
- **Operator approval:** every plan is shown as simple gait steps, and nothing moves until the operator types `go`.
- **Digital twin from the CAD model:** the same URDF runs in RViz and in Gazebo.
- **Camera-guided fetch:** a YOLO11n detector runs on the Raspberry Pi CPU, with no map or LiDAR needed.

## How it works

<p align="center">
  <img src="images/02_system_architecture.png" width="720" alt="Three layers: the laptop supervises, the Raspberry Pi 5 senses and plans, the ESP32 walks"><br>
  <em>Three layers: the laptop supervises, the Raspberry Pi 5 senses and plans, the ESP32 walks</em>
</p>

### Walking

| | Tripod gait | Wave gait |
|---|---|---|
| Feet always down | 3 | 5 |
| Cycle time | 1.6 s | 6.0 s |
| Foot lift | 2.9 cm | 3.6 cm |
| Used for | driving by hand, fetch | navigation (default) |

The robot can step over cables, straps, bolts and thin offcuts. Items between about 3.6 cm and 22.7 cm tall are its weak point: too tall to step over, too low for the LiDAR to see.

### Gait-aware navigation

Nav2 sends smooth velocities and curved paths, but a hexapod moves in whole gait cycles. The bridge translates between them with four rules:

1. **Stand first:** a full stand before every change of direction, to protect the servos.
2. **No curves:** the robot turns in place, then walks straight.
3. **Walk backward** when the goal is behind, instead of turning around.
4. **Ask first:** the plan appears as steps and waits for `go` or `cancel`.

<p align="center">
  <img src="images/11_navigation_pipeline.png" width="760" alt="From a clicked goal to gait commands"><br>
  <em>From a clicked goal to gait commands</em>
</p>

### Camera-guided fetch

The detector was trained on synthetic images rendered from the object's STL in random colours, plus real photographs, so it learns the **shape, not the colour**. The robot turns until the object is centred and walks closer in short steps. The gripper has no lifting joint, so **the legs do the lifting**: the body lowers, the gripper closes, the body rises.

By default the robot now stops in reach and the operator types `lower`, `g`, `raise`. Set `auto_grab: true` in `pick.yaml` for a fully autonomous grab. Training code: [`object_training/`](object_training/README.md).

<p align="center">
  <img src="images/12_fetch_pipeline.png" width="760" alt="Detector training and fetch"><br>
  <em>Detector training and fetch</em>
</p>

## Results

Every function was demonstrated on the real robot. The numbers below come from **simulations** that use the real firmware timing, CAD geometry and maps; repeated hardware trials are still to be done.

| Test | Result |
|---|---|
| Navigation, wave gait | **19 of 20** goals reached, no collisions |
| Navigation, tripod gait | **18 of 20** goals reached, 2 collisions, about 5× faster |
| Object fetch | **16 of 20** grasped, 18 of 20 with tighter alignment (one real autonomous fetch: about 55 s) |
| Map accuracy | room dimensions within **1.2 %** |
| Minimum stability margin | **8.6 cm** tripod, **10.3 cm** wave |

<p align="center">
  <img src="images/14_navigation_simulation.png" width="760" alt="Planned (dashed) and walked (solid) paths, final error and time to goal"><br>
  <em>Planned (dashed) and walked (solid) paths, final error and time to goal</em>
</p>

<details>
<summary><b>More figures: gait stability and map accuracy</b></summary>

<p align="center">
  <img src="images/13_gait_simulation.png" width="680" alt="Feet on the ground and static stability margin"><br>
  <em>Feet on the ground and static stability margin</em>
</p>

<p align="center">
  <img src="images/15_map_accuracy.png" width="520" alt="SLAM wall cells (black) over the true walls of the Gazebo room (red)"><br>
  <em>SLAM wall cells (black) over the true walls of the Gazebo room (red)</em>
</p>

</details>

## Lessons learned

- **Power first.** The ESP32 kept restarting and the code was blamed; the real cause was the Pi's USB supply.
- **Wheeled software needs translating.** Nav2 worked well only after its commands became whole gait cycles.
- **Simulate early.** Many mistakes were caught in RViz or Gazebo before they could break a printed part.

## Limits and next steps

Five of the six objectives were fully achieved; navigation works but still needs tuning. The robot is made for flat floors and cannot walk on truly uneven terrain yet.

- [ ] Fewer direction changes, and avoidance of static and moving obstacles
- [ ] Detect low debris with the camera or a lower range sensor
- [ ] Inverse kinematics, foot contact switches and IMU levelling for uneven ground
- [ ] Power the ESP32 from the servo supply
- [ ] Repeated trials on the real robot

## Quick start

```bash
git clone https://github.com/codekorarjonno/18-DOF-Hexapod.git
bash 18-DOF-Hexapod/scripts/install_laptop.sh   # on the laptop (Ubuntu 24.04)
bash 18-DOF-Hexapod/scripts/install_pi.sh       # on the Raspberry Pi 5
```

No robot? After the laptop install, open a new terminal and run `hexgz` to walk the hexapod in Gazebo. Firmware flashing and everyday commands are in **[SETUP.md](SETUP.md)**.

---

## Technical Reference

### Hardware

| Component | Model | Qty | Purpose |
|---|---|---|---|
| Leg servos | MG995 | 12 | Leg joints |
| Leg servos | MG996R | 6 | Leg joints |
| Gripper servo | SG90 | 1 | Gripper open/close (GPIO 13), mounted at the back of the base |
| Servo driver | PCA9685 (I2C, 16-ch) | 2 | Drives the 18 leg servos (addresses 0x40 and 0x41, 50 Hz) |
| Microcontroller | ESP32 (current) / STM32 (planned) | 1 | Low-level servo and gait control |
| Main computer | Raspberry Pi 5 | 1 | ROS 2 Jazzy, SLAM, navigation, high-level commands |
| LiDAR | RPLIDAR C1 | 1 | Mapping and obstacle detection, mounted on top |
| Camera | Raspberry Pi Camera Module 3 Wide NoIR | 1 | Live video and object detection |
| IMU | MPU6050 | 1 | Orientation (planned for odometry) |
| Power | XL4005 buck converters | — | 5–6 V servo supply |

### Leg layout

```
              front
      0 ───────── 3
      │           │
      1           4
      │           │
      2 ───────── 5
          back (gripper)
```

- Legs 0–2 (right side) on PCA9685 **0x40**, legs 3–5 (left side) on **0x41**
- Tripod A = legs 0, 4, 2 · Tripod B = legs 3, 1, 5

### Circuit

<details>
<summary><b>Show the complete circuit (two parts, joined by the net names)</b></summary>

<p align="center">
  <img src="images/03_circuit_power_and_controllers.png" width="760" alt="Part 1: power stage and controllers"><br>
  <em>Part 1: power stage and controllers</em>
</p>

<p align="center">
  <img src="images/03_circuit_servo_drivers.png" width="600" alt="Part 2: servo drivers, 18 leg servos and the gripper"><br>
  <em>Part 2: servo drivers, 18 leg servos and the gripper</em>
</p>

</details>

### Firmware commands (ESP32)

The firmware accepts text commands over USB serial (115200) or Wi-Fi (TCP port 8888). Set your own Wi-Fi name and password in the sketch before flashing.

| Command | Action |
|---|---|
| `w` / `s` | Walk forward / backward |
| `a` / `d` | Turn left / right in place |
| `x` | Stop and settle into stance |
| `tripod` / `wave` | Choose the gait |
| `g` / `r` / `grip` | Grab / release / toggle the gripper |
| `gclose` / `gopen` / `gpos` `<deg>` | Set the grab / release angle (saved) / try an angle |
| `lower` / `raise` | Lower the body to pick or place / back to normal |
| `bodydrop <deg>` | How far `lower` goes (0–30, saved) |
| `1`, `1 d` | One gait cycle (forward, or turning right, etc.) |
| `h` / `c` / `p` | Stance / center all joints / print pose |
| `t` | Test each leg in turn |
| `swing` / `turn` / `lift` / `tuck` / `stance` / `speed` `<value>` | Gait tuning |
| `twin on` / `twin off` | Joint reports for the RViz digital twin |
| `navgait wave` / `navgait tripod` | Gait used by Nav2 (saved) |
| `navsteps` / `navtsteps <n>` | Rest stand every n cycles during navigation, wave / tripod |
| `fdrift` / `bdrift <value>` | Straight-line correction forward / backward (−10..10, saved) |
| `?` | Show all commands |

### Software

- Arduino IDE (ESP32 firmware): `Adafruit_PWMServoDriver`, `ESP32Servo`
- ROS 2 Jazzy on Raspberry Pi 5: `rplidar_ros`, `rf2o_laser_odometry`, `slam_toolbox`, Nav2
- Gazebo Harmonic on the laptop for simulation
- SolidWorks for the mechanical parts

### Repository contents

```
18-DOF-Hexapod/
├── solidworks/      SolidWorks design (open Hexapod_full_assembly.SLDASM)
├── ros2_ws/src/     laptop ROS 2 packages: hexapod_bringup, hexapod_description, hexapod_gazebo
├── raspberry_pi/    Pi ROS 2 packages (+ hexapod_control, hexapod_mapping), map, shortcuts, camera script
├── firmware/        ESP32 firmware (Hexapod_ESP32_v3)
├── docs/            project report and presentation
├── object_training/ detector training: synthetic images, labelling, YOLO11n
├── maps/            saved SLAM maps (real room and Gazebo)
├── scripts/         install_laptop.sh, install_pi.sh, laptop shortcuts
├── hexapod.repos    third-party packages for the laptop (raspberry_pi/hexapod_pi.repos for the Pi)
├── SETUP.md         step-by-step setup
├── images/          figures used in this README
└── video/           demo video
```

`solidworks/` contains:

- `Hexapod_full_assembly.SLDASM`: the full SolidWorks assembly
- Printed parts: `ghost_spider_base`, `spider_base_cut`, `roof`, `box`, `bracket`, `holder`, `horn`, `legpiece`, `long_leg`, `d`, `trial` (`.SLDPRT`)
- Electronics models: `Perfect_MG996r.SLDPRT`, `PCA9685 16.SLDPRT`, `RPLIDAR C1.SLDPRT`, `Raspberry-Pi-5.step`, `Shield ESP32.step`, `ESP-EYE v2.step`, `300W 20A DC-DC Buck Converter Step Down.step`
