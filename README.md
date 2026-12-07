# 3D-Printed Hexapod for Semi-autonomous Navigation and Manipulation

**Khulna University of Engineering & Technology (KUET)** · Department of Mechatronics Engineering
**Course No:** MTE 3200 · **Project Report**

| | |
|---|---|
| **Presented by** | Ariyan Alam, Roll 2231021, Department of Mechatronics Engineering, KUET |
| **Supervised by** | Dr. Md. Helal-An-Nahiyan, Professor, Department of Mechanical Engineering; Head, Department of Mechatronics Engineering, KUET |

---

## Contents

- [Report and Presentation](#report-and-presentation)
- [Demo Video](#demo-video)
- [Setup](#setup)
- [Abstract](#abstract)
- [1. Introduction](#1-introduction)
- [2. Objectives](#2-objectives)
- [3. Project Work](#3-project-work)
  - [3.1 Development in SolidWorks](#31-development-in-solidworks)
  - [3.2 System Overview](#32-system-overview)
  - [3.3 Walking and Teleoperation](#33-walking-and-teleoperation)
  - [3.4 Digital Twin](#34-digital-twin)
  - [3.5 Live Camera Stream](#35-live-camera-stream)
  - [3.6 Mapping by SLAM](#36-mapping-by-slam)
  - [3.7 Autonomous Navigation](#37-autonomous-navigation)
  - [3.8 Manipulation by Gripper](#38-manipulation-by-gripper)
  - [3.9 Simulation](#39-simulation)
  - [3.10 Camera-guided Fetch](#310-camera-guided-fetch)
- [4. Results and Future Work](#4-results-and-future-work)
- [5. Conclusion](#5-conclusion)
- [Appendix: Technical Reference](#appendix-technical-reference)

---

## Report and Presentation

- [Project report (PDF)](docs/Hexapod_Report.pdf) · [Word version](docs/Hexapod_Report.docx)
- [Presentation (PowerPoint, 31 slides with GIFs)](docs/Hexapod_Presentation.pptx): download it to play the GIFs

---

## Demo Video

[▶ Watch the demo video (2 min 48 s)](video/demo_video.mp4): walking, digital twin, live camera, SLAM mapping, autonomous navigation and the gripper.

---

## Setup

```bash
git clone https://github.com/codekorarjonno/18-DOF-Hexapod.git
bash 18-DOF-Hexapod/scripts/install_laptop.sh   # on the laptop
bash 18-DOF-Hexapod/scripts/install_pi.sh       # on the Raspberry Pi 5
```

Each script installs ROS 2 Jazzy, the third-party packages and all dependencies, builds the workspace and adds the shortcuts. Step-by-step instructions, firmware flashing and the everyday commands are in **[SETUP.md](SETUP.md)**.

---

## Abstract

Legged robots can reach places that wheeled robots cannot, but most of the hexapods that combine walking with mapping and navigation are large research machines. This project set out to show that a student-built, fully 3D-printed hexapod can bring these abilities together, aimed at indoor floors such as warehouse aisles where small loose material lies on the ground. An 18-degree-of-freedom hexapod was developed in SolidWorks, fabricated in PLA+ and built with twelve MG995 and six MG996R hobby servos. The control system is split into two layers: an ESP32 with two PCA9685 PWM drivers runs the walking gaits, while a Raspberry Pi 5 running ROS 2 Jazzy handles mapping, navigation and vision and sends commands to the ESP32 over Wi-Fi.

The robot walks in two gaits, a fast tripod gait and a stable wave gait, and is driven from a keyboard console with a live first-person camera stream. An RPLIDAR C1, laser odometry (rf2o) and slam_toolbox build a 2-D map without wheel encoders. Because the standard Nav2 navigation stack assumes a wheeled robot, a gait-aware bridge was written that converts its velocity commands into whole gait cycles, stands still before every change of direction, replaces curves with turns in place, walks backward when the goal is behind, and shows each plan to the operator for approval. A URDF built from the SolidWorks model acts as a live digital twin in RViz and as a Gazebo simulation model, and a YOLO11n detector running on the Pi CPU guides an SG90 gripper to fetch an object autonomously.

All of these functions were demonstrated on the real robot. Simulations built from the real firmware timing, CAD geometry and maps were used to measure performance: the minimum static stability margin was 8.6 cm for the tripod gait and 10.3 cm for the wave gait; in 20 navigation trials the robot reached 19 goals with the wave gait; in 20 fetch trials it grasped the object 16 times, rising to 18 with a tighter alignment setting; the SLAM map matched the simulated room within 1.2 %. From its 2.9–3.6 cm foot lift, the robot can step over cables, straps and bolts on a warehouse floor, but not over taller items. The work shows that a 3D-printed legged platform can combine walking, mapping, navigation and manipulation, while navigation tuning, obstacle avoidance and repeated hardware trials remain as future work.

**Keywords:** Hexapod Robot, ROS 2, SLAM, Nav2, Gait-aware Navigation, Digital Twin, Gazebo, Object Fetch, Tripod Gait, Wave Gait, 3D Printing

---

## 1. Introduction

Legged robots can walk where wheeled robots struggle, such as on cluttered floors, because they place their feet at separate points instead of needing a continuous surface. A hexapod keeps at least three feet on the ground at all times, so it stays stable without active balancing. This makes it a good platform for learning and testing robotics, and it can be built with hobby servos.

Building such a robot as a student project is now practical. The body can be modelled in CAD and 3D printed in PLA+ in-house, and open-source software (ROS 2, slam_toolbox and Nav2) together with a Raspberry Pi and a compact 2D LiDAR makes mapping and autonomous navigation possible without expensive hardware. Most student-built hexapods, however, show only one part of this, either walking with a camera or LiDAR navigation, but rarely both together with a gripper on one robot.

This project builds a fully 3D-printed 18-DOF hexapod that combines these parts: it walks in two gaits, is teleoperated with a live camera feed, maps its surroundings with a LiDAR, navigates autonomously to goals and grasps objects with a gripper. The aim is a working platform for flat indoor floors with small loose material, such as warehouse aisles, that brings walking, mapping, navigation and manipulation together in one system.

---

## 2. Objectives

The objectives of this project are as follows:

1. To develop and fabricate a lightweight, modular, fully 3D-printed 18-DOF hexapod, each leg with coxa, femur and tibia segments driven by three servo motors.
2. To implement stable walking in two selectable modes, the tripod gait (speed) and the wave gait (stability), switchable by the operator and usable by the navigation system.
3. To develop a teleoperation interface over Wi-Fi with a keyboard console and a live first-person camera feed.
4. To pick and place small objects with a servo-actuated gripper, both under teleoperation and through camera-guided autonomous fetching.
5. To achieve 2D mapping and autonomous navigation with the RPLIDAR C1, ROS 2, slam_toolbox and Nav2, with servo-safe motion and operator approval of each planned path.
6. To build a digital twin (CAD-derived 3D model in RViz) and a Gazebo simulation of the robot for safe testing before running on hardware.

---

## 3. Project Work

The robot is built and walking, and teleoperation, the digital twin, live video, SLAM mapping, autonomous navigation and grasping are shown in the demo video. The autonomous fetch was added later and is shown in the presentation.

### 3.1 Development in SolidWorks

The complete robot was developed in SolidWorks: the hexagonal body, the coxa, femur and tibia segments of each leg, the servo mounts and the electronics layout. All parts were then 3D printed in PLA+ and assembled. The same CAD assembly was later exported part by part to build the robot's 3D model for the digital twin and the simulation.

<p align="center">
  <img src="images/01_solidworks_design.png" width="420" alt="SolidWorks design of the hexapod"><br>
  <em>Figure 1: SolidWorks design of the 3D-printed 18-DOF hexapod</em>
</p>

### 3.2 System Overview

The ESP32 runs the walking gaits on 18 servos (12 MG995 + 6 MG996R) through two PCA9685 drivers; the Raspberry Pi 5 runs ROS 2 for mapping and navigation and sends commands to the ESP32 over Wi-Fi; the laptop is the operator station.

<p align="center">
  <img src="images/02_system_architecture.png" width="600" alt="System architecture"><br>
  <em>Figure 2: System architecture</em>
</p>

The ESP32 drives the two PCA9685 boards over I2C (SDA 21, SCL 22); each board controls the nine servos of one side of the robot, powered from the 5–6 V buck converters.

<p align="center">
  <img src="images/03_circuit_diagram.png" width="700" alt="Circuit diagram"><br>
  <em>Figure 3: Circuit diagram of the servo control system (ESP32, two PCA9685 drivers and 18 servos)</em>
</p>

### 3.3 Walking and Teleoperation

The robot walks in two modes, the tripod gait (fast) and the wave gait (stable, five feet always down), forward, backward and turning in place. The operator switches gaits and drives the robot from a keyboard console over Wi-Fi.

### 3.4 Digital Twin

A 3D model generated from the SolidWorks design moves in RViz exactly as the real robot moves, driven by the joint angles the ESP32 reports.

<p align="center">
  <img src="images/04_digital_twin.jpg" width="640" alt="Real robot and digital twin"><br>
  <em>Figure 4: Real robot (top left) and its digital twin in RViz</em>
</p>

### 3.5 Live Camera Stream

A Raspberry Pi camera streams first-person video to the laptop for teleoperation.

<p align="center">
  <img src="images/05_camera_stream.jpg" width="640" alt="Live camera stream"><br>
  <em>Figure 5: Live first-person video while driving</em>
</p>

### 3.6 Mapping by SLAM

The RPLIDAR C1 with laser odometry (rf2o) and slam_toolbox builds a 2D map while the robot walks; the robot model is shown on the map.

<p align="center">
  <img src="images/06_slam_map.jpg" width="640" alt="SLAM map"><br>
  <em>Figure 6: Map built by the walking robot</em>
</p>

### 3.7 Autonomous Navigation

Nav2 plans a path to a goal clicked on the map. The plan is shown as simple steps (turn, walk N cycles) and the robot starts only after the operator types `go`. A custom bridge turns Nav2's speed commands into gait commands, with a stand before every change of direction to protect the servos, turning in place and walking backward when the goal is behind.

<p align="center">
  <img src="images/07_autonomous_navigation.jpg" width="640" alt="Autonomous navigation"><br>
  <em>Figure 7: Autonomous path planning and movement to the goal</em>
</p>

### 3.8 Manipulation by Gripper

The SG90 gripper grasps and carries a small container under teleoperation.

<p align="center">
  <img src="images/08_gripper.jpg" width="640" alt="Gripper holding a container"><br>
  <em>Figure 8: The gripper holding a container</em>
</p>

### 3.9 Simulation

The same robot model and gait run in a Gazebo simulation, where walking, mapping and navigation are tested before running on the real robot. The simulated hexapod is driven from the same console, and the SLAM map of the simulated room is built in RViz as it walks with the tripod gait.

<p align="center">
  <img src="images/09_gazebo_simulation.jpg" width="700" alt="Gazebo simulation"><br>
  <em>Figure 9: Gazebo simulation (left) and the map of the simulated room built in RViz (right)</em>
</p>

### 3.10 Camera-guided Fetch

A YOLO11n detector, trained on synthetic images rendered from the object's STL in random colours plus real photographs, runs on the Raspberry Pi CPU. With `fetch` in the console the robot turns to face the object and walks to it in short steps. The gripper has no lifting joint, so the body lowers, the gripper closes and the body rises. By default the robot stops in reach and the operator types `lower`, `g`, `raise`; `auto_grab: true` in `pick.yaml` makes it grab by itself. The training code is in [`object_training/`](object_training/README.md).

---

## 4. Results and Future Work

These numbers come from simulations that use the real firmware timing, CAD geometry and maps. Repeated trials on the real robot are still to be done.

| Test | Tripod gait | Wave gait |
|---|---|---|
| Minimum static stability margin | 8.6 cm | 10.3 cm |
| Navigation goals reached (within 30 cm) | 18 / 20 | 19 / 20 |
| Median time to goal | 65 s | 324 s |

- **Fetch:** 16 of 20 grasped, 18 of 20 with tighter alignment near the object. One real autonomous fetch took about 55 s.
- **Mapping:** the SLAM map matched the simulated room within 1.2 %.

Future work:

1. Tune navigation for fewer direction changes and better goal accuracy, and avoid static and moving obstacles.
2. Detect low debris that the LiDAR cannot see.
3. Add inverse kinematics, foot contact switches and IMU body levelling for uneven terrain.
4. Power the ESP32 from the servo supply instead of the Pi's USB port.
5. Run repeated hardware trials.

---

## 5. Conclusion

Five of the six objectives were fully achieved; navigation works but still needs tuning and obstacle avoidance. The fully 3D-printed hexapod walks in tripod and wave gaits, is driven over Wi-Fi with live video, builds 2D LiDAR maps, navigates to goals through a gait-aware bridge with operator approval, has a live digital twin and a Gazebo simulation, and picks up objects by teleoperation and autonomously. It suits flat floors with small loose material and is not yet able to walk on truly uneven terrain.

---

## Appendix: Technical Reference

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
