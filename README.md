<div align="center">

# Humanoid Kicker — Simulation & Autonomy Stack

**10-DOF Pitch-Only Humanoid Soccer Robot · SolidWorks CAD · MuJoCo & MuJoCo Warp (GPU) · Overhead ArUco Vision · ROS 2 Jazzy + Gazebo Harmonic · ESP32 Firmware**

[![MuJoCo](https://img.shields.io/badge/MuJoCo-4.1-blue?logo=python&logoColor=white)](mujoco/)
[![MuJoCo Warp](https://img.shields.io/badge/MuJoCo_Warp-CUDA_GPU-76B900?logo=nvidia&logoColor=white)](docs/SIMULATION_COMPARISON.md)
[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)
[![Open in Kaggle](https://kaggle.com/static/images/open-in-kaggle.svg)](https://kaggle.com/kernels/welcome?src=https://github.com/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](src/humanoid_kicker/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](src/humanoid_kicker/)
[![ESP32](https://img.shields.io/badge/ESP32-Arduino_Core_3.x-E7352C?logo=espressif&logoColor=white)](firmware/humanoid_kicker_esp32/)
[![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)](mujoco/requirements.txt)

<br />

<img src="docs/media/discussion_demo.gif" alt="Discussion demo: the kick in slow motion and a full simulated match" width="800" />

*From the [discussion demo](demo/): recorded MuJoCo runs replayed on the CAD parts. Kick 1.51 m/s, 63/64 varied kicks stay up, 48/60 matches end in a goal.*

**[Discussion demo](demo/)** •
**[Presentation guide](demo/PRESENTATION_GUIDE.md)** •
[Course Brief & Scope](#course-brief--beyond-scope-engineering) •
[Key Results](#key-results) •
[Architecture](#system-architecture) •
[Quick Start](#quick-start) •
[Documentation](#documentation) •
[Repository Layout](#repository-layout)

</div>

---

## Discussion Demo

[`demo/`](demo/) holds the project presentation: 20 slides and 2 extras around a live 3D robot: the system block diagram, design choices, servo, power and feedback sizing, a draggable leg IK, the kick in slow motion, a full match replay, the carrier board, the cost and the state of the real robot. Every movement is replayed from a recorded simulation or computed from the leg formulas.

1. Download the repository (*Code → Download ZIP*) and unzip it.
2. Open `demo/index.html` in Chrome or Edge. It needs no server and no internet.
3. Press **F** for full screen, **P** for the presenter window with the script, **→** for the next slide, **H** for all keys.

The script, timing, live-demo steps and likely questions are in **[`demo/PRESENTATION_GUIDE.md`](demo/PRESENTATION_GUIDE.md)**. Backups: [`demo/slides.pdf`](demo/slides.pdf) and [`docs/media/discussion_demo.mp4`](docs/media/discussion_demo.mp4).

### What has been shown where (24 December 2026)

| Part | Simulation | Real robot |
|---|---|---|
| Walk, turn, kick | Yes, at the CAD mass | Not yet |
| Camera, tracker, planner | Yes, rendered pictures | Not yet |
| Carrier board v3 | Design check: 0 errors | Runs on 12 V; all ten channels take commands |
| Servo setup pages, leg IK | Yes, simulated board | On the ESP32. Nine servos hold the saved standing pose, one elbow servo is broken; no whole-leg move confirmed |
| Joint angle feedback | Yes | Only some joints give a usable signal |
| ROS 2 nodes | With a stand-in for ROS 2 | Not yet launched on a ROS 2 install |

---

## Overview

Developed as the final project of **Design of Mechatronic Systems (MEC356)**, *Autonomous Humanoid Football-Kicking Robot*, **Humanoid Kicker** is a full-stack mechatronics, physics-simulation, computer-vision, and embedded-control platform for a **10-DOF, 1.98 kg free-standing pitch-only humanoid soccer robot** powered by 10× modified TowerPro MG996R servos (with potentiometer wiper feedback) and a 3S LiPo pack.

Because all 10 joints pitch exclusively about the lateral (`+Y`) axis—with no hip roll—the robot cannot statically shift its center of mass onto one foot. Instead, walking, turning, and kicking are **dynamic, timing-critical maneuvers** discovered and hardened via parallel CPU and NVIDIA GPU (`mujoco-warp`) trajectory optimization, then exported directly to **ESP32 firmware** and **ROS 2 Jazzy + Gazebo Harmonic**.

---

## Course Brief & Beyond-Scope Engineering

The project brief specifies a low-cost autonomous football-kicking humanoid on a **fixed base** with a 2-DOF kicking leg (forward/inverse kinematics), camera-based ball & goal detection, modular ROS 2 nodes (RViz + TF tree), and autonomous match play on a jointly built playground—plus optional bonus challenges (Gazebo simulation, wireless telemetry dashboard, and other enhancements).

This repository satisfies the core specification and extends it into a **full hardware-in-the-loop bipedal robotics stack**:

| Project Area | Course Brief Requirement | What This Repository Delivers |
|---|---|---|
| **Mechanical & Kinematics** | Torso, 2 arms (≥1 servo/arm), 2 legs (2-DOF kicking leg), **fixed base**, 2-DOF planar FK/IK | **Free-standing 10-DOF dynamic biped** (3-DOF/leg + 2-DOF/arm, no fixed base) derived from a 59-part SolidWorks assembly with calibrated inertia tensors, convex-hull collision meshes, and strict REP-103 SI specs ([`docs/ROBOT_SPECIFICATION.md`](docs/ROBOT_SPECIFICATION.md)) |
| **ROS 2 & Simulation** | Modular ROS 2 architecture, RViz visualization, TF tree *(Bonus 7.3: Gazebo simulation)* | Modular ROS 2 nodes (`kicker_autonomy`: perception → behaviour state machine → leg IK → motion control) publishing `/ball_position`, `/goal_position` and the IK joint angles, with RViz and the TF tree ([`docs/ROS2_AUTONOMY.md`](docs/ROS2_AUTONOMY.md)), **plus** a full **ROS 2 Jazzy + Gazebo Harmonic** package (`gz_ros2_control`, URDF, RViz, TF, soccer field SDF, trajectory player) **plus** a high-fidelity **MuJoCo** physics pipeline as the dynamics reference |
| **Computer Vision & Playground** | Real-time ball & goal detection (USB webcam / ESP32-CAM) for autonomous matches on a shared playground | Overhead USB webcam + ArUco localization (typical error **2.6 mm** robot, **2.0 mm** ball in sim), wall-aware autonomous planner (**48/60 goals, 2 falls** in simulation), and a **shared multi-team UDP state server** (`state_server.py`) so one camera serves every team on the field ([`docs/VISION_AND_FIRMWARE.md`](docs/VISION_AND_FIRMWARE.md)) |
| **Wireless Telemetry** | *(Bonus 7.2)* Live Wi-Fi telemetry of coordinates, joint angles, and state | **20 Hz real joint-angle telemetry (`TEL`)** from modified 4th-wire servo potentiometers via 2× 74HC4051 muxes into the ESP32 ADC + **1 Hz health telemetry (`STAT`)** with battery voltage, IMU tilt, and limp/fault state over Wi-Fi UDP |
| **GPU Motion Optimization & Verification** | *(Bonus 7.4 — Other Enhancements)* | **MuJoCo Warp (CUDA)** parallel search across **49,152+ kick** and **40,960+ walk** candidates (**35×–50×** speedup on RTX 4050, plus one-click **Colab/Kaggle cloud GPU** notebook), 64-run domain randomization (**63/64 upright**), and full CPU/GPU/Cloud benchmarks ([`docs/SIMULATION_COMPARISON.md`](docs/SIMULATION_COMPARISON.md)) |
| **Custom Electronics & Firmware** | *(Bonus 7.4 — Other Enhancements)* | Custom 152 × 112 mm chest carrier PCB (`Humanoid_vB_BuckModules` Rev B) with split dual ≥10 A buck rails, non-loading 22 kΩ/100 kΩ wiper dividers, PCA9685 safe-boot `OE` gating, ADXL345 fall-stop, and zero-dependency ESP32 firmware ([`docs/ELECTRONICS.md`](docs/ELECTRONICS.md)) |

### CAD & Mechanical Preview

<table>
  <tr>
    <td align="center" width="33%"><img src="docs/media/front.png" alt="Front View" height="240" /><br /><sub><b>Front View</b></sub></td>
    <td align="center" width="33%"><img src="docs/media/side.png" alt="Side View" height="240" /><br /><sub><b>Side View</b></sub></td>
    <td align="center" width="33%"><img src="docs/media/back.png" alt="Back View" height="240" /><br /><sub><b>Back View</b></sub></td>
  </tr>
</table>

**Demo Videos:**
- [Walk → Kick → Celebrate Sequence (`walk_kick_celebrate.mp4`)](docs/media/walk_kick_celebrate.mp4)
- [Closed-Loop Overhead Camera Play (`camera_play_sim.mp4`)](docs/media/camera_play_sim.mp4)
- [Tuned Right-Foot Kick (`kick_mujoco.mp4`)](docs/media/kick_mujoco.mp4)
- [Field Only, Ball Rolling to a Goal, No Robot (`ball_only_field.mp4`)](docs/media/ball_only_field.mp4), made by `vision/sim/ball_only_video.py`

---

## Key Results

| Subsystem / Benchmark | Metric | Result |
|---|---|---|
| **Nominal Kick** (`kick_right.json`) | Tennis ball (65 mm, 57 g) launch & roll | **1.51 m/s**, rolls **~2.0 m** (8° off-axis); robot stays upright |
| **Kick Robustness** (`robustness.py`) | 64 randomized perturbations (ball ±1 cm, μ 0.5–1.0, stiffness ±20%, torque −15%, battery ±1.5 cm, +0–60 g) | **63 / 64 upright** · median roll **1.94 m** |
| **Kick with Extra Chest Mass** | +100 / +200 / +300 g, 64 kicks each | **41 / 18 / 4** upright: weigh the finished robot and retune first |
| **Kick with a real motor curve** (`sizing.py`) | Torque falls with speed, 64 varied kicks | **1.21 m/s**, 1.6 m, **63 / 64** upright |
| **Dynamic Walk** (`walk.json`) | 10-step forward gait (`show.py`) | **~4.8 cm/step**, **~0.16 m/s**, lateral drift **< 3 cm** |
| **Move Chaining** (`seq_test.py`) | 48 random sequences of 8 primitives | **0 falls** (100% safe `READY`-to-`READY` transitions) |
| **Closed-Loop Vision Play** (`sim_test.py`) | 60 randomized autonomous field episodes | **48 / 60 goals**, 2 falls, 9 out of moves, 1 own goal, ~15 moves/goal (seeds 0–59, MuJoCo 4.1.0) |
| **GPU Acceleration** (`mujoco-warp`) | RTX 4050 Laptop GPU vs. 1-core CPU | **97–141 trials/s** (**35×–50×** speedup; 6–8× faster than 4-core Xeon) |

> **Why pitch-only kicks work:** From a crouch, the robot whips its right leg backward then forward, inducing a ~14° lateral body rock that lifts the kicking foot for ~0.3 s to strike the ball and land cleanly. Running is physically ruled out by the MG996R's 7.48 rad/s speed ceiling and lack of hip roll, while walking uses the same dynamic swing-and-recover mechanism.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Offline["1. Design & Offline Optimization"]
        CAD["SolidWorks CAD<br/>(STEP + Mass/Joint CSVs)"] --> MJ["MuJoCo Physics<br/>(kicker.xml)"]
        MJ --> GPU["MuJoCo Warp GPU Search<br/>& CPU Robustness Verify"]
        GPU --> EXP["Exported Keyframes<br/>(moves.h & ROS 2 JSON)"]
    end

    subgraph Runtime["2. Closed-Loop Field Autonomy"]
        CAM["Overhead USB Webcam<br/>(ArUco Field + Robot)"] --> VIS["Field Vision & Planner<br/>(vision/field_vision)"]
        VIS -- "Wi-Fi UDP<br/>(WALK / TURN / KICK)" --> ESP["ESP32 Carrier Board<br/>(PCA9685 + 2× 74HC4051 + ADXL345)"]
        ESP -- "20 Hz Wiper TEL<br/>1 Hz STAT / DONE" --> VIS
        ESP --> SRV["10× MG996R Servos<br/>(Dual 5.8–6.0 V Bucks)"]
    end

    EXP -.-> ESP
    EXP -.-> ROS["ROS 2 Jazzy +<br/>Gazebo Harmonic"]
```

---

## Hardware Summary

| Specification | Details |
|---|---|
| **Mass** | `1.872 kg` CAD base (`1.982 kg` with 110 g 2S 18650 battery payload) |
| **Actuators** | 10× TowerPro **MG996R** 180° (6 V model: `1.079 N·m` stall, `7.48 rad/s` no-load) with 4th-wire potentiometer wiper feedback |
| **Power** | 3S LiPo pack (11.1 V nominal, 12.6 V full) → Dual ≥10 A buck converters (Bank A: left, Bank B: right) + 5 V logic buck |
| **Electronics** | Custom 152 × 112 mm carrier PCB (`Humanoid_vB_BuckModules` Rev B): ESP32 (`NodeMCU-32S`), PCA9685, 2× 74HC4051 wiper muxes, ADXL345 |
| **Perception** | Off-board overhead USB webcam + ArUco markers (`DICT_4X4_50`); no onboard camera |

Detailed mechanical tables, inertias, and contact geometry: **[`docs/ROBOT_SPECIFICATION.md`](docs/ROBOT_SPECIFICATION.md)**  
Carrier board pinouts, wiper divider BOM override, and power checklist: **[`docs/ELECTRONICS.md`](docs/ELECTRONICS.md)**

---

## Quick Start

### 1. MuJoCo Simulation & Tuning (CPU)

```bash
cd mujoco
pip install -r requirements.txt                        # MuJoCo is pinned: show.py falls with 4.2.0

python3 tools/kick.py                                  # Run tuned right-foot kick & print metrics
python3 -m mujoco.viewer --mjcf model/kicker.xml       # Open interactive 3D viewer
python3 tools/robustness.py kick_right.json 64         # 64-run domain randomization test
python3 tools/refine_kick.py kick_right.json 150       # Re-tune after mass/hardware changes (~3 min)
python3 tools/render.py kick.mp4                       # Render video (headless: MUJOCO_GL=glfw xvfb-run -a)
```

All search, refinement, and robustness scripts parallelize automatically across CPU cores (pass `-j N` to set worker count; `-j 1` for single-process deterministic debugging).

### 2. GPU-Accelerated Search (`mujoco-warp`) — Local & Cloud

Requires an NVIDIA GPU with CUDA 12.4+ driver and `pip install mujoco-warp` (recommended in a dedicated virtual environment):

```bash
cd mujoco
python tools/gpu_kick.py 2048 0 --check 64                                  # Benchmark 2,048 parallel kicks + CPU parity check
python tools/gpu_search.py kick 0 -j 8                                      # Global GPU kick search (49k+ candidates)
python tools/gpu_refine.py kick kick_right.json --variants 64 -j 8          # Robust GPU kick tuning across 64 model variations
python tools/gpu_refine.py gait walk.json --objective speed -j 8            # Speed- and straightness-optimized GPU walk tuning
```

**Cloud GPU (Colab / Kaggle):** Launch [`notebooks/gpu_tuning.ipynb`](notebooks/gpu_tuning.ipynb) directly in [Google Colab](https://colab.research.google.com/github/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb) (*Runtime → GPU*) or [Kaggle](https://kaggle.com/kernels/welcome?src=https://github.com/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb) (*Accelerator → GPU T4 x2*, *Internet → On*) to run large-scale searches/refinements and download zipped results.

Full CPU vs. Laptop GPU vs. Cloud Xeon benchmarks and findings: **[`docs/SIMULATION_COMPARISON.md`](docs/SIMULATION_COMPARISON.md)** & **[`mujoco/results/README.md`](mujoco/results/README.md)**.

### 3. Overhead Field Vision & Autonomous Play

```bash
cd vision
pip install -r requirements.txt

python -m field_vision.calibrate_camera --camera 0                       # One-time lens calibration
python -m field_vision.main --camera 0 --calib camera.yml --dry-run      # Track & visualize only
python -m field_vision.main --camera 0 --calib camera.yml --robot 192.168.4.1
```

Closed-loop MuJoCo vision testing, UDP protocol, and ESP32 calibration steps: **[`docs/VISION_AND_FIRMWARE.md`](docs/VISION_AND_FIRMWARE.md)**.

### 4. ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04 / WSL2)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
                 ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher-gui

mkdir -p ~/kicker_ws/src && cp -r src/humanoid_kicker ~/kicker_ws/src/
cd ~/kicker_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch humanoid_kicker display.launch.py            # Inspect URDF & joints in RViz
ros2 launch humanoid_kicker gazebo.launch.py kick:=true  # Launch Gazebo field & execute kick
ros2 run humanoid_kicker play_kick                       # Replay trajectory (reset world first)
```

> **Note:** To replay the full `walk_kick_celebrate.json` sequence in Gazebo, pass `-p file:=$(ros2 pkg prefix humanoid_kicker)/share/humanoid_kicker/trajectories/walk_kick_celebrate.json` and place the ball near `(0.59, -0.03)` in `worlds/kick_field.sdf`. Because Gazebo's position controllers are stiffer than the MuJoCo servo model, MuJoCo remains the physics reference.

### 5. ROS 2 Autonomy: Perception, Behaviour, Leg IK, Motion Control

```bash
pip install --break-system-packages opencv-contrib-python mujoco
colcon build --symlink-install --packages-select humanoid_kicker kicker_autonomy   # from the repo root
source install/setup.bash
MUJOCO_GL=egl ros2 launch kicker_autonomy autonomy.launch.py                       # MuJoCo robot + camera, RViz
ros2 launch kicker_autonomy autonomy.launch.py mode:=robot camera:=0              # real robot + overhead webcam
```

Node graph, topics (`/ball_position`, `/goal_position`, `/leg_ik/joint_angles`, ...), TF tree, the leg FK/IK and how to measure the report's results: **[`docs/ROS2_AUTONOMY.md`](docs/ROS2_AUTONOMY.md)**.

---

## Documentation

| Document | Contents |
|---|---|
| [`docs/ROBOT_SPECIFICATION.md`](docs/ROBOT_SPECIFICATION.md) | REP-103 frames, SolidWorks mass/inertia tables, joint limits, foot contact geometry, and hardware updates |
| [`docs/SIMULATION_COMPARISON.md`](docs/SIMULATION_COMPARISON.md) | Throughput benchmarks (Laptop CPU vs. RTX 4050 GPU vs. Cloud Xeon), float32/float64 parity, and GPU tuning analysis |
| [`docs/DESIGN_CALCULATIONS.md`](docs/DESIGN_CALCULATIONS.md) | Servo torque and speed, supply current, battery time, feedback divider, budget plan |
| [`docs/ELECTRONICS.md`](docs/ELECTRONICS.md) | Carrier board (`Humanoid_vB_BuckModules` Rev B) power tree, GPIO/I²C map, 22 kΩ/100 kΩ wiper divider fix, and power-up checklist |
| [`docs/VISION_AND_FIRMWARE.md`](docs/VISION_AND_FIRMWARE.md) | ArUco field setup, multi-team UDP state server, move primitive specs, ESP32 firmware architecture, and calibration guide |
| [`docs/ROS2_AUTONOMY.md`](docs/ROS2_AUTONOMY.md) | ROS 2 nodes and topics, TF tree, leg FK/IK and the IK kick strike, MuJoCo stand-in, how to measure FK/IK/vision results |
| [`docs/SELF_COLLISION.md`](docs/SELF_COLLISION.md) | Self-collision check on the CAD geometry: per-joint clear ranges, every move replayed, and the hip servo interference fix |
| [`mujoco/results/README.md`](mujoco/results/README.md) | Raw GPU search and robust refinement run logs |

---

## Repository Layout

```text
Humanoid-Kicker-Sim/
├── PROJECT_CONTEXT.md                # Current state, decisions, known problems, next steps
├── cad/                              # Full mated SolidWorks STEP assembly
├── demo/                             # Discussion demo (open index.html), presentation guide, backup PDF
├── docs/                             # Engineering specs, benchmarks, hardware guides, and media
│   └── media/                        # CAD renders (front/side/back/iso) and simulation videos/GIFs
├── firmware/
│   ├── humanoid_board_test/          # Bench test for the carrier board, flash this first
│   ├── humanoid_servo_zero/          # Servo zero, limits, leg IK, moves and settings over Wi-Fi web pages
│   ├── humanoid_servo_90/, _90_bt/   # Move servos to 90 degrees for fitting the horns (USB, Bluetooth)
│   ├── sim_test/                     # Runs the sketches against a simulated board on a PC
│   └── humanoid_kicker_esp32/        # Zero-dependency ESP32 sketch (PCA9685, 74HC4051, ADXL345, UDP)
├── hardware/carrier_board_v3/        # KiCad project, Gerbers, schematic, wiring guide, bench debug sheet
├── mujoco/
│   ├── model/                        # CAD-derived CSVs, payloads.csv, kicker.xml, vision_scene.xml
│   ├── results/                      # Saved GPU search & refinement outputs
│   ├── tools/                        # MJCF generator, CPU/GPU search & refinement, robustness, exporters
│   └── *.json                        # Tuned primitives (kick_right, walk, walk_cl, turn, nudge, settle)
├── notebooks/
│   └── gpu_tuning.ipynb              # One-click Colab / Kaggle cloud GPU search & refinement notebook
├── src/humanoid_kicker/              # ROS 2 Jazzy + Gazebo Harmonic package (URDF, meshes, launch, trajectories)
├── src/kicker_autonomy/              # ROS 2 nodes: perception, behaviour, leg FK/IK, motion control, MuJoCo sim
├── tools/dev/                        # Gazebo URDF generation utilities
└── vision/
    ├── field_vision/                 # Overhead ArUco tracker, planner, referee, UDP link & state server
    └── sim/                          # Closed-loop MuJoCo field camera test harness
```

---

## Open Mechanical & Integration Items

- [ ] **Hip Servo Contact:** The thigh bracket hits the hip servo case at 20° forward; the kick needs 67°. Mount the hip servos the other way round ([`docs/SELF_COLLISION.md`](docs/SELF_COLLISION.md)).
- [ ] **Goal Detection:** The goal position comes from the field layout in `vision/field_vision/config.py`; the camera does not detect it.
- [ ] **Battery Holder CAD:** Model the LiPo holder on the right chest/hip and update `mujoco/model/payloads.csv` with its exact CoM.
- [ ] **Carrier Board Mass Budget:** Weigh the assembled carrier board, buck converters, and harness (expected 100–150 g vs. current 0–60 g robustness margin), add to CAD, and re-run `refine_kick.py` and `robustness.py`.
- [ ] **Camera Bracket Removal:** Remove `Part1-1` from the torso CAD and re-export `mass_properties.csv`.
- [ ] **Competition Ball Spec:** Finalize exact competition ball diameter and mass.
- [ ] **Future Revision (12-DOF):** Utilize spare channels `CH5` / `CH11` on the carrier board to add hip-roll servos for statically stable walking and kicking.
