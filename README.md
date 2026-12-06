<div align="center">

# Humanoid Kicker — Simulation & Autonomy Stack

**10-DOF Pitch-Only Humanoid Soccer Robot · SolidWorks CAD · MuJoCo & MuJoCo Warp (GPU) · Overhead ArUco Vision · ROS 2 Jazzy + Gazebo Harmonic · ESP32 Firmware**

[![MuJoCo](https://img.shields.io/badge/MuJoCo-4.1-blue?logo=python&logoColor=white)](mujoco/)
[![MuJoCo Warp](https://img.shields.io/badge/MuJoCo_Warp-CUDA_GPU-76B900?logo=nvidia&logoColor=white)](docs/SIMULATION_COMPARISON.md)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](src/humanoid_kicker/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](src/humanoid_kicker/)
[![ESP32](https://img.shields.io/badge/ESP32-Arduino_Core_3.x-E7352C?logo=espressif&logoColor=white)](firmware/humanoid_kicker_esp32/)
[![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)](mujoco/requirements.txt)

<br />

<img src="docs/media/kick_mujoco.gif" alt="MuJoCo Dynamic Right-Foot Kick Simulation" width="680" />

*Tuned dynamic right-foot kick in MuJoCo: 1.51 m/s ball launch, ~2.0 m roll, 63/64 stability across randomized physics perturbations.*

[Key Results](#key-results) •
[Architecture](#system-architecture) •
[Quick Start](#quick-start) •
[Documentation](#documentation) •
[Repository Layout](#repository-layout)

</div>

---

## Overview

**Humanoid Kicker** is an end-to-end mechatronics simulation and deployment stack for a **10-DOF, 1.98 kg pitch-only humanoid soccer robot** powered by 10× modified TowerPro MG996R servos (with potentiometer wiper feedback) and a 2S 18650 Li-ion pack.

Because all 10 joints pitch exclusively about the lateral (`+Y`) axis—with no hip roll—the robot cannot statically shift its center of mass onto one foot. Instead, both walking and kicking are **dynamic, timing-critical maneuvers** discovered and hardened via parallel CPU and NVIDIA GPU (`mujoco-warp`) trajectory optimization, then exported directly to **ESP32 firmware** and **ROS 2 / Gazebo Harmonic**.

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

---

## Key Results

| Subsystem / Benchmark | Metric | Result |
|---|---|---|
| **Nominal Kick** (`kick_right.json`) | Tennis ball (65 mm, 57 g) launch & roll | **1.51 m/s**, rolls **~2.0 m** (8° off-axis); robot stays upright |
| **Kick Robustness** (`robustness.py`) | 64 randomized perturbations (ball ±1 cm, μ 0.5–1.0, stiffness ±20%, torque −15%, battery ±1.5 cm, +0–60 g) | **63 / 64 upright** · median roll **1.94 m** |
| **Dynamic Walk** (`walk.json`) | 10-step forward gait (`show.py`) | **~4.8 cm/step**, **~0.16 m/s**, lateral drift **< 3 cm** |
| **Move Chaining** (`seq_test.py`) | 48 random sequences of 8 primitives | **0 falls** (100% safe `READY`-to-`READY` transitions) |
| **Closed-Loop Vision Play** (`sim_test.py`) | 60 randomized autonomous field episodes | **51 / 60 goals**, **0 falls**, ~15 moves/goal |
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
        VIS -- "Wi-Fi UDP<br/>(WALK / TURN / KICK)" --> ESP["ESP32 Carrier Board<br/>(PCA9685 + 3× ADS1115 + IMU)"]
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
| **Power** | 2S 18650 high-drain pack (7.4–8.4 V) → Dual ≥10 A buck converters (Bank A: left, Bank B: right) + 5 V logic buck |
| **Electronics** | Custom 70 × 100 mm carrier PCB (`Humanoid_vA_BuckModules` Rev A): ESP32 (`NodeMCU-32S`), PCA9685, 3× ADS1115 16-bit ADCs, MPU-6050 |
| **Perception** | Off-board overhead USB webcam + ArUco markers (`DICT_4X4_50`); no onboard camera |

Detailed mechanical tables, inertias, and contact geometry: **[`docs/ROBOT_SPECIFICATION.md`](docs/ROBOT_SPECIFICATION.md)**  
Carrier board pinouts, wiper divider BOM override, and power checklist: **[`docs/ELECTRONICS.md`](docs/ELECTRONICS.md)**

---

## Quick Start

### 1. MuJoCo Simulation & Tuning (CPU)

```bash
cd mujoco
pip install -r requirements.txt

python3 tools/kick.py                                  # Run tuned right-foot kick & print metrics
python3 -m mujoco.viewer --mjcf model/kicker.xml       # Open interactive 3D viewer
python3 tools/robustness.py kick_right.json 64         # 64-run domain randomization test
python3 tools/refine_kick.py kick_right.json 150       # Re-tune after mass/hardware changes (~3 min)
python3 tools/render.py kick.mp4                       # Render video (headless: MUJOCO_GL=glfw xvfb-run -a)
```

All search, refinement, and robustness scripts parallelize automatically across CPU cores (pass `-j N` to set worker count; `-j 1` for single-process deterministic debugging).

### 2. GPU-Accelerated Search (`mujoco-warp`)

Requires an NVIDIA GPU with CUDA 12.4+ driver and `pip install mujoco-warp` (recommended in a dedicated virtual environment):

```bash
cd mujoco
python tools/gpu_kick.py 2048 0 --check 64             # Benchmark 2,048 parallel kicks + CPU parity check
python tools/gpu_search.py kick 0 -j 8                 # Global GPU kick search (49k+ candidates)
python tools/gpu_refine.py kick kick_right.json -j 8   # Population-based robust GPU refinement
```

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

---

## Documentation

| Document | Contents |
|---|---|
| [`docs/ROBOT_SPECIFICATION.md`](docs/ROBOT_SPECIFICATION.md) | REP-103 frames, SolidWorks mass/inertia tables, joint limits, foot contact geometry, and hardware updates |
| [`docs/SIMULATION_COMPARISON.md`](docs/SIMULATION_COMPARISON.md) | Throughput benchmarks (Laptop CPU vs. RTX 4050 GPU vs. Cloud Xeon), float32/float64 parity, and GPU tuning analysis |
| [`docs/ELECTRONICS.md`](docs/ELECTRONICS.md) | Carrier board (`Humanoid_vA_BuckModules` Rev A) power tree, GPIO/I²C map, 22 kΩ/100 kΩ wiper divider fix, and power-up checklist |
| [`docs/VISION_AND_FIRMWARE.md`](docs/VISION_AND_FIRMWARE.md) | ArUco field setup, multi-team UDP state server, move primitive specs, ESP32 firmware architecture, and calibration guide |
| [`mujoco/results/README.md`](mujoco/results/README.md) | Raw GPU search and robust refinement run logs |

---

## Repository Layout

```text
Humanoid-Kicker-Sim/
├── cad/                              # Full mated SolidWorks STEP assembly
├── docs/                             # Engineering specs, benchmarks, hardware guides, and media
│   └── media/                        # CAD renders (front/side/back/iso) and simulation videos/GIFs
├── firmware/
│   └── humanoid_kicker_esp32/        # Zero-dependency ESP32 sketch (PCA9685, ADS1115, MPU-6050, UDP)
├── mujoco/
│   ├── model/                        # CAD-derived CSVs, payloads.csv, kicker.xml, vision_scene.xml
│   ├── results/                      # Saved GPU search & refinement outputs
│   ├── tools/                        # MJCF generator, CPU/GPU search & refinement, robustness, exporters
│   └── *.json                        # Tuned primitives (kick_right, walk, walk_cl, turn, nudge, settle)
├── src/humanoid_kicker/              # ROS 2 Jazzy + Gazebo Harmonic package (URDF, meshes, launch, trajectories)
├── tools/dev/                        # Gazebo URDF generation utilities
└── vision/
    ├── field_vision/                 # Overhead ArUco tracker, planner, referee, UDP link & state server
    └── sim/                          # Closed-loop MuJoCo field camera test harness
```

---

## Open Mechanical & Integration Items

- [ ] **Battery Holder CAD:** Model the 2S 18650 holder on the right chest/hip and update `mujoco/model/payloads.csv` with its exact CoM.
- [ ] **Carrier Board Mass Budget:** Weigh the assembled carrier board, buck converters, and harness (expected 100–150 g vs. current 0–60 g robustness margin), add to CAD, and re-run `refine_kick.py` and `robustness.py`.
- [ ] **Camera Bracket Removal:** Remove `Part1-1` from the torso CAD and re-export `mass_properties.csv`.
- [ ] **Competition Ball Spec:** Finalize exact competition ball diameter and mass.
- [ ] **Future Revision (12-DOF):** Utilize spare channels `CH5` / `CH11` on the carrier board to add hip-roll servos for statically stable walking and kicking.
