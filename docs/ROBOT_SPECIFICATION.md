# Humanoid Kicker Robot — Simulation-Ready CAD & Physics Specification

## 1. Overview & Unified Coordinate Convention

- **Total Robot Mass**: `1.871736 kg` (`1.872 kg` across 11 rigid links / 59 CAD components / 18 unique parts)
- **World Center of Mass (zero pose)**: `(0.01247, -0.00000, 0.21044) m`
- **Degrees of Freedom**: `10` revolute pitch joints (`10x TowerPro MG995` servos), all aligned with `+Y`.
- **Coordinate Frame (REP-103, strict SI: meters, kg, rad, rad/s, N·m, kg·m²)**:
  - `+X`: Forward (toes point `+X`, front camera faces `+X`)
  - `+Y`: Robot's anatomical **Left** (`+X_cad`)
  - `+Z`: Up (`+Y_cad`; ground plane at bottom of both feet `Z = 0.0000 m`)
  - Transform from SolidWorks native assembly `(x_c, y_c, z_c)` to REP-103: `x_r = z_c`, `y_r = x_c`, `z_r = y_c` (`det(R) = +1`).
  - **Important CAD Naming Cross-Reference**: Original SolidWorks filenames `*_R` / `*_L` were named from the front-viewer perspective (`+X_cad` = robot anatomical Left = `*_l` in URDF; `-X_cad` = robot anatomical Right = `*_r` in URDF).

## 2. Package Contents

| Deliverable | Path | Description |
|---|---|---|
| Full Mated STEP | `Humanoid_Kicker_Assembly.STEP` | STEP AP214 with all 11 rigid link sub-assemblies and appearances (also copied to `exports/Humanoid_Kicker_Assembly.STEP`) |
| SolidWorks Mated Assembly | `cad/Humanoid_Kicker_Mated.SLDASM` | Self-contained SolidWorks assembly with 10 1-DOF revolute mates (`20/20` mates, 0 errors) and 11 rigid sub-assemblies (`cad/<link>.SLDASM`) |
| Visual STL Meshes | `meshes/visual_stl/<link>.stl` | 11 binary STLs in **meters**, origin on each link's parent joint axis |
| Colored Visual OBJ/MTL | `meshes/visual_obj/<link>.obj`, `.mtl` | 11 colored Wavefront OBJs in **meters** (`6061-T6`, `MG995`, `25T Red Horn`, `Standoff`) |
| Simplified Collision Meshes | `meshes/collision/<link>_collision.stl` | 11 watertight convex-hull STLs in **meters** (`torso` uses 13-component convex hull union to preserve hip clearance) |
| Mass Properties | `mass_properties.json`, `mass_properties.csv` | Mass, CoM (link & world), and inertia tensor about CoM in URDF `-∫ r_i r_j dm` convention |
| Joint Table | `joints.json`, `joints.csv` | Parent/child, axis, parent & world position, angle/velocity/torque limits, actuator |
| Sensors & Foot Contacts | `sensors_and_feet.json` | Front camera (`Part1-1`), virtual IMU (`chest-1`), left/right foot contact planes & corners |
| Robot Description | `humanoid_kicker.urdf` | Complete URDF combining all 11 links, meshes, inertials, 10 revolute joints, and sensor/sole frames |

## 3. Assigned Materials

| Part Category | SolidWorks Material | Density (kg/m³) | Notes |
|---|---|---|---|
| Sheet-metal brackets, plates, horns, standoffs (16 parts) | `6061-T6 (SS)` | `2700.0` | `Servo_Horn_25T`, `Standoff_54mm`, `Standoff_30_5mm` assigned & saved |
| Front camera mount (`Part1.SLDPRT`) | `6063-T6, Rod (SS)` | `2700.0` | Pre-assigned in CAD |
| Servos (`MG995_Servo.SLDPRT`, 10 instances) | `MG995_Servo_Assembly` (`HumanoidKickerMaterials.sldmat`) | `1782.04` | Calibrated to TowerPro MG995 `55.00 g` (`0.05500 kg`) over CAD volume `30,863.52 mm³` |

## 4. Rigid Links, Meshes & Mass Properties (SolidWorks `MassProperty2`)

| Link | Parts | Vis Tris | Col Tris | Mass (kg) | CoM in Link Frame `(x, y, z)` m | `Ixx, Iyy, Izz` (kg·m²) | `Ixy, Ixz, Iyz` (kg·m²) |
|---|---:|---:|---:|---:|---|---|---|
| `torso` | 13 | 21116 | 1590 | `1.046963` | `(+0.01758, +0.00000, +0.08902)` | `(7.195e-03, 5.539e-03, 3.546e-03)` | `(-1.22e-08, -1.38e-04, -3.66e-08)` |
| `thigh_l` | 8 | 8225 | 328 | `0.111320` | `(-0.00000, -0.00089, -0.05463)` | `(1.266e-04, 1.048e-04, 3.332e-05)` | `(7.24e-10, -1.49e-09, -9.29e-07)` |
| `thigh_r` | 8 | 8225 | 376 | `0.111320` | `(+0.00000, +0.00089, -0.05463)` | `(1.266e-04, 1.048e-04, 3.332e-05)` | `(7.22e-10, 1.49e-09, 9.29e-07)` |
| `shin_l` | 6 | 7381 | 290 | `0.058308` | `(+0.00000, +0.00254, -0.04250)` | `(9.814e-05, 6.117e-05, 4.322e-05)` | `(2.11e-13, 1.89e-12, -5.02e-12)` |
| `shin_r` | 6 | 7381 | 290 | `0.058308` | `(+0.00000, -0.00254, -0.04250)` | `(9.814e-05, 6.117e-05, 4.322e-05)` | `(-7.48e-14, 1.89e-12, 1.78e-12)` |
| `foot_l` | 4 | 4261 | 224 | `0.139869` | `(+0.01107, -0.00033, -0.01120)` | `(5.588e-05, 8.894e-05, 1.015e-04)` | `(-3.02e-06, 3.25e-06, -1.16e-06)` |
| `foot_r` | 4 | 4261 | 222 | `0.139869` | `(+0.01107, +0.00028, -0.01120)` | `(5.588e-05, 8.894e-05, 1.016e-04)` | `(2.69e-06, 3.25e-06, 1.07e-06)` |
| `upper_arm_l` | 3 | 4340 | 332 | `0.078848` | `(+0.00003, +0.01441, -0.06151)` | `(7.322e-05, 6.856e-05, 1.146e-05)` | `(-2.27e-09, 2.31e-08, 5.00e-06)` |
| `upper_arm_r` | 3 | 4340 | 330 | `0.078848` | `(+0.00003, -0.01442, -0.06151)` | `(7.322e-05, 6.856e-05, 1.146e-05)` | `(6.20e-10, 4.47e-09, -5.00e-06)` |
| `forearm_l` | 2 | 3401 | 292 | `0.024042` | `(+0.00002, +0.00507, -0.03727)` | `(2.654e-05, 2.803e-05, 1.585e-06)` | `(-1.38e-10, 8.95e-09, 3.86e-07)` |
| `forearm_r` | 2 | 3401 | 302 | `0.024042` | `(+0.00000, -0.00507, -0.03727)` | `(2.654e-05, 2.803e-05, 1.585e-06)` | `(4.62e-14, 1.09e-12, -3.86e-07)` |

## 5. Joint Table (10 Revolute Pitch Joints, `axis = [0, 1, 0]`)

> **Actuator**: `TowerPro MG995` — Nominal `6.0 V`: `0.981 N·m` (`10 kg·cm`) stall torque, `6.545 rad/s` (`0.16 s/60°`) no-load speed. (`4.8 V`: `0.834 N·m`, `5.236 rad/s`).

| Joint | Parent → Child | Origin in Parent `(x, y, z)` m | World `(x, y, z)` m | Limits (rad) | Limits (deg) | Vel (rad/s) | Torque (N·m) |
|---|---|---|---|---|---|---|---|
| `hip_pitch_l` | `torso` → `thigh_l` | `(+0.00000, +0.05100, +0.00000)` | `(+0.00000, +0.05100, +0.19500)` | `[-1.5708, +1.0472]` | `[-90°, +60°]` | `6.545` | `0.981` |
| `hip_pitch_r` | `torso` → `thigh_r` | `(+0.00000, -0.05100, +0.00000)` | `(+0.00000, -0.05100, +0.19500)` | `[-1.5708, +1.0472]` | `[-90°, +60°]` | `6.545` | `0.981` |
| `knee_pitch_l` | `thigh_l` → `shin_l` | `(+0.00000, +0.00000, -0.08500)` | `(+0.00000, +0.05100, +0.11000)` | `[+0.0000, +1.5708]` | `[+0°, +90°]` | `6.545` | `0.981` |
| `knee_pitch_r` | `thigh_r` → `shin_r` | `(+0.00000, +0.00000, -0.08500)` | `(+0.00000, -0.05100, +0.11000)` | `[+0.0000, +1.5708]` | `[+0°, +90°]` | `6.545` | `0.981` |
| `ankle_pitch_l` | `shin_l` → `foot_l` | `(+0.00000, +0.00000, -0.08500)` | `(+0.00000, +0.05100, +0.02500)` | `[-0.7854, +0.7854]` | `[-45°, +45°]` | `6.545` | `0.981` |
| `ankle_pitch_r` | `shin_r` → `foot_r` | `(+0.00000, +0.00000, -0.08500)` | `(+0.00000, -0.05100, +0.02500)` | `[-0.7854, +0.7854]` | `[-45°, +45°]` | `6.545` | `0.981` |
| `shoulder_pitch_l` | `torso` → `upper_arm_l` | `(+0.00891, +0.09664, +0.14100)` | `(+0.00891, +0.09664, +0.33600)` | `[-1.5708, +1.5708]` | `[-90°, +90°]` | `6.545` | `0.981` |
| `shoulder_pitch_r` | `torso` → `upper_arm_r` | `(+0.00891, -0.09664, +0.14100)` | `(+0.00891, -0.09664, +0.33600)` | `[-1.5708, +1.5708]` | `[-90°, +90°]` | `6.545` | `0.981` |
| `elbow_pitch_l` | `upper_arm_l` → `forearm_l` | `(+0.00003, +0.03840, -0.08535)` | `(+0.00894, +0.13504, +0.25065)` | `[-1.5708, +0.1745]` | `[-90°, +10°]` | `6.545` | `0.981` |
| `elbow_pitch_r` | `upper_arm_r` → `forearm_r` | `(+0.00003, -0.03840, -0.08535)` | `(+0.00894, -0.13504, +0.25065)` | `[-1.5708, +0.1745]` | `[-90°, +10°]` | `6.545` | `0.981` |

## 6. Sensors & Foot Contact Surfaces

### Sensors
- **Front Camera (`camera_frame` on `torso` / `Part1-1`)**: Ø9.0 mm lens hole center at `(+0.056263, +0.000000, +0.219923) m` in `torso` (`(+0.056263, +0.000000, +0.414923) m` world), optical axis `+X_ros` (`camera_optical_frame` `rpy = [-π/2, 0, -π/2]`). Tilt slot pivot radius `0.01219 m` at `z_world = 0.385866 m`.
- **IMU (`imu_frame` on `torso` — recommended virtual placement)**: No dedicated IMU part is modeled in CAD; placed at `(+0.019260, 0.000000, +0.026000) m` in `torso` (`(+0.019260, 0.000000, +0.221000) m` world), centered on the inner floor of `chest-1` directly above `Pelvis_Plate-2`, `rpy = [0, 0, 0]`.

### Foot Contact Surfaces (`foot_l` / `foot_r`)
- **Dimensions**: `0.1050 m (X) × 0.0660 m (Y) × 0.0030 m (Z)`, corner fillet `R = 0.0080 m`, measured CAD bottom face area = `0.006737 m²` (`6736.79 mm²`).
- **Sole Plane & Normal**: `z = -0.0250 m` in each foot frame (`Z = 0.0000 m` world), outward normal `(0, 0, -1)`.
- **Sole Center**: `(+0.0145, 0.0000, -0.0250) m` in foot frame (`(+0.0145, +0.0510, 0.0000) m` world for `foot_l`; `(+0.0145, -0.0510, 0.0000) m` world for `foot_r`).
- **Bounding Box Corners (Foot Frame)**: `x ∈ [-0.0380, +0.0670] m`, `y ∈ [-0.0330, +0.0330] m`, `z = -0.0250 m`.
- **Fillet-Inset 4-Point Contact Polygon (Foot Frame)**: `(+0.0590, ±0.0250, -0.0250) m` and `(-0.0300, ±0.0250, -0.0250) m`.

## 7. Updates after the CAD package (Dec 5, 2026)

- **Battery:** 2x 18650 Li-ion cells, 110 g total with holder and wires, inside the chest on the right (kicking) side, standing on the floor above `Pelvis_Plate-2`. Not in the CAD yet. Sim estimate: centre at `(+0.019, -0.025, +0.067) m` in `torso`, box 22 x 42 x 78 mm (`mujoco/model/payloads.csv`). Total robot mass with battery: 1.982 kg.
- **Servos:** TowerPro **MG996R** 180° (replaces MG995 in section 5), 55 g. At 6 V: 1.079 N·m (11 kg·cm) stall, 7.48 rad/s (0.14 s/60°). At 4.8 V: 0.92 N·m, 6.16 rad/s. Each servo has a 4th wire soldered to the potentiometer wiper for joint-angle feedback to the ESP32 ADC. Joint limits in the URDF and `joints.csv` now use 1.079 N·m and 7.48 rad/s.
- **No onboard camera:** vision runs from cameras on the playground, processed on an off-board laptop. `camera_frame` / `camera_optical_frame` were removed from the URDF. The camera mount (`Part1-1`) is still in the torso mass properties until removed in CAD. Section 6's camera entry is kept for reference only.
