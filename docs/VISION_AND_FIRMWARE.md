# Overhead Field Vision & ESP32 Firmware Guide

Because the robot carries no onboard camera, localization and tactical planning run on an off-board laptop using an overhead USB webcam and ArUco fiducial markers. High-level motion primitives are sent over Wi-Fi (UDP) to the ESP32, which executes pre-tuned MuJoCo keyframe trajectories.

---

## 1. Field & Overhead Camera Setup

- **Field:** Printed soccer mat (`2.362 × 1.143 m`) enclosed by 20 cm perimeter walls. There are no physical goal boxes—a goal is scored when the tennis ball touches an end wall inside the centered 56 cm goal width.
- **Corner Markers:** Four 10.0 cm ArUco markers (`DICT_4X4_50`, IDs `0–3`) placed flat inside the green strips behind the goal lines (centers 12 cm from the end edge, 11 cm from the side edge; configured in [`vision/field_vision/config.py`](../vision/field_vision/config.py)). Generate printable PDFs at 100% scale:
  ```bash
  cd vision
  python -m field_vision.make_markers
  ```
- **Robot Markers:** 6.0 cm ArUco markers mounted flat on top of the chest (camera bracket removed) with the top edge facing forward:
  - ID `10`: Primary robot
  - ID `11`: Secondary teammate
  - IDs `20`, `21`: Opponents
- **Camera:** 70° USB webcam (AUKEY) mounted ~2.0 m directly above field center (long axis aligned with the field). A GXIVISION stereo camera also works at ~1.5 m using the left lens (`--dual-left`, `CAMERA_HFOV = 90`). Exact mounting height is not critical—the laptop solves the camera extrinsics from the four corner markers at startup—but the stand must be rigid.
- **Shared Multi-Team Broadcast:** [`vision/field_vision/state_server.py`](../vision/field_vision/state_server.py) lets a single overhead camera serve all teams by broadcasting ball position, all robot poses, and score as JSON over UDP port `4211`.

---

## 2. Running the Vision Pipeline

Install dependencies from [`vision/requirements.txt`](../vision/requirements.txt), calibrate the lens once, and launch:

```bash
cd vision
pip install -r requirements.txt

# 1. One-time lens calibration -> camera.yml
python -m field_vision.calibrate_camera --camera 0

# 2. Dry run (tracking + visualization only, no robot commands)
python -m field_vision.main --camera 0 --calib camera.yml --dry-run

# 3. Live autonomous play over Wi-Fi UDP
python -m field_vision.main --camera 0 --calib camera.yml --robot 192.168.4.1
```

### Closed-Loop Vision Simulation (MuJoCo)

You can test the full overhead-camera tracker and planner inside MuJoCo before deploying to hardware:

```bash
python3 vision/sim/build_scene.py          # Build field + overhead camera scene
MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/static_check.py
MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/sim_test.py 5 200
```

---

## 3. Motion Primitive Protocol

The laptop sends one discrete move command at a time. Every primitive begins and ends in the `READY` crouch, making arbitrary move chaining safe. When the ESP32 finishes a move, it replies `DONE`, and the planner evaluates the updated field state.

| Command | Behavior | Measured Displacement (MuJoCo) |
|---|---|---|
| `READY` | Transition to balanced ready crouch | — |
| `WALK 2` / `4` / `6` | Multi-step forward gait | 9 / 15 / 22 cm (<1 cm spread) |
| `STEP` | Short forward adjustment step | 4.4 cm |
| `TURN_L n` / `TURN_R n` | In-place turn (`n` = 1, 2, 3) | 55° / 109° / 161° (<2° spread) |
| `NUDGE_L` / `NUDGE_R` | Fine heading adjustment | ~12° |
| `KICK` | Dynamic right-foot kick | Ball 2.4–2.6 m (~4.5° left of heading) |
| `CELEBRATE` | Forward fist pumps with knee bobs | — |
| `STOP` / `LIMP` | Freeze targets / disable PCA9685 `OE` | — |
| `RAW 1` | Stream wiper millivolts at the ADC for calibration | — |

### Telemetry

- **`TEL` (20 Hz):** Filtered potentiometer wiper angles for all 10 joints.
- **`STAT` (1 Hz):** `STAT <ms> vbat=<V> tilt=<deg> limp=<0|1> lowbat=<0|1>` (stored in `EspLink.status` by [`vision/field_vision/link.py`](../vision/field_vision/link.py)).
- **`ERR`:** Returned if a move is requested while the PCA9685 is missing or a wiper reads outside its valid range, or if the battery is below 9.9 V.

---

## 4. ESP32 Firmware & Calibration

Source: [`firmware/humanoid_kicker_esp32/`](../firmware/humanoid_kicker_esp32/)  
Target: Arduino IDE, **ESP32 Core 3.x**, board `NodeMCU-32S` or `ESP32 Dev Module`.

The firmware has **zero external library dependencies**—it drives the PCA9685 and ADXL345 directly over `Wire` and reads the wipers through two 74HC4051 muxes with the ESP32 ADC. By default, the ESP32 creates its own Wi-Fi access point (`KICKER-10`, IP `192.168.4.1`) unless `WIFI_SSID` is configured in `config.h`.

### Bench Test First

Flash [`firmware/humanoid_board_test/`](../firmware/humanoid_board_test/) before the main firmware on a new or repaired board (same board setting, Serial Monitor at 115200 baud, line ending "Newline").

- **Automatic test (no servo moves, works on USB power):** I²C lines, PCA9685 register read-back, `OE` pull-up level, ADXL345, battery divider, both 74HC4051 muxes (every input, the 100 kΩ resistors and the select lines, using the ESP32 internal pull-up) and Wi-Fi. Each line is `PASS`, `WARN` or `FAIL` with the parts to check.
- **Servo commands (battery needed):** `t<n>` moves channel `n` by about ±13° around its present position and checks that its own wiper follows; `t` does every channel that has a wiper signal; `s<n> <us>` holds a pulse width; `v` is a live view; `x` switches all outputs off.

### Regenerating `moves.h` from MuJoCo

Whenever motion primitives are re-tuned in MuJoCo, regenerate the firmware keyframe header:

```bash
python mujoco/tools/export_moves.py
```

### Safe Boot Behavior

At boot, PCA9685 `OE` is held HIGH (servos limp). On the first valid command, the firmware reads all 10 wiper ADCs, initializes the servo targets to the robot's current physical angles, and only then pulls `OE` LOW—preventing violent startup snaps.

### Hardware Calibration Procedure

1. **PCA9685 Oscillator Trim:** Measure the PWM frame rate on any servo signal pin with a multimeter (Hz mode) and set `PCA_OSC_HZ = Hz × 4096 × 122` in `config.h` (the internal oscillator varies by up to ±8%).
2. **Servo Zero, Direction & Wiper:** Flash [`firmware/humanoid_servo_zero/`](../firmware/humanoid_servo_zero/), after copying `wifi_secrets.example.h` to `wifi_secrets.h` with the network name and password. Then run `python pc_server/zero_server.py` on a PC: it joins the same network, finds the board and opens the page. Set each joint at the CAD zero pose (standing straight), check its direction and measure its wiper. Do step 1 first: the zeros are only valid for the `PCA_OSC_HZ` they were set with, and the value must be the same in both sketches.
3. **Transfer:** Paste the lines from the bottom of that page over `SERVO_CENTER_US`, `SERVO_DIR`, `WIPER_MV_AT_0` and `WIPER_MV_AT_HALF` in `config.h`, then flash the main firmware.
4. **Battery Divider Calibration:** Adjust `VBAT_CAL` against a multimeter measurement of the 3S pack.
5. **Fall-Stop Protection (Optional):** Confirm `tilt` in `STAT` reads ~0° while standing upright (adjust `IMU_UP_AXIS` / `IMU_UP_SIGN` if needed), then enable `FALL_STOP 1` to automatically go limp after 150 ms past 55° of tilt.

> **Verification Note:** The Rev B firmware and the board test compile and link for `NodeMCU-32S` on ESP32 cores 3.3.11 and 4.0.0, and both were run against a simulated board (2026-12-23). Neither has run on hardware yet. Complete the I²C scan and calibration steps on the physical robot.

---

## 5. Closed-Loop Simulation Benchmarks

| Metric | Result | Notes |
|---|---|---|
| Overhead Tracking Accuracy | <1 mm pos, <1° yaw (robot); <5 mm (ball) | Rendered overhead camera; expect a few mm / 1–2° on physical hardware |
| Random Move Chaining (`seq_test.py`) | **0 falls** in 48 × 8-move sequences | Retuned for `READY`-to-`READY` transitions |
| Kick Sweet Spot (`kick_window.py`) | 10–14 cm ahead, 3–7 cm right of torso | Ball travels 2.4–2.6 m, ~4.5° left of heading |
| Full Autonomous Loop (`sim_test.py`) | **48 / 60 goals**, 2 falls, ~15 moves/goal (seeds 0–59, MuJoCo 4.1.0) | Most misses occurred when the ball pinned within 20 cm of a side wall |
| Wall Clearance Rules | >20 cm side clearance for turns; >26 cm left clearance for kicks | Enforced by `planner.py` to prevent arm-wall contact falls |
