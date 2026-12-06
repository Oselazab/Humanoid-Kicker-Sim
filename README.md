# Humanoid Kicker – Simulation

Simulation of the 10-DOF humanoid kicker (1.98 kg with battery, 10x MG996R) built from the
mechanical team's CAD package, with a tuned right-foot kick.

- **Battery:** 2x 18650 cells (110 g with holder and wires) inside the chest on the
  right (kicking) side, standing on the floor above the pelvis plate (centre at
  x 19, y −25, z 67 mm in the torso frame). Two cells in series give 7.4–8.4 V, above the MG996R's
  rated 4.8–6.6 V, so the servos run from buck converters on the carrier board (see Electronics; the model
  assumes 6 V). The pack isn't in the CAD yet, so it lives in `mujoco/model/payloads.csv` and both the
  MuJoCo and Gazebo models read it from there. The position is an estimate.
- **Servos:** TowerPro MG996R 180°, each with a 4th wire soldered to the pot wiper so the
  ESP32 can read the real joint angle. Modelled at 6 V: 1.08 N·m stall (11 kg·cm),
  7.48 rad/s no-load (0.14 s/60°). MuJoCo has a `<joint>_pos` sensor per joint for the
  wiper reading. In Gazebo the `position` state interface plays the same role.
- **No onboard camera.** Vision comes from cameras on the field, processed on an
  off-board laptop. The camera frames were removed from the URDF. The CAD torso
  mass still includes the camera mount bracket until it is removed and re-exported.

- **MuJoCo** (`mujoco/`) – physics model generated from the CAD mass/joint tables,
  used to tune the kick. Runs anywhere with `pip install mujoco`.
- **ROS 2 Jazzy + Gazebo Harmonic** (`src/humanoid_kicker/`) – the same robot with
  `gz_ros2_control`, a ball on a field, and a node that replays the tuned kick.

## Result (MuJoCo)

| | |
|---|---|
| Ball (tennis-ball size, 65 mm, 57 g) | 1.51 m/s off the foot, rolls ~2.0 m, 8° off straight |
| Robot | stays up; ends turned ~5°, support foot slides ~7 cm |
| Robustness (64 random runs: ball ±1 cm, floor friction 0.5–1.0, servo stiffness ±20 %, torque −15 %, battery moved ±1.5 cm, +0–60 g for the ESP32 board and wiring) | stays up in 63/64; median ball distance 1.94 m |

### Walk, shoot, celebrate (`mujoco/tools/show.py`)

Video: [docs/media/walk_kick_celebrate.mp4](docs/media/walk_kick_celebrate.mp4)

| | |
|---|---|
| Walk | 10 steps, ~4.8 cm per step, ~0.3 s per step (~0.16 m/s), straight (drift < 3 cm) |
| Kick after the walk | ball 0.84 m/s, rolls ~2.6 m; robot stays up |
| Celebration | fist pumps with knee bobs, then back to standing |

The walk is the same trick as the kick. A fast swing of one leg with the knee lifted
rocks the body onto that side, the foot lands ahead, and bringing both hips back to
the crouch carries the torso forward. The kick is retuned for the state the robot is
in after walking (`kick_after_walk.json`). In the video the ball is placed where the walk
ends. On the real robot the field cameras would decide how many steps to take.

The shoulders only pitch to ±90°, so the arms can't go overhead. The celebration uses
forward fist pumps instead.

**Running is not possible with this build.** A run needs a moment in every step
with both feet off the ground. That takes a fast push-off well above body weight from
one leg, and the MG996R's 7.5 rad/s top speed and the lack of hip roll rule it out.
A faster walk may be possible by re-tuning `walk.json` for speed.

### How the kick works with pitch-only joints

All 10 joints pitch about Y, so the robot cannot shift its weight sideways over
one foot. The tuned kick uses this instead: the robot crouches, swings the right
leg back, then whips it forward. The swing makes the body rock about 14° onto the
kicking side, the right foot leaves the ground for about 0.3 s, hits the
ball, and lands. That makes it a dynamic kick that depends on timing. Adding
a hip roll servo on each leg would allow a slower, statically stable kick.

## Layout

```
cad/                     STEP assembly from the mechanical team
docs/                    their spec sheet (with our updates), sensor/foot data, renders
mujoco/
  model/kicker.xml       generated scene (robot + field + ball)
  model/*.csv            CAD mass properties and joint table (the source of truth)
  kick_right.json        tuned kick keyframe parameters
  tools/gen_mjcf.py      CSVs -> kicker.xml
  tools/kick.py          keyframe player (MG996R speed limit) + one run
  model/payloads.csv     parts not in the CAD (battery pack): mass, position, size
  tools/search_kick.py   global random search for a kick
  tools/refine_kick.py   robust local tuning (averaged over model errors), used for kick_right.json
  tools/robustness.py    re-run under random model errors
  walk.json              tuned gait parameters
  kick_after_walk.json   kick tuned for the stance after walking
  tools/gait.py          walking gait (keyframes) + one run
  tools/search_gait.py, tools/refine_gait.py   gait tuning
  tools/refine_show_kick.py  tunes kick_after_walk.json
  tools/show.py          walk -> kick -> celebrate (run, video, export)
  tools/render.py        optional video of the kick
  tools/export_trajectory.py  kick -> joint trajectory for ROS/hardware
src/humanoid_kicker/     ROS 2 package
  urdf/humanoid_kicker.urdf         CAD URDF (mesh paths fixed)
  urdf/humanoid_kicker_gazebo.urdf  + ros2_control, IMU, foot friction (generated)
  trajectories/kick_right.json      the kick, 10 ms joint samples
  trajectories/walk_kick_celebrate.json  the full show, 10 ms joint samples
  launch/gazebo.launch.py, launch/display.launch.py, scripts/play_kick
tools/dev/gen_gazebo_urdf.py
vision/field_vision/      laptop side: camera -> robot pose + ball -> next move -> Wi-Fi
  config.py               field, markers, camera (the agreed setup), edit to match reality
  tracker.py, geometry.py ArUco field calibration, robot pose, ball detection
  planner.py              approach / align / kick decisions (move sizes measured in MuJoCo)
  referee.py              goal = ball touching an end wall inside the 56 cm goal width
  link.py, main.py        UDP link to the ESP32 and the main loop
  state_server.py         one camera for every team: broadcasts ball + all robots
  make_markers.py, calibrate_camera.py
vision/sim/               MuJoCo field with the overhead camera, tracking and closed-loop tests
firmware/humanoid_kicker_esp32/  ESP32 sketch for the carrier board: UDP commands, stored moves, PCA9685 servos, ADS1115 wiper telemetry
mujoco/
  walk_cl.json, turn.json, nudge.json, settle.json   moves tuned to chain in any order
  tools/moves.py          the move set (READY, WALK n, STEP, TURN_L/R n, NUDGE_L/R, KICK, CELEBRATE)
  tools/tune_primitives.py, seq_test.py, measure_moves.py, kick_window.py, export_moves.py
```

## MuJoCo

```bash
cd mujoco
pip install mujoco
python3 tools/kick.py                         # run the tuned kick, print metrics
python3 -m mujoco.viewer --mjcf model/kicker.xml   # look at the model
python3 tools/render.py kick.mp4              # video (headless: prefix with xvfb-run -a and MUJOCO_GL=glfw)
python3 tools/refine_kick.py kick_right.json 150   # re-tune after a mass change (~3 min), paste the printed result into kick_right.json
python3 tools/robustness.py kick_right.json 64
python3 tools/export_trajectory.py kick_right.json ../src/humanoid_kicker/trajectories/kick_right.json
```

The search, refine and tuning tools run their trials in parallel. Add `-j N` to choose
how many cores (default: every logical core; `-j 1` runs in one process). The same seed
gives the same result for any N. `python3 tools/bench.py 384 0 1,8,all` times a fixed
batch of kick trials at each setting and checks the results match.

`tools/gpu_kick.py` runs the same kick trials on an NVIDIA GPU with MuJoCo Warp
(`pip install mujoco-warp`, best in its own virtual environment), thousands at once.
`python tools/gpu_kick.py 2048 0` times a batch, and `--check 64` compares trials with the
CPU. The GPU works in 32-bit floats, so results are close to the CPU's but not identical.
Use the GPU to screen candidates, then confirm the winner with `tools/kick.py` on the CPU.
`tools/gpu_search.py kick|gait` runs the random searches with tens of thousands of candidates,
and `tools/gpu_refine.py kick|gait start.json` runs the robust tuning (model variations for the
kick, 6 to 12 steps for the walk) a whole population at a time. Both re-check their best on the
CPU. Runs and findings are in `mujoco/results/README.md`; the full laptop vs GPU vs cloud comparison is in `docs/SIMULATION_COMPARISON.md`.

### Bigger GPU runs on Colab or Kaggle

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)
[![Open in Kaggle](https://kaggle.com/static/images/open-in-kaggle.svg)](https://kaggle.com/kernels/welcome?src=https://github.com/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)

`notebooks/gpu_tuning.ipynb` clones this repo, installs MuJoCo and MuJoCo Warp, and runs
`gpu_refine.py`, `gpu_search.py` or the GPU benchmark on a cloud GPU. Pick the run and its
size in the options cell. Colab: Runtime → Change runtime type → GPU. Kaggle: Accelerator →
GPU T4 x2 and Internet → on. Results are zipped for download at the end.
Stricter scoring options: `gpu_refine.py kick ... --variants 64` (each kick on 64 model
variations) and `gpu_refine.py gait ... --objective speed` (walk scored on m/s and drift).

The servo is modelled as a position actuator: 6 N·m/rad stiffness, 0.08 N·m·s/rad
damping, ±1.079 N·m torque limit, commands rate-limited to 7.48 rad/s,
0.0015 kg·m² reflected rotor inertia. The stiffness and inertia are estimates.
The wiper wire makes measuring them easy: command a step on one servo under load,
log the wiper angle on the ESP32, and fit the response.

## Electronics: carrier board (Humanoid_vA_BuckModules Rev A)

The ESP32 (NodeMCU-32S, 38-pin) plugs into a 70 × 100 mm carrier board in the chest.
Servo PWM comes from a PCA9685 breakout and the 10 wipers are read by three ADS1115
16-bit ADCs, all on one I²C bus, so the ESP32's own ADC is only used for the battery.

### ESP32 pins

| GPIO | Use |
|---|---|
| 21 / 22 | I²C SDA / SCL (2.2 kΩ pull-ups on the board) |
| 4 | PCA9685 OE, active LOW. The board's 10 kΩ pull-up keeps the servos off at boot; the firmware pulls it LOW only after the first targets are loaded |
| 34 | Battery sense, 47 kΩ / 12 kΩ divider (Vbat = Vpin × 4.917) |
| 2 | Blue status LED |

I²C addresses: PCA9685 0x40, ADS1115 0x48 (ADDR→GND), 0x49 (ADDR→3V3), 0x4A (ADDR→SDA),
MPU-6050 0x68. The sketch prints which of them it found on the serial monitor at boot.

### Servo channels

Board channel n is servo header J_SRVn, PCA9685 output n and ADS1115 #(n/4) input A(n%4).
Bank A (Buck A) feeds CH0–5 and bank B (Buck B) feeds CH6–11. Each side of the robot is on
its own bank, so in a right-foot kick the standing leg and the kicking leg draw from
different bucks.

| Ch | Bank | Joint | Wiper ADC | | Ch | Bank | Joint | Wiper ADC |
|---|---|---|---|---|---|---|---|---|
| 0 | A | hip L | 0x48 A0 | | 6 | B | hip R | 0x49 A2 |
| 1 | A | knee L | 0x48 A1 | | 7 | B | knee R | 0x49 A3 |
| 2 | A | ankle L | 0x48 A2 | | 8 | B | ankle R | 0x4A A0 |
| 3 | A | shoulder L | 0x48 A3 | | 9 | B | shoulder R | 0x4A A1 |
| 4 | A | elbow L | 0x49 A0 | | 10 | B | elbow R | 0x4A A2 |
| 5 | A | spare | 0x49 A1 | | 11 | B | spare | 0x4A A3 |

The map lives in `JOINT_CH` in `firmware/humanoid_kicker_esp32/config.h`. The spares
leave room for hip-roll servos later.

Each J_SRVn is a 4-pin header: 1 GND (brown), 2 servo power (red), 3 PWM (orange),
4 wiper. Crimp the three servo wires and the wiper wire into one 4-pin housing per servo
and mark pin 1: a normal 3-pin plug pushed onto pins 2–4 puts servo power on the PWM line.
Leave the PCA9685 module's own V+ screw terminal unconnected; servo power comes from the
board.

### Wiper feedback

- The pot sits between the servo's supply and ground, so the wiper can swing up to the
  servo voltage. Each wiper goes through a divider, a 100 nF filter and a BAT54S clamp
  (−0.3 to 3.6 V) into an ADS1115 input.
- **Fit 22 kΩ (R_FBTn) / 100 kΩ (R_FBBn), not the 2.2 kΩ / 10 kΩ in the board BOM.** The
  MG996R pot (about 5 kΩ) is also the servo's own position sensor; a 12.2 kΩ load pulls the
  wiper down and makes the servo hold a few degrees off. 22k/100k has the same ratio
  (gain 100/122 = 0.820, so the firmware scaling is unchanged), loads the pot with only
  122 kΩ, and the filter corner drops from 883 Hz to about 88 Hz, still far above the
  20 Hz telemetry.
- The ADS1115 runs at ±4.096 V, 860 samples/s, single-shot. The three chips convert in
  parallel, so all 12 channels refresh about every 6 ms. One count is 125 µV at the ADC,
  153 µV at the wiper.
- Bench test of one modified MG996R (Arduino Nano, 5 V supply): the wiper read 1.29 V at
  the 60° command, 1.75 V at 90° and 2.22 V at 120° (15.6 mV/deg, repeatable to about ±1°),
  and 3.5 V at the far end when turned by hand. Scaled to the 5.8 V servo rail (assuming
  the pot is fed from the servo supply, the worst case), the full 0–180° travel is about
  0.4–3.65 V at the wiper, which is 0.33–3.0 V at the ADS1115 through 22k/100k, and the
  hand-turned extreme is 4.06 V → 3.33 V. That is below the 3.6 V clamp, so
  **22k/100k is fine at 5.8 V** and no end of travel reads flat. At 6.0 V with P6KE7.5A
  diodes the extreme rises to about 3.44 V, still under the clamp, but the in-use
  range (0–180°) stays at or below 3.1 V.
- The firmware takes the median of the last 3 samples per wiper (the bench test saw one
  stray 0 reading) and refuses to start moving if a wiper reads outside
  `WIPER_MIN_RAW`–`WIPER_MAX_RAW`, which points to a loose wiper wire.
- Calibrate each servo (pots and horn mounting differ): send `RAW 1`, read the raw count
  at joint angle 0 and at +0.5 rad, and put them in `WIPER_ADC_AT_0` / `WIPER_ADC_AT_HALF`.

### Power

```
2S 18650 pack -> F_MAIN fuse -> Q1 reverse-polarity P-MOSFET -> V_BAT_PROT (7.4-8.4 V)
   |-> Buck A  (5.8 V) -> V_SERVO_A -> CH0-5   (left leg + left arm)
   |-> Buck B  (5.8 V) -> V_SERVO_B -> CH6-11  (right leg + right arm)
   '-> 1 A PTC -> SS34 -> 470 uF -> 5 V buck -> ESP32 5V pin -> 3V3 for the I2C chips
```

- **Set Buck A and Buck B to 5.8 V**, or replace the P6KE6.8A TVS diodes (D_TVS_A/B) with
  **P6KE7.5A**. The 6.8A has a 5.8 V stand-off, so at 6.0 V it starts to leak and heat
  up as the buck trimpot drifts. With P6KE7.5A (6.4 V stand-off) the banks can run at
  6.0 V; the MG996R is rated to 7.2 V, so the diode still protects them. The sim assumes
  6 V (1.079 N·m); at 5.8 V torque is about 1.04 N·m, so rerun
  `mujoco/tools/robustness.py` after any change.
- **Use servo bucks rated 10 A or more** (XL4016 / 300 W class), not LM2596 or mini-360
  modules. An MG996R stalls at about 2.5 A at 6 V, and one bank can see 8–12 A peaks in
  a kick or a stand-up. Trim each buck on the bench before wiring it in.
- For the 5 V logic buck use a low-dropout module (MP1584 or similar): after the SS34
  drop, a pack sagging to 6.4 V under servo load leaves only about 5.9 V for it.
- **Order the board with 2 oz copper.** The 45 mil servo-bank traces carry only about
  3–4 A continuously on 1 oz, and holding the READY crouch loads the knees all the time.
  If the board is already 1 oz, tin the exposed bank traces or run bank power on wire.
- **Check the PCA9685 breakout's OE pin.** Some breakouts tie OE to GND through their own
  resistor. Together with the board's 10 kΩ pull-up that leaves OE at about mid-rail at
  boot, so the servos may twitch before the ESP32 takes over. Remove the breakout's
  pull-down if it has one.
- Use high-drain 18650 cells (20 A or more) and a 10 A fuse in F_MAIN. The firmware stops
  accepting moves below 6.6 V and goes limp below 6.0 V (1 s average from GPIO34), so a
  pack without a BMS is not run flat.
- I²C pull-ups: the breakouts usually carry their own. With the board's 2.2 kΩ as well
  the total is about 1 kΩ; remove the breakout pull-ups or change the board's to 4.7 kΩ.
- First power-up: follow the board guide's checklist (continuity, buck trim off-board,
  bench supply with 1 A limit, then modules, then an I²C scan for 0x40/48/49/4A/68).

## Field camera play (vision/ + firmware/)

### Field and camera (agreed setup)

- Field: the printed soccer mat, 2.362 × 1.143 m, with 20 cm walls on every edge.
  No goal boxes: a goal is the ball touching an end wall between the penalty-box
  side lines (56 cm, centred). Ball: a tennis ball.
- Four 10 cm ArUco markers (DICT_4X4_50, ids 0–3) lie flat inside the mat, in the green
  strips behind the goal lines, centres 12 cm from the end edge and 11 cm from the side
  edge (positions in `vision/field_vision/config.py`). Print them with
  `python -m field_vision.make_markers` at 100 % scale (the black square must be 10.0 cm).
- Robot marker: 6 cm, id 10, flat on the chest top (camera bracket removed), with the
  marker's top edge toward the robot's front. Ids 11 (our second robot), 20 and 21
  (opponents).
- Camera: the 70° USB webcam (AUKEY), 2.0 m above the mat centre, looking straight down,
  long side of the image along the field. If the 70° is diagonal it sees about 63° × 38°,
  which covers the mat plus 3 cm at 1.98 m. The GXIVISION also works at 1.5 m, using
  the left lens only (`--dual-left`, `CAMERA_HFOV = 90`). Exact height doesn't matter: the
  laptop finds the camera pose from the corner markers at start-up. The stand must not
  sway.
- One camera serves every team: `state_server.py` runs on one laptop and broadcasts the
  ball, every robot and the score over Wi-Fi as JSON (UDP port 4211); each team's laptop
  listens and runs its own planner.

### Running it

```bash
cd vision
python -m field_vision.calibrate_camera --camera 0          # once: lens intrinsics -> camera.yml
python -m field_vision.main --camera 0 --calib camera.yml --dry-run    # watch only
python -m field_vision.main --camera 0 --calib camera.yml --robot 192.168.4.1
```

The laptop sends one move at a time; the ESP32 plays it from stored keyframes and says
DONE; the laptop looks again and picks the next move. Moves: `READY`, `WALK n` (2/4/6),
`STEP` (short), `TURN_L/TURN_R n` (about 55° per n), `NUDGE_L/NUDGE_R` (about 12°),
`KICK`, `CELEBRATE`. Every move starts and ends in the READY crouch, so any order is safe.

### Firmware

`firmware/humanoid_kicker_esp32/` (Arduino IDE, ESP32 core 3.x, board "NodeMCU-32S" or
"ESP32 Dev Module"). It needs no extra libraries: the PCA9685, ADS1115 and MPU-6050 are
driven with `Wire` directly. Edit `config.h`: joint-to-channel map, centre pulse and
direction per servo, PCA9685 oscillator trim, wiper calibration, battery limits, Wi-Fi.
`moves.h` is generated from MuJoCo with `python mujoco/tools/export_moves.py`, so the
robot plays the moves that were tested. The robot makes its own access point
(`KICKER-10`, 192.168.4.1) unless `WIFI_SSID` is set.

It starts limp with PCA9685 OE high. The first command reads the wipers, loads them as
the servo targets, and only then enables the outputs, so the robot moves from where the
joints are. `RAW 1` makes the telemetry send raw ADS1115 counts for wiper calibration;
`STOP` freezes, `LIMP` turns the servo outputs off. Besides `TEL` (wiper angles, 20 Hz)
it sends `STAT <ms> vbat=… tilt=… limp=… lowbat=…` once a second; `link.py` keeps the
last one in `EspLink.status`. A move is refused with `ERR` when the PCA9685 or a wiper
ADC is missing or the battery is low. The status LED is solid while the servos are on,
blinks slowly when limp and fast on a low battery or a missing chip.

Calibration on the real robot:
1. PCA9685 clock: measure the frame rate on any servo signal pin (multimeter Hz range)
   and set `PCA_OSC_HZ = Hz × 4096 × 122`. The chip's oscillator varies by about ±8 %,
   which scales every pulse width.
2. `SERVO_CENTER_US` and `SERVO_DIR` per joint, so angle 0 is the CAD zero pose.
3. Wiper counts with `RAW 1` (see Wiper feedback).
4. `VBAT_CAL` against a multimeter.
5. Optional fall stop: check that `tilt` in `STAT` is near 0 with the robot standing
   (else change `IMU_UP_AXIS` / `IMU_UP_SIGN`), then set `FALL_STOP 1`. The robot then
   goes limp after 150 ms past 55° of tilt. This is not in the sim.

The sketch was only syntax-checked here (with stub headers, plus a desktop test of the
channel map and pulse widths against mock chips); compile and flash it from the Arduino
IDE and do the I²C scan and calibration on the real board.

### Results in simulation

- Tracking (rendered overhead camera → tracker): robot position within 1 mm, heading
  within 1°, ball within 5 mm. That's an ideal camera; expect a few mm and a degree or two
  for real, more if the camera isn't calibrated.
- Moves chained in random order: 0 falls in 48 sequences of 8 moves
  (`tools/seq_test.py`). Before retuning for start/stop, most sequences fell.
- Move sizes (`tools/measure_moves.py`, spread under 1 cm / 2°): WALK 2/4/6 = 9 / 15 / 22 cm,
  STEP 4.4 cm, TURN 1/2/3 = 55 / 109 / 161°, NUDGE 12°.
- Kick sweet spot (`tools/kick_window.py`): ball 10–14 cm ahead and 3–7 cm to the right
  of the torso; it then travels 2.4–2.6 m, about 4.5° left of the robot's heading.
- Full loop (`vision/sim/sim_test.py`, random robot and ball positions, 60 runs):
  51 goals, 0 falls, about 15 moves per goal. The 9 misses are balls that end up within
  about 20 cm of a side wall: the robot can't get to the kicking side without its arms
  touching the wall, and it gets pinned there. On the real field, either let the
  referee move a ball stuck on a side wall, or round off the corners.
- Walls in the sim: turning with a wall closer than about 20 cm on that side, or kicking
  with a wall within 26 cm on the left, makes the robot fall, so the planner avoids both.

```bash
python3 vision/sim/build_scene.py   # field + overhead camera (optionally: path/to/mat.pdf)
MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/static_check.py
MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/sim_test.py 5 200
```

## ROS 2 Jazzy + Gazebo Harmonic (WSL2 Ubuntu 24.04)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
                 ros-jazzy-joint-state-publisher-gui
mkdir -p ~/kicker_ws/src && cp -r src/humanoid_kicker ~/kicker_ws/src/
cd ~/kicker_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch humanoid_kicker display.launch.py           # RViz + sliders, check joints
ros2 launch humanoid_kicker gazebo.launch.py kick:=true # Gazebo, kicks after 6 s
ros2 run humanoid_kicker play_kick                      # kick again (reset the world first)
```

To play the full show: `ros2 run humanoid_kicker play_kick --ros-args -p file:=$(ros2 pkg prefix humanoid_kicker)/share/humanoid_kicker/trajectories/walk_kick_celebrate.json`.
Move the ball in `worlds/kick_field.sdf` to about `0.59 -0.03` first. The walk has
only been tuned in MuJoCo, so Gazebo may need retuning.

`play_kick` sends the trajectory to `/kick_controller/follow_joint_trajectory`
and prints how far the ball rolled (`/model/ball/pose`). The IMU is on `/imu`. There is no camera on the robot. The
field cameras and the off-board laptop are outside this package.
Gazebo uses position-controlled joints, which are stiffer than the MuJoCo
servo model, so the kick may need small retuning there. MuJoCo is the reference.

## Open items for the mechanical team

1. Model the battery holder in CAD on the right hip and send its exact position.
2. Weigh the carrier board with the ESP32, PCA9685, 3 ADS1115, GY-521, the three bucks and
   wiring (likely 100–150 g, the robustness test budgets 0–60 g), place it in the chest
   CAD, and rerun `refine_kick.py` and `robustness.py`.
3. Remove the camera mount bracket from the torso and re-export the mass properties.
4. Hip roll joints, if a statically stable kick or walking is wanted.
5. Ball to be used (size, mass).
