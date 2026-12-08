# ROS 2 Autonomy (`kicker_autonomy`)

The autonomy stack as ROS 2 Jazzy nodes: perception, behaviour (state machine), leg
kinematics and motion control, with a MuJoCo stand-in so everything runs without the robot.
The vision, planner and moves are the same code that was tuned and tested in MuJoCo
(`vision/field_vision`, `mujoco/tools`, `firmware/.../moves.h`); the package wraps them in
nodes, topics and TF.

## Node graph

```mermaid
flowchart LR
    CAM["Overhead webcam<br/>or /camera/image_raw"] --> PER["perception"]
    PER -- "/ball_position<br/>/goal_position<br/>/robot_pose<br/>/goal_scored" --> BEH["behavior<br/>(state machine)"]
    BEH -- "/kick_target" --> IK["leg_ik<br/>(FK / IK)"]
    IK -- "/leg_ik/joint_angles" --> BEH
    IK -- "/leg_ik/joint_angles" --> MC["motion_control<br/>(ESP32 over Wi-Fi)"]
    BEH -- "/robot_command" --> MC
    MC -- "/move_status" --> BEH
    MC -- "/joint_states" --> RSP["robot_state_publisher"]
    MC -- "/joint_states" --> IK
    RSP --> RVIZ["RViz"]
    PER -- "TF field→torso" --> RVIZ
    VIZ["field_viz"] -- "/field_markers" --> RVIZ
```

In simulation `mujoco_sim` replaces `motion_control` **and** the camera: it takes the same
`/robot_command`, plays the move in MuJoCo, and publishes `/move_status`, `/joint_states` and a
rendered `/camera/image_raw` that `perception` processes exactly like a webcam frame.

## Nodes

| Node | Role | Subscribes | Publishes |
|---|---|---|---|
| `perception` | ArUco field calibration, robot pose from the chest marker, ball detection, referee | camera (`source:=camera`), `/camera/image_raw` + `/camera/camera_info` (`source:=topic`), shared state server (`source:=udp`) | `/ball_position`, `/goal_position` (PointStamped, `field`), `/robot_pose` (PoseStamped), `/opponents` (PoseArray), `/goal_scored`, `/vision/latency_ms`, TF `field→torso`, `field→camera` |
| `behavior` | Match state machine: READY → APPROACH → ALIGN → KICK → CELEBRATE, one move at a time, re-planning after every move from a fresh frame | `/robot_pose`, `/ball_position`, `/goal_scored`, `/move_status`, `/leg_ik/joint_angles`, `/behavior/enable` | `/robot_command`, `/behavior/state`, `/kick_target` |
| `leg_ik` | 2-DOF leg FK and law-of-cosines IK; kick strike pose from the ball position; FK of both legs from the measured joint angles; IK accuracy logging | `/kick_target`, `/foot_target`, `/joint_states` | `/leg_ik/joint_angles`, `/leg_ik/reachable`, `/leg_ik/target`, `/leg_ik/fk_check`, `/leg_ik/achieved`, `/leg_fk/ankle_r`, `/leg_fk/ankle_l` |
| `motion_control` | Sends each move to the ESP32 over UDP (KICK carries the IK strike angles), streams the servo wiper angles | `/robot_command`, `/leg_ik/joint_angles` | `/move_status`, `/joint_states`, `/robot_status` |
| `mujoco_sim` | MuJoCo robot + overhead camera (no hardware) | `/robot_command`, `/leg_ik/joint_angles`, `/ball_position` | `/move_status`, `/joint_states`, `/camera/image_raw`, `/camera/camera_info`, `/sim/robot_pose_true`, `/sim/ball_true`, `/sim/ball_error_mm` |
| `field_viz` | RViz markers: mat, walls, goals, ball, opponents, state text | `/ball_position`, `/opponents`, `/behavior/state` | `/field_markers` |

TF tree: `field → torso` (perception, from the chest marker; z = torso height in READY),
`torso → thigh/shin/foot/arm links` (robot_state_publisher from `/joint_states`),
`field → camera` (perception, after calibration).

## Leg kinematics

Hip frame: x forward, z up; every joint turns about +y, a negative hip angle swings the leg
forward, a positive knee angle bends the knee. Thigh L1 = shin L2 = 0.085 m.

```
FK:  x = -L1 sin q1 - L2 sin(q1 + q2)
     z = -L1 cos q1 - L2 cos(q1 + q2)
IK:  cos q2 = (x² + z² - L1² - L2²) / (2 L1 L2),   q2 ≥ 0 (knee-forward branch)
     q1 = atan2(-x, -z) - atan2(L2 sin q2, L1 + L2 cos q2)
```

This is the course formula with the angles measured from the downward vertical
(`x_brief = -z`, `y_brief = -x`); `test/test_leg_kinematics.py` checks both forms.

**Kick strike from the ball position.** The tuned kick (MuJoCo) strikes a ball 12 cm ahead of
the torso with the right ankle at (0.109, −0.112) m in the hip frame. For a nearer ball the IK
node moves that strike point back by the same amount (up to 2.5 cm) and solves for hip and knee,
keeping the foot pitch; the ankle angle follows. Forward shifts are not used: the ankle is
already 15.7 of 17 cm from the hip, and in MuJoCo the straighter leg tipped the robot over.
MuJoCo check, 9 ball positions (fx 9.5 to 11.5 cm, side offset −8 to −2 cm): the robot stayed
up in all 18 kicks with and without IK, and the IK strike sent near balls straighter
(e.g. fx 9.5 cm: +24° off the heading with the tuned strike, +6° with IK).

The firmware takes the angles as `"<seq> KICK 0 <hip> <knee> <ankle>"` (mrad) and patches the
strike keyframes of the stored kick, clamped to the joint limits and ±0.5 rad of the tuned
pose; plain `KICK` still plays the tuned kick.

## Build and run (Ubuntu 24.04 / WSL2, ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-tf2-ros
pip install --break-system-packages opencv-contrib-python mujoco   # cv2.aruco.ArucoDetector needs OpenCV >= 4.7

cd Humanoid-Kicker-Sim                      # build inside the repo: the nodes use vision/, mujoco/, firmware/
colcon build --symlink-install --packages-select humanoid_kicker kicker_autonomy
source install/setup.bash

# No hardware: MuJoCo robot + rendered overhead camera, RViz
MUJOCO_GL=egl ros2 launch kicker_autonomy autonomy.launch.py

# Real robot (join its Wi-Fi), overhead webcam 0, log IK results
ros2 launch kicker_autonomy autonomy.launch.py mode:=robot camera:=0 calib:=$PWD/vision/camera.yml log_dir:=$PWD/results

# Match with the shared field camera (state_server on the vision laptop)
ros2 launch kicker_autonomy autonomy.launch.py mode:=robot source:=udp marker_id:=10

ros2 topic pub --once /behavior/enable std_msgs/Bool "{data: false}"   # pause
```

Launch arguments: `mode` (sim/robot), `source` (camera/topic/udp), `camera`, `calib`,
`robot_ip`, `marker_id`, `rviz`, `speed` (sim time scale), `seed`, `log_dir`.

## Measuring the report's results

| Result (report chapter 5) | How |
|---|---|
| FK accuracy: measured vs computed foot position | Hold the leg at a few angles, read `/leg_fk/ankle_r` (FK from the wiper angles) and measure the ankle position with a ruler from the hip axis |
| IK accuracy: target vs achieved angle | `log_dir:=...` writes `ik_log.csv`: each IK solution and the angles the wipers measured at the strike; also printed by `leg_ik` |
| Vision latency | `/vision/latency_ms` (frame in → positions out) |
| Ball and goal detection accuracy | In simulation `/sim/ball_error_mm` against MuJoCo ground truth (also logged every 10 s); on the field, place the ball on marked points and compare `/ball_position` |

## Tests

```bash
cd src/kicker_autonomy
python3 -m pytest test/test_leg_kinematics.py test/test_moves_table.py
MUJOCO_GL=glfw xvfb-run -a python3 -m pytest test/test_nodes_mujoco.py -s   # all nodes against MuJoCo
```

`test_nodes_mujoco.py` runs the real node classes through `test/fake_ros.py`, a small
in-process stand-in for rclpy and the message packages, so the whole loop (rendered camera →
perception → behaviour → leg IK → MuJoCo robot) can be tested on a machine without ROS 2.
Results on seeds 2, 4 and 5: a goal in each (10 to 12 moves), ball error 1 to 3 mm against
MuJoCo ground truth, perception 24 to 28 ms a frame on a 4-core cloud CPU.
The launch file and real ROS 2 transport have not been run under a ROS 2 install yet; run the
simulation launch once on WSL before relying on it.
