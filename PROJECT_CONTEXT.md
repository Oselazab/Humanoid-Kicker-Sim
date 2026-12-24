# Project context

State on 2026-12-24. Read this first when continuing the work. All paths are relative to the repository.

## 1. Objective and scope

A humanoid that finds a tennis ball with an overhead camera, walks to it and kicks it into a goal, as the final project of *Design of Mechatronic Systems* (MEC356). Current goal: present the project (`demo/`), then get a first real kick with the robot held on a stand.

## 2. Files

| Path | Content |
|---|---|
| `demo/` | Discussion demo (`index.html`), `PRESENTATION_GUIDE.md`, backup `slides.pdf`, scripts that make its data |
| `README.md`, `docs/` | Overview, robot, design calculations (servo, supply, feedback, budget), electronics, vision and firmware, ROS 2, self-collision, simulation speed |
| `mujoco/` | Model, tuned moves, search and test tools |
| `vision/` | Tracker, planner, referee, Wi-Fi link, camera test in simulation |
| `src/` | ROS 2 packages: nodes, and the Gazebo and RViz package |
| `firmware/` | ESP32 sketches and their host tests, see `firmware/README.md` |
| `hardware/carrier_board_v3/` | KiCad project, Gerbers, wiring guide, bench debug sheet |

## 3. Decisions

- Free-standing robot instead of the fixed base in the brief. The fixed-base kick is the next real test.
- Moves are stored on the ESP32 and sent as single commands; the camera corrects the drift between moves.
- The planner uses markers and a colour tracker. A YOLO ball model was trained, but found the ball in 0 of 40 simulated overhead frames (colour tracker: 39), so it is not used.
- The goal position is a constant from `vision/field_vision/config.py`. The camera does not detect the goal.
- MuJoCo is pinned to 4.1.0. With 4.2.0 `mujoco/tools/show.py` falls.
- Wi-Fi name and password stay in `wifi_secrets.h`, which git ignores.
- The demo is plain HTML and JavaScript with three.js inside the folder, so it opens without server or internet.

## 4. Results, all in simulation

| Test | Result |
|---|---|
| Kick | 1.51 m/s, 2.0 m, largest tilt 21° |
| 64 varied kicks | 63 stay up |
| The same with servo torque falling with speed (`mujoco/tools/sizing.py`) | 1.21 m/s, 1.6 m, 63 stay up |
| The same with 100 / 200 / 300 g more at the chest, 130 g battery | 41 / 18 / 4 stay up |
| 48 random move sequences | 0 falls |
| 60 matches, seeds 0 to 59 | 48 goals, 9 out of moves, 2 falls, 1 own goal. Replaces the older 51 goals and 0 falls, which could not be reproduced |
| Tracking error during those matches, median | ball 2.0 mm, robot 2.6 mm, heading 0.3° |
| ROS 2 nodes with the stand-in | 9 tests pass, goals on seeds 2, 4 and 5 |
| Firmware against a simulated board | All tests pass |

## 5. Real robot

- Board runs on a 12 V bench supply. All ten channels take commands. `humanoid_servo_zero` is on the ESP32 and is set up from its web pages.
- Nine servos hold the saved standing pose. The right elbow servo is broken and switched off.
- Feedback is calibrated for the left hip only. No right-side joint gives a steady signal; cause not found.
- No whole-leg move, walk or kick is confirmed, and no run with the real camera is recorded.

## 6. Known problems

1. **Hip contact:** the thigh hits the hip servo case at 20° forward. READY needs 36, the kick 67. Fix: mount the hip servos the other way round.
2. **Ankle contact** at 33°, while the moves ask for up to 45. See `docs/SELF_COLLISION.md`.
3. **Weight:** the finished robot was never weighed. The kick must be tuned again at the real weight.
4. `humanoid_kicker_esp32` expects ten working feedback wires and its feedback values do not match these servos. Do not run it on the robot before updating `config.h`.
5. After a fall, the ROS 2 behaviour node sends the next move, which switches the servos on again while the robot lies down.
6. ROS 2 and Gazebo packages were never launched on a real install.
7. **Servo model:** the simulation allows full torque at any speed. The kick and one 10-step walk stay up with a real motor curve; the matches were not repeated.

## 7. Next steps

1. Finish zero, direction, limits and feedback of both legs on the stand.
2. Add a fixed-base kick within the 17° hip range (about 1 m/s in simulation) and film it. A clip saved as `demo/media/real_robot.mp4` appears on slide 17.
3. Turn the hip servos round, weigh the robot, tune the moves again.
4. Hang the camera, measure its error, then try the closed loop.
5. Launch the ROS 2 nodes on Ubuntu 24.04.
6. Course report, poster and demo video.
