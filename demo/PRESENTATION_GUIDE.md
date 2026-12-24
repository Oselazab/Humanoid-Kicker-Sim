# Presentation guide

For the project discussion. The slides are `demo/index.html`. The full talk takes about 14 minutes; a 5-minute version is below. The script is a guide, not a text to read out: say it in your own words.

## 1. Before the day

- [ ] Put the unzipped repository on the presentation laptop and open `demo/index.html` in Chrome or Edge. No internet needed.
- [ ] Copy the whole folder to a USB stick as well. The page needs the files beside it, so never copy `index.html` alone.
- [ ] Rehearse once with a clock and once on the real projector.
- [ ] Optional: put your names in `demo/team.js`. They appear on the title slide.
- [ ] Film the real robot, even one servo or one leg. Save the clip as `demo/media/real_robot.mp4`, or a photo as `demo/media/real_robot.jpg`. Slide 14 then shows it instead of the chart. MP4 with H.264 video plays everywhere.
- [ ] If something new works on the real robot, update the lists on slide 14 in `demo/index.html` and its text in `demo/notes.js`.
- [ ] Learn section 6. Questions usually decide more than the slides.

## 2. In the room

1. Plug in the charger and the projector. Set the laptop to *extended* display, not mirrored.
2. Open `demo/index.html` and move it to the projector. Press **F** for full screen.
3. Press **P**. A second window opens with the script, the next slide and a clock. Keep it on the laptop screen. If the browser blocks it, allow pop-ups for the page, or press **N** to show the notes on the slide.

| Key | Action |
|---|---|
| → or Space, Page Down | Next slide |
| ← or Page Up | Previous slide |
| R | Replay the slide |
| F | Full screen |
| P, N | Presenter window, notes on the slide |
| Mouse drag | Turn the 3D view; on slide 5, move the foot |
| H | List of keys |

A normal presentation clicker works.

**If something fails:** no 3D picture, open `demo/slides.pdf`. Slow laptop, play `docs/media/discussion_demo.mp4` and talk over it. Adding `?auto=1` to the page address turns the slides by itself, for a poster stand.

## 3. Who says what

Five parts, so the talk works with five to eight people. With more than five, split parts C, D and E.

| Speaker | Part | Slides | Must be able to explain |
|---|---|---|---|
| A | Idea and close | 1, 2, 3, 16 | The brief, our choice, what works where |
| B | Mechanics and kinematics | 4, 5, 15 | Joints, leg formulas, the hip contact |
| C | Kick and tests | 6, 7 | How the kick was found and tested |
| D | Vision, planner, ROS 2 | 8, 9, 10, 11 | Markers, moves, states, nodes |
| E | Board, firmware, real robot | 12, 13, 14 | Power, feedback, setup pages, safety |

## 4. Script

The one message to leave behind: **the robot plays by itself in simulation, the electronics run on the real robot, and we know exactly what stands between the two.**

### 1. Humanoid Kicker
*30 s, speaker A*

> This is our humanoid kicker. Its job is to find a tennis ball, walk to it and kick it into the goal by itself.
>
> What moves on the screen is our real CAD model. The motion comes from a physics simulation, not from an animation.

**Do:** Let one walk and kick play before you speak.

### 2. The brief asked for a fixed base. We designed a robot that stands and walks.
*45 s, speaker A*

> The brief asks for a robot on a fixed base with one kicking leg. We chose a harder version: a robot that stands on its own feet.
>
> The right column says where each part has been shown: in simulation, or on the real robot. We keep that separate in the whole talk.

### 3. One move, then look again
*45 s, speaker A*

> One camera looks down at the field. The laptop finds the robot and the ball, picks one move and sends it over Wi-Fi.
>
> The robot plays that move from its own memory, so a slow network cannot disturb it. Then the camera looks again. Small errors never add up.

**Do:** Point at the moving dots: camera, laptop, robot.

### 4. Ten servos, and none of them turns sideways
*45 s, speaker B*

> Ten servos: three in each leg and two in each arm. All of them turn forward and back only.
>
> So the robot cannot lean its weight onto one leg. It has to rock and use that short moment to lift a foot. That is why timing matters so much.

**Do:** Drag to turn the robot.

### 5. The foot goes where we ask: inverse kinematics on the ESP32
*60 s, speaker B*

> We give the foot a position, and the leg formula gives the hip and knee angles. This is the two-link solution from the course.
>
> The same formula runs on the ESP32. When the thigh goes red, the formula still works but the built hip would touch its own servo.

**Do:** Drag the yellow foot in front of the leg until it turns red.

### 6. The kick is a short whip that has to land
*60 s, speaker C*

> The kick in slow motion: crouch, swing back, strike, land. From the start of the strike to the ball leaving takes about 0.15 seconds.
>
> The ball leaves at about 1.5 metres per second and travels 2 metres. The body tilts up to 21 degrees and still recovers.

**Do:** Press R to replay.

### 7. 63 of 64 varied kicks stay up. Extra weight breaks that quickly.
*60 s, speaker C*

> One good kick proves little. We repeated it 64 times with different friction, ball position, servo strength and battery position. 63 stay up.
>
> Then we added weight at the chest. With 200 grams more, only 18 of 64 stay up. This is our most important result, because the finished robot is heavier than the CAD model.

### 8. One camera over the field gives every position
*45 s, speaker D*

> Four printed markers in the corners tell the laptop where the field is. A marker on the chest gives position and heading. The ball is found by its colour.
>
> In simulated pictures the typical error is 2 to 3 millimetres. We still have to measure it with the real camera.

### 9. A full match, start to goal
*60 s, speaker D*

> Here everything runs together: the camera picture, the tracker, the planner and the physics. Nobody steers it.
>
> The robot goes behind the ball, lines up with the goal, kicks and checks the result.

**Do:** Stay quiet for the kick. Then point at the list of moves.

### 10. 48 of 60 matches end in a goal
*45 s, speaker D*

> We played 60 matches from random starts. 48 end in a goal.
>
> The failures are useful. Nine ran out of moves, two fell while turning and one was an own goal. In ten of the twelve, the ball was close to a side wall at some point.

### 11. The same code runs as six ROS 2 nodes
*45 s, speaker D*

> The same tracker, planner and leg formula are wrapped as ROS 2 nodes. Perception publishes positions, behavior chooses the move, leg_ik solves the leg, motion_control talks to the robot.
>
> mujoco_sim can replace the robot. We tested the nodes with a small stand-in for ROS 2. The launch on a real install is still to do.

### 12. Our own board carries power, control and feedback
*60 s, speaker E*

> We designed this board for the robot. The battery comes in on the left. Each side of the body has its own servo supply, so a kick does not pull down the standing leg.
>
> Every servo plug has a fourth pin. It brings back the real angle of the joint through two multiplexers on the underside.

**Do:** Hold up the real board if you have it.

### 13. The robot is set up from a web page, without new uploads
*45 s, speaker E*

> We set up the robot from web pages: zero, direction and limits of every joint, then whole-leg moves.
>
> Changes need no new upload. A blocked joint or a lost page stops the move, a low supply switches the servos off, and no joint passes its saved limit.

**Do:** Good moment for the live demo, if the robot is ready.

### 14. On the real robot: powered, connected and holding a pose
*60 s, speaker E*

> This is where the real robot is today. The board runs, all ten channels take commands and nine servos hold the standing pose.
>
> It has not walked or kicked on the floor yet. The chart is a real measurement: the feedback follows the servo angle.

**Do:** Update this slide if something new works. A file media/real_robot.mp4 or .jpg replaces the chart.

### 15. Testing showed us three limits early
*60 s, speaker B*

> Three limits we know about. The thigh hits the hip servo at 20 degrees, but the kick needs 67. Turning the servo round solves it in CAD.
>
> Extra weight makes the kick unstable, so we must weigh the robot and tune again. And the goal position is fixed in the software. The camera does not detect it.

### 16. Next: a first real kick on a stand
*45 s, speaker A*

> The next step is a kick with the robot held on a stand. It fits the brief and works inside today's hip range, at about 1 metre per second in simulation.
>
> After that: turn the hip servos, tune with the real weight, hang the camera and launch ROS 2. Thank you. We are happy to take questions.

**Do:** Leave this slide on during the questions.

## 5. Shorter version and live demo

**Five minutes:** slides 1, 3, 6, 7, 9, 12, 14, 16, about 40 seconds each. To jump, add the slide number to the address, for example `index.html#9`.

**Live demo on the laptop (safe, 1 minute).** Slide 5 is live: let the examiner drag the foot. For the real simulation, prepare this terminal before the talk:

```bash
cd mujoco
pip install -r requirements.txt          # before the day; use exactly MuJoCo 4.1.0
python tools/kick.py                     # prints ball speed, distance and tilt
python -m mujoco.viewer --mjcf model/kicker.xml
```

With MuJoCo 4.2.0 the walk-and-kick sequence `show.py` falls over, so do not upgrade.

**Live demo on the real robot (only if it worked the same day).**

1. Robot on a stand, feet off the ground, one person at the power switch.
2. Laptop and robot on the same Wi-Fi. A phone hotspot is safer than the university network.
3. Run `python firmware/humanoid_servo_zero/pc_server/zero_server.py` and open the page it prints.
4. Show one joint moving a few degrees. Stop there unless a whole move already passed in rehearsal.
5. Press *All servos off*.

If it does not connect in 20 seconds, say "we will show this from the slide" and go on.

## 6. Likely questions

**Does the real robot walk or kick?**
Not yet. The board runs, all ten channels take commands and nine servos hold the standing pose. Walking, kicking and full play are shown in simulation.

**Why not the fixed base from the brief?**
We wanted a robot that can walk to the ball. The fixed-base kick is still our next step. In simulation it reaches about 1 m/s inside today's hip range.

**Where is the 2-joint inverse kinematics from the brief?**
Slide 5. Hip and knee are the two links, 85 mm each. The ankle only sets the foot angle. The formula runs on the ESP32 and in the ROS node `leg_ik`. Our signs differ from the course sheet because we measure angles from the downward vertical; a test checks both forms.

**Does the camera detect the goal?**
No. The goal position comes from the field layout, fixed by the four corner markers. The camera detects the ball, the robot and when the ball reaches the goal. Detecting the goal itself is open work.

**Why an overhead camera and not one on the robot?**
It sees the whole field at once, does not shake with the walk and can serve several robots. The cost is a fixed setup above the field.

**How do you know the simulation is right?**
We do not know it fully yet. Masses and joints come from CAD, and servo speed and torque are limited to the data sheet. We vary friction, servo strength and positions in 64 runs. The real check comes when we compare a measured kick with the simulated one.

**What was the hardest problem?**
Balance without a sideways hip joint. The robot can only lift a foot while its body rocks, so the timing of each move is tuned.

**How did you find the kick?**
An automatic search over the kick's 12 parameters, scored in simulation: ball speed and direction, and the robot must stay up. Later we tried 49,152 more candidates on a laptop GPU in 6 minutes, 35 to 50 times faster than one processor core. They did not beat the first kick, so we kept it.

**Is it AI?**
The robot perceives, decides and acts by itself. Detection uses markers and colour, the planner uses rules, and the moves come from an automatic search. We also trained a YOLO model on ball photos. It found the ball in 0 of 40 simulated overhead pictures, against 39 of 40 for the colour tracker, so we do not use it.

**Why did 12 of 60 matches fail?**
Nine ran out of the 40 moves, two fell while turning and one was an own goal. In ten of the twelve the ball was close to a side wall at some point, where the robot has little room to go round it.

**What happens when Wi-Fi drops during a move?**
Moves are stored on the robot, so a running move finishes. The laptop waits for the answer before it sends the next one. On the setup pages, a lost page stops the movement after 2 seconds.

**What does the accelerometer do?**
It is there to notice a fall and switch the servos off. The robot does not balance with it. This is not yet tested on the real robot.

**Why your own circuit board?**
Ten servos can draw several amperes each. The board gives each side of the body its own supply, and it reads the angle of each servo through an added wire. Normal servos do not report their angle.

**Does ROS 2 really run?**
The nodes exist and pass an automatic test in which a small stand-in replaces ROS 2: a goal in 3 of 3 runs. We have not launched them on a real ROS 2 install yet.

**What did it cost?**
Take the total from your budget sheet and check it the day before.

**What would you do differently?**
Weigh the robot and check the joints for contact earlier. Both limits came out of tests after the moves were tuned.

## 7. What not to claim

- Do not say "the robot scores 48 of 60". Say "in simulation, 48 of 60 matches end in a goal".
- Do not say "it detects the goal" or "it runs on ROS 2".
- Do not quote camera accuracy without "in simulation".

Where the numbers come from: `demo/tools/record.py` records them from the simulation and writes them into the slides. Run it again after any change to the moves.
