# Presentation guide

For the project discussion in Design of Mechatronic Systems. The slides are `demo/index.html`. The full talk takes about 16 minutes; versions of 10 and 5 minutes are below. The script is a guide, not a text to read out: say it in your own words.

## 1. Before the day

- [ ] Put the unzipped repository on the presentation laptop and open `demo/index.html` in Chrome or Edge. No internet needed.
- [ ] Copy the whole folder to a USB stick as well. The page needs the files beside it, so never copy `index.html` alone.
- [ ] Rehearse once with a clock and once on the real projector.
- [ ] Optional: put your names in `demo/team.js`. They appear on the title slide.
- [ ] Film the real robot, even one servo or one leg. Save the clip as `demo/media/real_robot.mp4`, or a photo as `demo/media/real_robot.jpg`. Slide 17 then shows it instead of the chart. MP4 with H.264 video plays everywhere.
- [ ] If something new works on the real robot, update the lists on slide 17 in `demo/index.html` and its text in `demo/notes.js`.
- [ ] Do the hand calculations on slides 7, 10 and 11 once on paper. They are written out in `docs/DESIGN_CALCULATIONS.md`.
- [ ] If you have receipts, compare them with the budget on slide 19.
- [ ] Bring the real board and one servo with its fourth wire.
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
| Mouse drag | Turn the 3D view; on slide 6, move the foot |
| H | List of keys |

A normal presentation clicker works.

**If something fails:** no 3D picture, open `demo/slides.pdf`. Slow laptop, play `docs/media/discussion_demo.mp4` and talk over it. Adding `?auto=1` to the page address turns the slides by itself, for a poster stand.

## 3. Who says what

Five parts, so the talk works with five to eight people. With more than five, split parts A, B and D.

| Speaker | Part | Slides | Must be able to explain |
|---|---|---|---|
| A | Idea, system, cost | 1, 2, 3, 4, 19, 20 | The brief, the block diagram, why each main part was chosen |
| B | Mechanics and servos | 5, 6, 7, 18 | Joints, leg formulas, torque by hand, the hip contact |
| C | Kick and tests | 8, 9 | How the kick was found and tested |
| D | Power, sensing, board, firmware | 10, 11, 12, 13, 17 | Current, battery, divider, protection |
| E | Vision, planner, ROS 2 | 14, 15, 16 | Markers, moves, states, nodes |

Slides 21 and 22 are extras for questions. Do not present them.

## 4. Script

The one message to leave behind: **we designed the mechanics, electronics, sensing and control as one system. It plays by itself in simulation, its electronics run on the real robot, and we know what stands between the two.**

### 1. Humanoid Kicker
*30 s, speaker A*

> This is our humanoid kicker, a mechatronic system built around one job: find a tennis ball, walk to it and kick it into the goal by itself.
>
> What moves on the screen is our real CAD model. The motion comes from a physics simulation, not from an animation.

**Do:** Let one walk and kick play before you speak.

### 2. The brief asked for a fixed base. We designed a robot that stands and walks.
*45 s, speaker A*

> The brief asks for a robot on a fixed base with one kicking leg. We chose a harder version: a robot that stands on its own feet.
>
> The right column says where each part has been shown: in simulation, or on the real robot. We keep that separate in the whole talk.

### 3. Energy runs one way, information runs in a loop
*45 s, speaker A*

> This is the whole machine on one page. Yellow is energy: battery, protection, two converters, servos. White is information.
>
> There are two loops. Inside each servo, a fast loop holds the angle. Around the whole robot, the camera looks again after every move. The fourth wire tells the ESP32 the real angle, so it can stop a blocked joint.

**Do:** Follow the moving dots with your hand: camera, laptop, ESP32, servos, body, camera.

### 4. Six design choices, each against a real alternative
*60 s, speaker A*

> Every main part was a choice between options. Pick two rows and explain them, not all six.
>
> For example the battery. Two lithium cells fall to 6 volts when they are empty, and a step-down converter cannot make 5.8 volts from that. Three cells never fall below 9.9 in use.

**Do:** Best rows: battery and converters. The examiner can read the others.

### 5. Ten servos, and none of them turns sideways
*45 s, speaker B*

> Ten servos: three in each leg and two in each arm. All of them turn forward and back only.
>
> So the robot cannot lean its weight onto one leg. It has to rock and use that short moment to lift a foot. That is why timing matters so much.

**Do:** Drag to turn the robot.

### 6. The foot goes where we ask: inverse kinematics on the ESP32
*60 s, speaker B*

> We give the foot a position, and the leg formula gives the hip and knee angles. This is the two-link solution from the course.
>
> The same formula runs on the ESP32. When the thigh goes red, the formula still works but the built hip would touch its own servo.

**Do:** Drag the yellow foot in front of the leg until it turns red.

### 7. Standing needs a sixth of the servo. The strike needs all of it.
*60 s, speaker B*

> We checked the servo by hand first. In the crouch, on one leg, the knee carries the weight at 42 millimetres: 0.73 newton metres, two thirds of what the servo can give. Standing on both legs needs far less.
>
> The strike is different. It uses the full torque and nearly the full speed. A real motor cannot give both at once, so we repeated the kick with that limit. The ball leaves at 1.2 instead of 1.5 metres per second, and 63 of 64 varied kicks still stay up.

**Do:** Point at the red line, then at the yellow bars.

### 8. The kick is a short whip that has to land
*45 s, speaker C*

> The kick in slow motion: crouch, swing back, strike, land. From the start of the strike to the ball leaving takes about 0.15 seconds.
>
> The ball leaves at about 1.5 metres per second and travels 2 metres, or 1.2 with the real motor limit. The body tilts up to 21 degrees and still recovers.

**Do:** Press R to replay.

### 9. 63 of 64 varied kicks stay up. Extra weight breaks that quickly.
*45 s, speaker C*

> One good kick proves little. We repeated it 64 times with different friction, ball position, servo strength and battery position. 63 stay up.
>
> Then we added weight at the chest. With 200 grams more, only 18 of 64 stay up. This is our most important result, because the finished robot is heavier than the CAD model.

### 10. The supply covers a kick, but not five blocked servos
*60 s, speaker D*

> The current of a servo follows its torque. From the simulated torque we estimate about 5 amperes on one side in a kick. Our converters give 8.
>
> If all five servos of one side were blocked, they would ask for 12.5. That is more than the converter and the tracks can carry, so the firmware stops a blocked joint. These currents are estimates. We still have to measure them.

### 11. Reading a joint without moving it
*45 s, speaker D*

> Normal servos do not tell you their angle. We soldered a fourth wire to the sensor inside each servo.
>
> The servo uses the same sensor to steer itself. Our first resistors would have loaded it and shifted the joint by about 10 degrees. Ten times larger resistors bring that to about 1 degree, with the same voltage range.

**Do:** If you have a modified servo, show the fourth wire.

### 12. Our own board carries power, control and feedback
*45 s, speaker D*

> The supply, the control and the feedback you just saw sit on this board. We designed it for this robot.
>
> The battery comes in on the left, the ESP32 is in the middle and the twelve servo plugs are on the edge. The servos stay off until the start pose is loaded.

**Do:** Hold up the real board if you have it.

### 13. The robot is set up from a web page, without new uploads
*30 s, speaker D*

> We set up the robot from web pages: zero, direction and limits of every joint, then whole-leg moves.
>
> Changes need no new upload. A blocked joint or a lost page stops the move, a low supply switches the servos off, and no joint passes its saved limit.

**Do:** Good moment for the live demo, if the robot is ready.

### 14. One camera over the field gives every position
*45 s, speaker E*

> Four printed markers in the corners tell the laptop where the field is. A marker on the chest gives position and heading. The ball is found by its colour.
>
> In simulated pictures the typical error is 2 to 3 millimetres. We still have to measure it with the real camera.

### 15. A full match, start to goal
*60 s, speaker E*

> Here everything runs together: the camera picture, the tracker, the planner and the physics. Nobody steers it.
>
> The robot goes behind the ball, lines up with the goal, kicks and checks the result.
>
> We played 60 matches like this from random starts. 48 end in a goal.

**Do:** Stay quiet for the kick. Then point at the list of moves.

### 16. The same code runs as six ROS 2 nodes
*30 s, speaker E*

> The same tracker, planner and leg formula are wrapped as ROS 2 nodes. Perception publishes positions, behavior chooses the move, leg_ik solves the leg, motion_control talks to the robot.
>
> mujoco_sim can replace the robot. We tested the nodes with a small stand-in for ROS 2. The launch on a real install is still to do.

### 17. On the real robot: powered, connected and holding a pose
*60 s, speaker D*

> This is where the real robot is today. The board runs, all ten channels take commands and nine servos hold the standing pose.
>
> It has not walked or kicked on the floor yet. The chart is a real measurement: the feedback follows the servo angle.

**Do:** Update this slide if something new works. A file media/real_robot.mp4 or .jpg replaces the chart.

### 18. Testing showed us three limits early
*60 s, speaker B*

> Three limits we know about. The thigh hits the hip servo at 20 degrees, but the kick needs 67. Turning the servo round solves it in CAD.
>
> Extra weight makes the kick unstable, so we must weigh the robot and tune again. And the goal position is fixed in the software. The camera does not detect it.

### 19. 16,282 EGP of parts, 6,460 EGP of it already owned
*30 s, speaker A*

> The plan comes to 16,282 pounds, with 6,460 of it already owned. Mechanics and power cost more than the electronics that control them.
>
> The numbers are our budget, not receipts.

**Do:** If you have the receipts, say the real total here.

### 20. Next: a first real kick on a stand
*45 s, speaker A*

> The next step is a kick with the robot held on a stand. It fits the brief and works inside today's hip range, at about 1 metre per second in simulation.
>
> After that: turn the hip servos, tune with the real weight, hang the camera and launch ROS 2. Thank you. We are happy to take questions.

**Do:** Leave this slide on during the questions.

### 21. Extra: one move, then look again
*extra slide*

> One camera looks down at the field. The laptop finds the robot and the ball, picks one move and sends it over Wi-Fi.
>
> The robot plays that move from its own memory, so a slow network cannot disturb it. Then the camera looks again. Small errors never add up.

**Do:** Only if somebody asks how the pieces talk to each other. Point at the moving dots.

### 22. Extra: 48 of 60 matches end in a goal
*extra slide*

> We played 60 matches from random starts. 48 end in a goal.
>
> The failures are useful. Nine ran out of moves, two fell while turning and one was an own goal. In ten of the twelve, the ball was close to a side wall at some point.

**Do:** Only if somebody asks how often it works.

## 5. Shorter version and live demo

**Ten minutes:** slides 1, 2, 3, 4, 7, 8, 9, 10, 11, 12, 15, 17, 20.

**Five minutes:** slides 1, 3, 4, 7, 8, 12, 15, 17, about 40 seconds each. To jump, add the slide number to the address, for example `index.html#9`.

**Live demo on the laptop (safe, 1 minute).** Slide 6 is live: let the examiner drag the foot. For the real simulation, prepare this terminal before the talk:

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

### Design

**What makes this a mechatronic system?**
The parts depend on each other. The servo limits the kick, the kick sets the current, the current sets the converters and tracks, and the feedback wire lets the software protect the servo. Slide 3 shows it.

**Why the MG996R?**
Standing on one leg, the knee needs 0.73 N·m by hand calculation. The servo gives 1.08 N·m at stall and costs 245 EGP in our plan. It is enough to stand. It has no reserve for a fast kick, which we show openly on slide 7.

**What would you change with a larger budget?**
Stronger and faster servos for hip, knee and ankle first, then a sideways hip joint. The board already keeps two free channels for it.

**Is a hobby servo open or closed loop?**
Closed inside: it compares its potentiometer with the pulse. Seen from the controller it is open, because it reports nothing. Our fourth wire closes that gap. Outside that, the camera corrects the position after each move.

**Does the robot use the fourth wire to control the angle?**
No. The servo controls the angle. We use the wire to check the start pose, find blocked joints and report the angle.

**Why does the simulation reach more than the servo can give?**
It allows full torque at any speed. A real motor loses torque with speed. With that limit in the model the kick is 1.2 m/s instead of 1.5, and 63 of 64 varied kicks stay up. A 10-step walk stays up too. We have not repeated the matches with it.

**How did you size the power supply?**
From the simulated torque. Peak is about 5 to 6 A per side, the converter gives 8 A. Five blocked servos would need 12.5 A, so the firmware has to stop a blocked joint. We have not measured the current yet.

**Why 5.8 V and not 6 V?**
It stays inside the servo's range and leaves room for the divider at the ESP32 input. The torque falls slightly, to about 1.04 N·m.

**Why not connect the feedback wire straight to the ESP32?**
The servo signal can reach about 3.65 V and the ESP32 input allows about 3.3 V. The divider scales it, and a clamp protects the input.

**How long does the battery last?**
About 30 minutes of walking by calculation, with a 1.5 Ah pack. Not tested.

**Did you check the strength of the brackets?**
Not with a stress analysis. We checked masses, joint ranges and collisions on the CAD parts.

### Project

**Does the real robot walk or kick?**
Not yet. The board runs, all ten channels take commands and nine servos hold the standing pose. Walking, kicking and full play are shown in simulation.

**Why not the fixed base from the brief?**
We wanted a robot that can walk to the ball. The fixed-base kick is still our next step. In simulation it reaches about 1 m/s inside today's hip range.

**Where is the 2-joint inverse kinematics from the brief?**
Slide 6. Hip and knee are the two links, 85 mm each. The ankle only sets the foot angle. The formula runs on the ESP32 and in the ROS node `leg_ik`. Our signs differ from the course sheet because we measure angles from the downward vertical; a test checks both forms.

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
Ten servos can draw several amperes each. In our estimate one side peaks near 6 A. The board gives each side of the body its own supply, and it reads the angle of each servo through an added wire. Normal servos do not report their angle.

**Does ROS 2 really run?**
The nodes exist and pass an automatic test in which a small stand-in replaces ROS 2: a goal in 3 of 3 runs. We have not launched them on a real ROS 2 install yet.

**What did it cost?**
The plan is 16,282 EGP, with 6,460 EGP of it already owned. These are planned prices. If you have receipts, give the real total.

**What would you do differently?**
Weigh the robot and check the joints for contact earlier. Both limits came out of tests after the moves were tuned.

## 7. What not to claim

- Do not say "the robot scores 48 of 60". Say "in simulation, 48 of 60 matches end in a goal".
- Do not say "it detects the goal" or "it runs on ROS 2".
- Do not call the currents, the battery time or the torque peaks measured. They are calculated.
- Do not quote camera accuracy without "in simulation".

Where the numbers come from: `demo/tools/record.py` records them from the simulation and writes them into the slides. Run it again after any change to the moves.
