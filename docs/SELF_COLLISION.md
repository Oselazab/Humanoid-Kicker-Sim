# Self-collision check

The MuJoCo model only lets the robot's links touch the floor and the ball, so it never
shows one part of the robot hitting another. `mujoco/tools/self_collision.py` checks that
separately, on the real CAD geometry.

```bash
cd mujoco
pip install trimesh python-fcl manifold3d rtree
python tools/self_collision.py all               # joint sweep + worst-case combos + every move
python tools/self_collision.py moves --flip-hips # same, with the proposed hip fix
```

Full output: [`mujoco/results/self_collision.txt`](../mujoco/results/self_collision.txt) and
[`mujoco/results/self_collision_flip_hips.txt`](../mujoco/results/self_collision_flip_hips.txt).

## How it works

- Geometry: the visual STLs (the SolidWorks parts), split into their solid bodies. The
  simplified `*_collision.stl` meshes and MuJoCo's convex hulls are too coarse for this: the
  hull of the torso swallows the hip servos and would report hits that are not there.
- Poses: MuJoCo forward kinematics. Moves are replayed in the dynamic sim (so servo lag and
  the joint-limit clamping are included) and checked at 50 Hz. Primitives start from READY.
- Every pair of links is checked, not only non-adjacent ones. For a parent and child (torso
  and thigh, thigh and shin, ...), the bodies that already overlap in the zero pose are the
  joint itself (horn inside the servo) and are skipped. Any other overlap is a real hit.
- Overlap volume is exact (mesh boolean). The "thick" figure is 2 x volume / surface area,
  a lower bound on how deep the parts go into each other.

## Results on the current CAD

| Check | Result |
|---|---|
| Arms vs body, arms vs legs, leg vs leg, foot vs other leg | **Never touch.** 2,152 worst-case poses (full kick with knee bent, arms swept down/back against the thighs, legs scissored) and every move are clear. |
| Shoulder (-90..90), elbow (-90..10) | Clear over the whole range. |
| **Hip, forward** | **Hits from -20 deg.** The thigh bracket's offset plate, then its spacer bars, run into the hip servo case, which sticks out 37 mm in front of the shaft. Up to 2,800 mm^3 at -85 deg. |
| Hip, backward | Spacer bars graze the servo mount from +27 deg (about 12 mm^3). |
| Knee | Bottom corner of the thigh bracket grazes the shin's top spacer bar between 14 and 49 deg (32 mm^3 at most, under 1 mm). |
| Ankle | The shin's bottom spacer bar hits the foot's servo mount past +/-33 deg (52 mm^3 at the 45 deg limit). |

Every move interferes at the hips, because they all crouch with the hips past -20 deg:

| Move | Hip forward used (deg) | Worst torso-thigh overlap (mm^3) |
|---|---|---|
| READY (crouch) | -36 | 292 |
| WALK / walk.json | -50 | about 1,050 |
| TURN | -79 | 2,265 |
| KICK / kick_right.json | -67 | about 2,000 |
| CELEBRATE | -36 | 292 |

The ankle contact also shows up in walking and turning, because the gait keyframes ask for
more than 45 deg of ankle and the joint sits on its limit. The knee graze is passed through
on the way into the crouch.

No retune of the moves can fix the hips: keeping the hip under 20 deg rules out the crouch
itself, as well as every step and the kick.

## Proposed fix

1. **Hip (needed):** mount each hip servo the other way round, so the long end of the case
   points backward. In the CAD what-if (`--flip-hips`), the hip clears forward to -90 deg
   apart from a 12 mm^3 graze of the servo mount on a spacer bar, and backward travel
   becomes limited to about +20 deg. The moves never use more than +1 deg backward, so every
   move is down to that 12 mm^3 graze at the hips (from up to 2,265 mm^3). Alternatively, keep the servo and move the thigh bracket's
   spacer bars and plate joggle more than 38 mm below the hip axis (the case corner radius).
2. **Ankle (recommended):** move the shin's bottom spacer bar about 4 mm up (away from the
   ankle axis), or trim the foot's servo mount corner. Otherwise set the ankle limit to +/-32
   deg and retune the walk.
3. **Knee (minor):** round the bottom corners of the thigh bracket plates to under 19 mm
   radius from the knee axis, or move the shin's top spacer bar 2 mm down.

These findings come from the CAD. Before changing parts, check the hip by hand on the real
robot: with the servos limp, swing a leg forward and note the angle where the bracket
touches the hip servo.
