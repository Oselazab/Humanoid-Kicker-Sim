# Design calculations

Sizing of the servos, the supply and the joint feedback. Servo torque and speed come from `mujoco/tools/sizing.py`; run `python tools/sizing.py` inside `mujoco/` to print them again. Nothing here is measured on the finished robot unless it says so.

## 1. Servo torque

MG996R at 6 V, data sheet: 1.079 N·m stall torque, 7.48 rad/s without load.

**Knee, by hand.** Thigh and shin are 85 mm. In the crouch before the kick each is tilted 29.5°, so the knee sits 85 × sin 29.5° = 42 mm in front of the hip and ankle. Standing on one leg, the knee carries everything above it, 1.98 − 0.06 − 0.14 = 1.78 kg:

1.78 kg × 9.81 m/s² × 0.042 m = **0.73 N·m, 68 % of stall**, factor 1.5.

On both legs the load halves, and the ankle takes a part of it by moving the pressure point under the foot. The simulation gives 0.17 N·m.

**Simulated peaks**, 20 ms mean, larger of left and right:

| Joint | Standing | Walking | Kicking |
|---|---:|---:|---:|
| Hip | 0.13 N·m | 0.93 | 1.08 |
| Knee | 0.17 | 1.08 | 1.01 |
| Ankle | 0.19 | 1.08 | 0.94 |

RMS torque in the walk and the kick is 0.30 to 0.45 N·m for these joints. The walk and the kick reach the limit of the servo, so there is no reserve for a heavier robot. This matches the mass test: with 200 g more, 18 of 64 kicks stay up.

## 2. Servo speed

**Swing leg, by hand.** Thigh 0.111 kg at 55 mm, shin 0.058 kg at 128 mm, foot 0.140 kg at 181 mm from the hip, plus their own inertia: about 0.0061 kg·m². The model adds 0.0015 kg·m² for the motor and gears. At stall torque this reaches 7.48 rad/s in 0.0076 × 7.48 / 1.079 = 0.05 s, so the 0.15 s strike has time to reach full servo speed.

**Limit of the model.** The simulation allows full torque at any speed. In the strike the hip needs both at once, which a real motor cannot give: its torque falls in a straight line to zero at no-load speed. With that limit on every servo:

| | Full torque at any speed | Torque falls with speed |
|---|---:|---:|
| Ball speed | 1.51 m/s | 1.21 m/s |
| Ball travel | 2.0 m | 1.6 m |
| Varied kicks that stay up | 63 of 64 | 63 of 64 |

The 10-step walk also stays up with this limit: 0.42 m instead of 0.47 m, largest tilt 20° instead of 13°. The 60 matches were not repeated with it.

## 3. Supply

Servo current is estimated from torque: 2.5 A at stall, in proportion below it.

| One side of the body | Current |
|---|---:|
| Standing | 1.1 A |
| Kick, peak | 5.0 A |
| Walk, peak | 5.6 A |
| All five servos blocked | 12.5 A |
| Converter (XL4016) | 8 A |
| Main track, 2.2 to 2.6 mm on 1 oz copper, 20 °C rise | about 6 A |

- A blocked side asks for more than the converter and the bare tracks can carry. Lay copper wire along the main tracks and stop a blocked joint in firmware.
- The 15 A main fuse protects the battery wiring, not a single side.
- Battery in the walk: 3.9 A × 5.8 V / 0.85 = 26 W, or 2.4 A at 11.1 V. With 80 % of a 1.5 Ah pack: about 30 minutes. The 85 % efficiency is an assumption.
- A 2-cell pack falls to 6 V. A step-down converter needs more input than its 5.8 V output, so the board uses 3 cells (9.9 to 12.6 V).

## 4. Joint feedback

A fourth wire brings out the wiper of the servo's own potentiometer, about 5 kΩ.

- **Range:** 0 to 180° gives about 0.4 to 3.65 V at 5.8 V supply. 100 / (22 + 100) = 0.82 brings it to 0.33 to 3.0 V for the ESP32.
- **Load error:** the source resistance of the wiper is 5 kΩ × x(1 − x). At 90° it is 1.14 kΩ. A 12.2 kΩ divider pulls the signal down by 8.5 %, which is 9.6°. A 122 kΩ divider gives 0.9 %, or 1.0°. The servo steers with the same signal, so this error also moves the joint.
- **Filter:** 22 kΩ parallel to 100 kΩ is 18 kΩ. With 100 nF the corner is 88 Hz, above the 20 Hz telemetry.
- **Measured on the bench at 5 V:** 1.29, 1.75 and 2.22 V at 60, 90 and 120°, so 15.6 mV per degree.

## 5. Budget plan

| Group | Total, EGP | To buy, EGP |
|---|---:|---:|
| Power, charger and circuit board | 3,780 | 1,580 |
| Mechanics | 3,700 | 3,700 |
| Servos and brackets | 3,345 | 2,120 |
| Camera and field | 2,350 | 650 |
| Wiring and reserve | 1,750 | 1,750 |
| Control and sensors | 1,357 | 22 |
| **Total** | **16,282** | **9,822** |

This is the plan, not receipts. It was made before the final board: it still lists three servo converters and two 18650 cells, while the board uses two converters and a 3-cell LiPo.
