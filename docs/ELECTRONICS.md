# Electronics & Carrier Board Guide

**Board:** `Humanoid_vB_BuckModules` (Rev B) — 152 × 112 mm, 2-layer, 1 oz, no plated holes  
**Controller:** ESP32 (`NodeMCU-32S`, 38-pin)

The carrier board hosts the ESP32, a 16-channel PCA9685 PWM driver, two 74HC4051 analog multiplexers for servo potentiometer wiper feedback, an ADXL345 accelerometer, and dual high-current buck converter rails. The PCA9685 and ADXL345 share one I²C bus; the wipers and the battery voltage use the ESP32's ADC1. Every part is stocked by Makers Electronics (checked 2026-12-15; product pages are in the board project's `data/bom.csv`).

---

## 1. Power Architecture

```
3S LiPo (11.1 V nominal, 12.6 V full) on J_BAT (KF2EDGR-5.08-4P: 1-2 = +, 3-4 = GND)
  └── F_MAIN (15 A fuse) ──► Q1 (Reverse-Polarity P-MOSFET) ──► V_BAT_PROT
        ├── Buck A (5.8 V, ≥10 A) ──► V_SERVO_A ──► CH0–5  (Left Leg + Left Arm)
        ├── Buck B (5.8 V, ≥10 A) ──► V_SERVO_B ──► CH6–11 (Right Leg + Right Arm)
        └── 1.1 A PTC ──► SS36 ──► 470 µF ──► 5 V Buck (LDO/MP1584) ──► ESP32 5V ──► 3V3 (I²C rail)
```

Splitting the servos across two independent buck rails ensures that during a right-foot kick, the stance leg (Bank A) and kicking leg (Bank B) draw peak current from separate regulators.

### Power Design & Assembly Notes

- **Servo Rail Voltage:** Set Buck A and Buck B to **5.8–6.0 V**. Rev B has no TVS diodes on the servo rails. The MG996R is rated up to 7.2 V. Note that the MuJoCo model assumes 6.0 V (1.079 N·m stall); at 5.8 V (~1.04 N·m), re-verify with `mujoco/tools/robustness.py`.
- **Buck Converter Sizing:** Use converters rated **≥10 A** (e.g., XL4016 / 300 W class), not LM2596 or mini-360 modules. Each MG996R stalls at ~2.5 A at 6 V, and a single bank can draw 8–12 A peaks during kicks or stand-ups. Trim each buck on a bench supply before soldering/wiring into the board.
- **Logic 5 V Buck:** Must accept the full 12.6 V battery voltage (e.g., MP1584).
- **Power Terminals:** All power wiring uses pluggable KF2EDGR-5.08 terminals (the Makers photo shows header and plug as one item; confirm when buying). `J_BAT`, `J_BKA_*` and `J_BKB_*` are 4-pin: **1-2 = +, 3-4 = GND**. `J_BK5_*` are 2-pin: **1 = +, 2 = GND**. Each pin is rated 10 A, so wire **both** pins of each pair (up to 2.5 mm² per pin). The plugs fit any header with the same pin count, and all four on the left edge are 4-pin: label the plugs, because battery voltage plugged into `A OUT` reaches the servos.
- **PCB Copper Weight:** The main rails are 2.2–2.6 mm wide on 1 oz copper, roughly 6 A for a 20 °C rise bare. Their tracks on the bottom side have no solder mask: add solder along them, with copper wire laid in it for high loads (solder alone conducts about 8 times worse than copper). The 15 A fuse does not protect the bare tracks.
- **Battery Protection:** Firmware rejects new moves below **9.9 V** and disables outputs (`LIMP`) below **9.0 V** (1 s rolling average via GPIO34).

---

## 2. ESP32 Pinout & I²C Bus

### GPIO Assignments

| GPIO | Function | Notes |
|---|---|---|
| `21` / `22` | I²C `SDA` / `SCL` | Pull-ups come from the modules (see I²C note below) |
| `4` | PCA9685 `OE` (active LOW) | 10 kΩ pull-up keeps servos off at boot until initial targets are loaded |
| `34` | Battery Voltage Sense | 47 kΩ / 12 kΩ divider (`Vbat = Vpin × 4.917`) |
| `25` / `26` / `27` | Mux select `S0` / `S1` / `S2` | Shared by both 74HC4051 |
| `32` / `33` | Mux A / mux B output `Z` | ADC1_CH4 / ADC1_CH5 (ADC1 keeps working with Wi-Fi on) |
| `2` | Status LED (Blue) | Solid = active, slow blink = limp, fast blink = low battery or missing I²C device |

### I²C Device Map

| Device | Address | Configuration |
|---|---|---|
| PCA9685 (16-ch PWM) | `0x40` | Default |
| ADXL345 (accelerometer) | `0x53` | `SDO → GND`, `CS → 3V3` |

ADXL345 module header order: 1 GND, 2 VCC, 3 CS, 4 INT1, 5 INT2, 6 SDO, 7 SDA, 8 SCL.

> **Hardware Checklist:**
> - **I²C Pull-ups:** The PCA9685 and ADXL345 modules include their own pull-ups, so leave `R_SDA` / `R_SCL` (2.2 kΩ) unpopulated.
> - **ESP32 board:** 38-pin board. Carrier v3 has holes for 25.4 mm and 22.86 mm between the pin rows; v2 and older only fit 25.4 mm.
> - **PCA9685 `OE` Pin:** Some PCA9685 breakouts tie `OE` to `GND` via a pull-down resistor, forming a mid-rail divider with the carrier's 10 kΩ pull-up and causing boot twitching. Remove the breakout's pull-down resistor if present.
> - **PCA9685 `V+` Terminal:** Leave the breakout's own `V+` screw terminal unconnected; servo power is routed through the carrier board.

---

## 3. Servo Channel Mapping

Board channel `n` corresponds to header `J_SRVn`, PCA9685 output `n`, and input `Y(n%6)` of wiper mux A (`n` < 6) or B. The mapping is defined in `JOINT_CH` inside [`firmware/humanoid_kicker_esp32/config.h`](../firmware/humanoid_kicker_esp32/config.h).

| Ch | Bank | Joint | Wiper ADC | | Ch | Bank | Joint | Wiper ADC |
|---:|:---:|---|---|---|---:|:---:|---|---|
| 0 | A | `hip_pitch_l` | mux A Y0 | | 6 | B | `hip_pitch_r` | mux B Y0 |
| 1 | A | `knee_pitch_l` | mux A Y1 | | 7 | B | `knee_pitch_r` | mux B Y1 |
| 2 | A | `ankle_pitch_l` | mux A Y2 | | 8 | B | `ankle_pitch_r` | mux B Y2 |
| 3 | A | `shoulder_pitch_l` | mux A Y3 | | 9 | B | `shoulder_pitch_r` | mux B Y3 |
| 4 | A | `elbow_pitch_l` | mux A Y4 | | 10 | B | `elbow_pitch_r` | mux B Y4 |
| 5 | A | *Spare (future hip roll)* | mux A Y5 | | 11 | B | *Spare (future hip roll)* | mux B Y5 |

### 4-Pin Servo Header (`J_SRVn`)

| Pin | Signal | Wire Color |
|---:|---|---|
| 1 | `GND` | Brown |
| 2 | `V_SERVO` | Red |
| 3 | `PWM` | Orange |
| 4 | `WIPER` | 4th soldered lead |

> **Warning:** Crimp all four wires into a keyed 4-pin housing and clearly mark Pin 1. Plugging a standard 3-pin servo connector onto pins 2–4 connects servo supply power directly to the PWM line.

---

## 4. Potentiometer Wiper Feedback

Each MG996R servo is modified with a 4th wire soldered directly to its internal potentiometer wiper, giving the ESP32 real joint-angle telemetry.

- **Front-End Conditioning:** Each wiper passes through a voltage divider, a 100 nF RC filter, and a `BAT54S` Schottky clamp (−0.3 V to 3.6 V) into a 74HC4051 input.
- **Divider Values:** Fit **22 kΩ (`R_FBTn`) / 100 kΩ (`R_FBBn`)** instead of 2.2 kΩ / 10 kΩ. Because the MG996R's internal pot (~5 kΩ) is also the servo's own closed-loop sensor, a 12.2 kΩ load pulls the wiper down and introduces angular offset. Using 22 kΩ / 100 kΩ preserves the exact divider ratio (`0.820`), raises load impedance to 122 kΩ, and sets the low-pass corner to ~88 Hz (well above the 20 Hz telemetry rate).
- **ADC Sampling:** Both 74HC4051 muxes step together through Y0–Y5, one input per millisecond with a 10 µs settling time, so all 12 channels refresh every ~6 ms. The ESP32 reads the two mux outputs in millivolts using its factory ADC calibration. Expect roughly ±1.5° after calibration. The ADC is most accurate from about 0.15 to 2.45 V; accuracy drops above that (joint angles beyond roughly 0.9 rad towards the high-voltage end).
- **Bench Validation (Modified MG996R at 5 V):** Measured 1.29 V at 60°, 1.75 V at 90°, and 2.22 V at 120° (~15.6 mV/deg, ±1° repeatability), with 3.5 V at manual end-stop. Scaled to a 5.8 V rail, 0–180° spans ~0.4–3.65 V at the wiper (0.33–3.0 V at the ADC) and 3.33 V at the extreme—safely below the 3.6 V clamp. At 6.0 V, the active 0–180° range remains ≤3.1 V at the ADC.
- **Fault Handling:** Firmware applies a 3-sample median filter per wiper and refuses to energize if any channel reads outside `WIPER_MIN_MV`–`WIPER_MAX_MV` (250–3100 mV) (detecting broken or unplugged wiper leads).

---

## 5. First Power-Up Checklist

1. Verify rail-to-ground continuity on `V_BAT_PROT`, `V_SERVO_A`, `V_SERVO_B`, `5V`, and `3V3`.
2. Trim Buck A, Buck B (5.8 V or 6.0 V), and the 5 V logic buck **off-board** before installation.
3. Power up using a bench supply limited to **1 A** with no modules populated, verifying all rails.
4. Populate the ESP32, PCA9685, and ADXL345, then run the firmware serial boot scan to confirm both I²C addresses (`0x40`, `0x53`). Send `RAW 1` and check that every connected wiper reads between 250 and 3100 mV.
