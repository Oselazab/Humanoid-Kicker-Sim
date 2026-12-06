# Electronics & Carrier Board Guide

**Board:** `Humanoid_vA_BuckModules` (Rev A) — 70 × 100 mm chest-mounted carrier PCB  
**Controller:** ESP32 (`NodeMCU-32S`, 38-pin)

The carrier board hosts the ESP32, a 16-channel PCA9685 PWM driver, three ADS1115 16-bit ADCs for servo potentiometer wiper feedback, an MPU-6050 IMU, and dual high-current buck converter rails. All peripherals share a single I²C bus, reserving the ESP32's internal ADC exclusively for battery voltage monitoring.

---

## 1. Power Architecture

```
2S 18650 Pack (7.4–8.4 V, ≥20 A high-drain)
  └── F_MAIN (10 A fuse) ──► Q1 (Reverse-Polarity P-MOSFET) ──► V_BAT_PROT
        ├── Buck A (5.8 V, ≥10 A) ──► V_SERVO_A ──► CH0–5  (Left Leg + Left Arm)
        ├── Buck B (5.8 V, ≥10 A) ──► V_SERVO_B ──► CH6–11 (Right Leg + Right Arm)
        └── 1 A PTC ──► SS34 ──► 470 µF ──► 5 V Buck (LDO/MP1584) ──► ESP32 5V ──► 3V3 (I²C rail)
```

Splitting the servos across two independent buck rails ensures that during a right-foot kick, the stance leg (Bank A) and kicking leg (Bank B) draw peak current from separate regulators.

### Power Design & Assembly Notes

- **Servo Rail Voltage & TVS Protection:** Set Buck A and Buck B to **5.8 V**, or replace the `P6KE6.8A` TVS diodes (`D_TVS_A/B`, 5.8 V stand-off) with **`P6KE7.5A`** (6.4 V stand-off) to safely run at **6.0 V** without diode leakage or heating. The MG996R is rated up to 7.2 V. Note that the MuJoCo model assumes 6.0 V (1.079 N·m stall); at 5.8 V (~1.04 N·m), re-verify with `mujoco/tools/robustness.py`.
- **Buck Converter Sizing:** Use converters rated **≥10 A** (e.g., XL4016 / 300 W class), not LM2596 or mini-360 modules. Each MG996R stalls at ~2.5 A at 6 V, and a single bank can draw 8–12 A peaks during kicks or stand-ups. Trim each buck on a bench supply before soldering/wiring into the board.
- **Logic 5 V Buck:** Use a low-dropout buck module (e.g., MP1584). After the SS34 diode drop, a battery sagging to 6.4 V under load leaves only ~5.9 V of input headroom.
- **PCB Copper Weight:** Fabricate with **2 oz copper**. The 45 mil servo-bank traces carry only ~3–4 A continuously on 1 oz copper, whereas holding the `READY` crouch loads the knees continuously. If using a 1 oz board, reinforce exposed bank traces with solder/wire.
- **Battery Protection:** Use high-drain 18650 cells (≥20 A discharge) with a 10 A `F_MAIN` fuse. Firmware rejects new moves below **6.6 V** and disables outputs (`LIMP`) below **6.0 V** (1 s rolling average via GPIO34) to protect packs without a BMS.

---

## 2. ESP32 Pinout & I²C Bus

### GPIO Assignments

| GPIO | Function | Notes |
|---|---|---|
| `21` / `22` | I²C `SDA` / `SCL` | 2.2 kΩ pull-ups on carrier board (see I²C note below) |
| `4` | PCA9685 `OE` (active LOW) | 10 kΩ pull-up keeps servos off at boot until initial targets are loaded |
| `34` | Battery Voltage Sense | 47 kΩ / 12 kΩ divider (`Vbat = Vpin × 4.917`) |
| `2` | Status LED (Blue) | Solid = active, slow blink = limp, fast blink = low battery or missing I²C device |

### I²C Device Map

| Device | Address | Configuration |
|---|---|---|
| PCA9685 (16-ch PWM) | `0x40` | Default |
| ADS1115 #0 (Wipers CH0–3) | `0x48` | `ADDR → GND` |
| ADS1115 #1 (Wipers CH4–7) | `0x49` | `ADDR → 3V3` |
| ADS1115 #2 (Wipers CH8–11) | `0x4A` | `ADDR → SDA` |
| MPU-6050 (6-axis IMU) | `0x68` | Default |

> **Hardware Checklist:**
> - **I²C Pull-ups:** Most breakout boards include their own pull-ups. Combined with the carrier board's 2.2 kΩ resistors, total pull-up resistance drops to ~1 kΩ. Remove pull-ups on the breakouts or change the carrier board's resistors to 4.7 kΩ.
> - **PCA9685 `OE` Pin:** Some PCA9685 breakouts tie `OE` to `GND` via a pull-down resistor, forming a mid-rail divider with the carrier's 10 kΩ pull-up and causing boot twitching. Remove the breakout's pull-down resistor if present.
> - **PCA9685 `V+` Terminal:** Leave the breakout's own `V+` screw terminal unconnected; servo power is routed through the carrier board.

---

## 3. Servo Channel Mapping

Board channel `n` corresponds to header `J_SRVn`, PCA9685 output `n`, and ADS1115 `#(n/4)` input `A(n%4)`. The mapping is defined in `JOINT_CH` inside [`firmware/humanoid_kicker_esp32/config.h`](../firmware/humanoid_kicker_esp32/config.h).

| Ch | Bank | Joint | Wiper ADC | | Ch | Bank | Joint | Wiper ADC |
|---:|:---:|---|---|---|---:|:---:|---|---|
| 0 | A | `hip_pitch_l` | `0x48` A0 | | 6 | B | `hip_pitch_r` | `0x49` A2 |
| 1 | A | `knee_pitch_l` | `0x48` A1 | | 7 | B | `knee_pitch_r` | `0x49` A3 |
| 2 | A | `ankle_pitch_l` | `0x48` A2 | | 8 | B | `ankle_pitch_r` | `0x4A` A0 |
| 3 | A | `shoulder_pitch_l` | `0x48` A3 | | 9 | B | `shoulder_pitch_r` | `0x4A` A1 |
| 4 | A | `elbow_pitch_l` | `0x49` A0 | | 10 | B | `elbow_pitch_r` | `0x4A` A2 |
| 5 | A | *Spare (future hip roll)* | `0x49` A1 | | 11 | B | *Spare (future hip roll)* | `0x4A` A3 |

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

- **Front-End Conditioning:** Each wiper passes through a voltage divider, a 100 nF RC filter, and a `BAT54S` Schottky clamp (−0.3 V to 3.6 V) into an ADS1115 channel.
- **Critical BOM Override:** Fit **22 kΩ (`R_FBTn`) / 100 kΩ (`R_FBBn`)** instead of 2.2 kΩ / 10 kΩ. Because the MG996R's internal pot (~5 kΩ) is also the servo's own closed-loop sensor, a 12.2 kΩ load pulls the wiper down and introduces angular offset. Using 22 kΩ / 100 kΩ preserves the exact divider ratio (`0.820`), raises load impedance to 122 kΩ, and sets the low-pass corner to ~88 Hz (well above the 20 Hz telemetry rate).
- **ADC Sampling:** All three ADS1115 chips run in parallel at ±4.096 V, 860 SPS (single-shot), refreshing all 12 channels every ~6 ms (125 µV/count at ADC, 153 µV/count at wiper).
- **Bench Validation (Modified MG996R at 5 V):** Measured 1.29 V at 60°, 1.75 V at 90°, and 2.22 V at 120° (~15.6 mV/deg, ±1° repeatability), with 3.5 V at manual end-stop. Scaled to a 5.8 V rail, 0–180° spans ~0.4–3.65 V at the wiper (0.33–3.0 V at the ADC) and 3.33 V at the extreme—safely below the 3.6 V clamp. At 6.0 V (with `P6KE7.5A` TVS), the active 0–180° range remains ≤3.1 V at the ADC.
- **Fault Handling:** Firmware applies a 3-sample median filter per wiper and refuses to energize if any channel reads outside `WIPER_MIN_RAW`–`WIPER_MAX_RAW` (detecting broken or unplugged wiper leads).

---

## 5. First Power-Up Checklist

1. Verify rail-to-ground continuity on `V_BAT_PROT`, `V_SERVO_A`, `V_SERVO_B`, `5V`, and `3V3`.
2. Trim Buck A, Buck B (5.8 V or 6.0 V), and the 5 V logic buck **off-board** before installation.
3. Power up using a bench supply limited to **1 A** with no modules populated, verifying all rails.
4. Populate the ESP32, PCA9685, ADS1115s, and MPU-6050, then run the firmware serial boot scan to confirm all five I²C addresses (`0x40`, `0x48`, `0x49`, `0x4A`, `0x68`).
