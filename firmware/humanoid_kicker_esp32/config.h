// Robot-specific settings for the Humanoid_vA_BuckModules carrier board (Rev A).
// Edit these, not the main sketch.
#pragma once

// ---- Wi-Fi ----------------------------------------------------------------
// Leave WIFI_SSID empty: the robot makes its own access point (laptop joins it,
// robot is 192.168.4.1). Set it to join the field router instead (needed when one
// vision laptop broadcasts the state to every team).
#define WIFI_SSID      ""
#define WIFI_PASSWORD  ""
#define AP_SSID        "KICKER-10"          // match the robot's chest marker id
#define AP_PASSWORD    "mec356kick"
#define UDP_PORT       4210

// ---- Board pins (fixed by the PCB) -----------------------------------------
#define PIN_I2C_SDA     21    // shared I2C bus: PCA9685, 3x ADS1115, MPU-6050
#define PIN_I2C_SCL     22
#define I2C_HZ          400000
#define PIN_PCA_OE      4     // active LOW; the board's 10k pull-up keeps servos off at boot
#define PIN_STAT_LED    2     // blue LED, active HIGH
#define PIN_VBAT_SENSE  34    // battery through 47k/12k

#define I2C_ADDR_PCA9685  0x40
static const uint8_t ADS_ADDR[3] = {0x48, 0x49, 0x4A};   // board CH0-3, CH4-7, CH8-11
#define I2C_ADDR_MPU6050  0x68

// ---- Joint -> board channel ------------------------------------------------
// Joint order as in moves.h: hip L, hip R, knee L, knee R, ankle L, ankle R,
// shoulder L, shoulder R, elbow L, elbow R.
// Bank A (Buck A, CH0-5) = left leg + left arm, Bank B (Buck B, CH6-11) = right side,
// so in a right-foot kick the standing leg and the kicking leg are on different bucks.
// CH5 and CH11 are spare. Channel n is servo header J_SRVn, PCA9685 output n and
// ADS1115 #(n/4) input A(n%4) on this board, so one number covers PWM and wiper.
static const uint8_t JOINT_CH[10] = {
  0,  6,     // hip L, hip R
  1,  7,     // knee L, knee R
  2,  8,     // ankle L, ankle R
  3,  9,     // shoulder L, shoulder R
  4, 10      // elbow L, elbow R
};

// ---- Servos (MG996R 180 deg) on the PCA9685 --------------------------------
// Pulse width at joint angle 0 (the CAD zero pose). Set each one so the joint sits at 0.
static const int SERVO_CENTER_US[10] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
// +1 or -1: which way the horn turns for a positive joint angle (mirror-mounted servos are -1).
static const int SERVO_DIR[10] = {1, -1, 1, -1, 1, -1, 1, -1, 1, -1};
#define SERVO_US_PER_RAD   636.6f            // 2000 us over 180 deg (500..2500 us)
#define SERVO_US_MIN       500
#define SERVO_US_MAX       2500
// The PCA9685's internal oscillator is nominally 25 MHz but varies by about +/-8 %,
// which shifts every pulse width by the same amount. Measure the frame rate on any
// servo signal pin (multimeter Hz range or scope) while this is still 25000000, and set
//   PCA_OSC_HZ = measured_Hz * 4096 * 122
// e.g. 51.8 Hz measured -> 25 886 515.
#define PCA_OSC_HZ   25000000UL
#define SERVO_FRAME_HZ 50

// ---- Wiper feedback (4th wire) on 3x ADS1115 --------------------------------
// Each wiper goes through a 22k/100k divider (gain 100/122 = 0.820), a 100 nF filter
// (about 88 Hz) and a BAT54S clamp to an ADS1115 input. The ADS1115 runs at +/-4.096 V
// full scale, 860 SPS, single-shot: 1 count = 125 uV at the ADC = 152.5 uV at the wiper.
// Each channel is the median of its last 3 samples, which drops single-sample glitches.
#define FB_DIVIDER_GAIN   (100.0f / 122.0f)
// Two-point calibration per joint: raw ADS1115 count at joint angle 0 and at +0.5 rad.
// Measure with "RAW 1" (telemetry then shows raw counts). Until then the defaults come
// from a bench test of one modified MG996R (Arduino Nano, 5 V supply): 1.75 V at the
// 90 deg command (joint angle 0), 15.6 mV/deg, scaled to the 5.8 V servo rail and the
// 22k/100k divider: 13310 counts at 0 and 3390 counts per 0.5 rad. Every servo differs
// by a few degrees, so calibrate before trusting the angles.
static const int32_t WIPER_ADC_AT_0[10]    = {13310, 13310, 13310, 13310, 13310, 13310, 13310, 13310, 13310, 13310};
static const int32_t WIPER_ADC_AT_HALF[10] = {16700,  9920, 16700,  9920, 16700,  9920, 16700,  9920, 16700,  9920};
// Readings outside this window are treated as a bad wiper contact (the bench test saw a
// single 0 reading). Full servo travel is about 2700..24000 counts and the hand-turned
// extreme was 26600. A move is refused if a joint's wiper is outside the window.
#define WIPER_MIN_RAW   800
#define WIPER_MAX_RAW   27500

// ---- Battery (2S 18650) ----------------------------------------------------
#define VBAT_SCALE        (59.0f / 12.0f)    // 47k/12k divider: Vbat = Vpin * 4.917
#define VBAT_CAL          1.00f              // trim so the reading matches a multimeter
#define VBAT_LOW_V        6.6f               // below this (1 s average): refuse new moves
#define VBAT_CUTOFF_V     6.0f               // below this (1 s average): go limp (3.0 V/cell)

// ---- Fall stop (MPU-6050) --------------------------------------------------
// Go limp when the body tilts more than FALL_TILT_DEG from upright for FALL_MS, so the
// servos don't stall against the floor. Off by default: first set which accelerometer
// axis points up when the robot stands (check with the STAT line, "tilt" should be
// near 0 standing), then set FALL_STOP to 1.
#define FALL_STOP         0
#define IMU_UP_AXIS       2      // 0 = X, 1 = Y, 2 = Z of the GY-521 board
#define IMU_UP_SIGN       1      // +1 or -1
#define FALL_TILT_DEG     55.0f
#define FALL_MS           150

#define PLAY_HZ        200     // keyframe interpolation / speed limit rate
#define TELEMETRY_HZ   20
#define STATUS_HZ      1       // "STAT" line: battery volts, tilt, flags
