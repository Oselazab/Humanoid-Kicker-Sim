// Every adjustable value of humanoid_servo_zero, in one list. The page /settings is built from this
// list, so a new line here also appears there. Values changed on the page are kept in flash; the
// numbers below are only the defaults. Pure data, no Arduino calls. Handled by settings_store.h.
#pragma once
#include <stdint.h>

#define SF_LIVE 0      // may change while servos hold (never during a movement)
#define SF_OFF  1      // all servos must be off
#define SF_BOOT 2      // servos off, used after a restart
#define SF_OUT  4      // GPIO used as output
#define SF_ADC  8      // GPIO used as analog input (ADC1, the other converter does not work with Wi-Fi)

// Pages divide a servo's travel at 90 degrees = 1500 us.
#define HARD_US_MIN 400
#define HARD_US_MAX 2600

//  X(type, name, group, label, unit, default, min, max, flags)     type: F = float, I = int32_t
#define SETTINGS(X) \
  X(F, RAMP_US_PER_S,      "Movement", "Speed of single joints (330 is about 30 deg/s)", "us/s", 330, 20, 2000, SF_LIVE) \
  X(F, PROBE_DEG,          "Movement", "Direction check and feedback measurement: how far to move", "deg", 17.2, 5, 30, SF_LIVE) \
  X(I, TEST_US,            "Movement", "Servo test: travel to each side (150 is about 13 deg)", "us", 150, 50, 400, SF_LIVE) \
  X(I, SETTLE_MS,          "Movement", "Wait after arriving, in the tests", "ms", 500, 50, 5000, SF_LIVE) \
  X(I, STAND_GAP_MS,       "Movement", "Standing pose: pause between switching servos on", "ms", 400, 0, 5000, SF_LIVE) \
  X(F, LEG_FULL_SPEED,     "Whole moves", "Joint speed at 100 % (7.48 = simulated servo)", "rad/s", 7.48, 0.5, 15, SF_LIVE) \
  X(F, LEG_GLIDE_DEG_S,    "Whole moves", "Speed to the first position of a move", "deg/s", 30, 5, 120, SF_LIVE) \
  X(F, LEG_RAMP_S,         "Whole moves", "Time to speed up and slow down", "s", 0.4, 0.05, 5, SF_LIVE) \
  X(F, LEG_CYCLE_S,        "Whole moves", "Lift, swing and squat: time of one cycle at 100 %", "s", 0.8, 0.2, 20, SF_LIVE) \
  X(I, LEG_POWER_GAP_MS,   "Whole moves", "Power the legs: pause between switching servos on", "ms", 300, 0, 5000, SF_LIVE) \
  X(F, LEG_BLOCK_DEG,      "Safety", "Move stops when a measured joint is this far behind", "deg", 15, 5, 60, SF_LIVE) \
  X(I, LEG_BLOCK_MS,       "Safety", "... for this long", "ms", 500, 100, 5000, SF_LIVE) \
  X(F, SWEEP_BLOCK_DEG,    "Safety", "Limit test stops when a measured joint is this far behind", "deg", 15, 5, 60, SF_LIVE) \
  X(I, SWEEP_BLOCK_MS,     "Safety", "... for this long", "ms", 500, 100, 5000, SF_LIVE) \
  X(F, SWEEP_MIN_RATIO,    "Safety", "Limit test: measured share of the travel that counts as OK", "", 0.6, 0.2, 1, SF_LIVE) \
  X(F, LIMIT_MARGIN_DEG,   "Safety", "Limits are saved this much before the position", "deg", 2, 0, 15, SF_LIVE) \
  X(I, PAGE_LOST_HOLD_MS,  "Safety", "No page: stop moving after", "ms", 2000, 500, 10000, SF_LIVE) \
  X(I, PAGE_LOST_OFF_MS,   "Safety", "No page: servos off after", "ms", 30000, 2000, 600000, SF_LIVE) \
  X(F, VBAT_SCALE,         "Supply", "Voltage divider ratio (47k/12k = 4.917)", "", 4.9166667, 1, 20, SF_OFF) \
  X(F, VBAT_PRESENT_V,     "Supply", "Below this there is no supply on the board", "V", 2, 0.5, 6, SF_OFF) \
  X(F, VBAT_CUTOFF_V,      "Supply", "Servos switch off below", "V", 9, 4, 15, SF_OFF) \
  X(F, VBAT_LOW_V,         "Supply", "Servos do not switch on below", "V", 9.9, 4, 15, SF_OFF) \
  X(F, VBAT_HIGH_V,        "Supply", "Servos do not switch on above", "V", 13.5, 5, 15.4, SF_OFF) \
  X(I, WIPER_MIN_MV,       "Feedback", "Lowest valid feedback voltage", "mV", 250, 150, 1500, SF_OFF) \
  X(I, WIPER_MAX_MV,       "Feedback", "Highest valid feedback voltage", "mV", 3100, 1500, 3140, SF_OFF) \
  X(I, WIPER_MIN_HALF_MV,  "Feedback", "Smallest believable change over 0.5 rad", "mV", 100, 20, 600, SF_LIVE) \
  X(I, TEST_MV_EXPECT,     "Feedback", "Change expected in the servo test", "mV", 240, 40, 1500, SF_LIVE) \
  X(F, LEG_L1_MM,          "Leg geometry", "Thigh length", "mm", 85, 30, 300, SF_OFF) \
  X(F, LEG_L2_MM,          "Leg geometry", "Shin length", "mm", 85, 30, 300, SF_OFF) \
  X(F, HIP_FWD_DEG,        "Leg geometry", "Hip forward, when the page gives no value (CAD contact at 20)", "deg", 17, 5, 85, SF_LIVE) \
  X(F, HIP_BACK_DEG,       "Leg geometry", "Hip backward, largest angle", "deg", 20, 0, 60, SF_LIVE) \
  X(F, KNEE_MAX_DEG,       "Leg geometry", "Knee, largest bend", "deg", 88, 10, 130, SF_LIVE) \
  X(F, ANKLE_MAX_DEG,      "Leg geometry", "Ankle, largest angle each way (CAD contact at 33)", "deg", 32, 5, 80, SF_LIVE) \
  X(F, LEG_SOFT_DEG,       "Leg geometry", "Foot in the air: this much over a limit is cut off, not refused", "deg", 3, 0, 15, SF_LIVE) \
  X(F, PCA_OSC_HZ,         "Servo driver", "PCA9685 oscillator. Changing it shifts every saved zero", "Hz", 25000000, 20000000, 30000000, SF_OFF) \
  X(I, SERVO_FRAME_HZ,     "Servo driver", "Pulse rate", "Hz", 50, 40, 100, SF_OFF) \
  X(I, ADDR_PCA9685,       "Servo driver", "PCA9685 I2C address (64 = 0x40)", "", 64, 64, 119, SF_BOOT) \
  X(I, I2C_HZ,             "Servo driver", "I2C speed", "Hz", 400000, 50000, 1000000, SF_BOOT) \
  X(I, PIN_I2C_SDA,        "Board pins", "I2C SDA", "GPIO", 21, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_I2C_SCL,        "Board pins", "I2C SCL", "GPIO", 22, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_PCA_OE,         "Board pins", "PCA9685 output enable (low = servos on)", "GPIO", 4, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_STAT_LED,       "Board pins", "Status LED", "GPIO", 2, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_VBAT_SENSE,     "Board pins", "Supply voltage", "GPIO", 34, 0, 39, SF_BOOT | SF_ADC) \
  X(I, PIN_MUX_S0,         "Board pins", "Feedback multiplexer S0", "GPIO", 25, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_MUX_S1,         "Board pins", "Feedback multiplexer S1", "GPIO", 26, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_MUX_S2,         "Board pins", "Feedback multiplexer S2", "GPIO", 27, 0, 39, SF_BOOT | SF_OUT) \
  X(I, PIN_MUXA_Z,         "Board pins", "Feedback multiplexer A (inputs 0-5)", "GPIO", 32, 0, 39, SF_BOOT | SF_ADC) \
  X(I, PIN_MUXB_Z,         "Board pins", "Feedback multiplexer B (inputs 6-11)", "GPIO", 33, 0, 39, SF_BOOT | SF_ADC)

#define ST_F float
#define ST_I int32_t
#define X(t, name, g, l, u, def, lo, hi, fl) static ST_##t name = def;
SETTINGS(X)
#undef X
