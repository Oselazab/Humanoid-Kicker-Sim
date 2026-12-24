// Leg kinematics and foot paths. Plain math, no Arduino calls, so it also runs in the PC tests.
//
// One leg seen from the side: thigh and shin 85 mm each by default, every joint turns about the sideways
// axis. Same model as src/kicker_autonomy/kicker_autonomy/leg_kinematics.py.
//   Foot position, in mm from where the foot is when the leg is straight:
//     x = forward, h = up (how much closer the ankle is to the hip).
//   Joint angles in rad: hip negative = leg forward, knee positive = bent, ankle positive = toes down.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "settings.h"
#include "sim_moves.h"

#define LEG_DEG         0.01745329f
#define HIP_BACK_MAX    (HIP_BACK_DEG * LEG_DEG)   // thigh reaches the servo mount near 27 deg (20 after turning the servo round)
#define KNEE_MAX        (KNEE_MAX_DEG * LEG_DEG)
#define LEG_SOFT        (LEG_SOFT_DEG * LEG_DEG)    // foot in the air: this much over a limit is cut off, not refused
#define ANKLE_MAX       (ANKLE_MAX_DEG * LEG_DEG)   // shin bar meets the foot at 33 deg

struct FootMm { float x, h, sole; };    // sole: pitch in rad, positive = toes down, 0 = level
struct LegQ { float hip, knee, ankle; };
enum IkResult : uint8_t { IK_OK, IK_TOO_FAR, IK_HIP_BACK, IK_KNEE, IK_HIP_FWD, IK_ANKLE };

inline FootMm legFk(const LegQ& q) {
  return { -LEG_L1_MM * sinf(q.hip) - LEG_L2_MM * sinf(q.hip + q.knee),
           LEG_L1_MM + LEG_L2_MM - LEG_L1_MM * cosf(q.hip) - LEG_L2_MM * cosf(q.hip + q.knee),
           q.hip + q.knee + q.ankle };
}

// Joint angles that put the foot at f. hipFwd = how far the hip may swing forward (rad, positive).
// onFloor = false: if the hip limit is in the way, the foot keeps its height and moves back
//   until the hip fits, and the sole keeps its angle only as far as the ankle can turn.
// onFloor = true: both of those are errors, because the feet cannot slide or tilt.
inline IkResult legIk(FootMm f, float hipFwd, bool onFloor, LegQ& q) {
  const float down = LEG_L1_MM + LEG_L2_MM - f.h;
  const float d2 = f.x * f.x + down * down;
  float c = (d2 - LEG_L1_MM * LEG_L1_MM - LEG_L2_MM * LEG_L2_MM) / (2 * LEG_L1_MM * LEG_L2_MM);
  if (c > 1.0005f || down <= 0) return IK_TOO_FAR;
  if (c > 1) c = 1;
  if (c < -1) return IK_KNEE;
  q.knee = acosf(c);
  q.hip = atan2f(-f.x, down) - atan2f(LEG_L2_MM * sinf(q.knee), LEG_L1_MM + LEG_L2_MM * cosf(q.knee));
  if (q.hip < -hipFwd - 1e-4f) {
    if (onFloor) return IK_HIP_FWD;
    c = (down - LEG_L1_MM * cosf(hipFwd)) / LEG_L2_MM;
    if (c > 1 || c < -1) return IK_TOO_FAR;
    q.hip = -hipFwd;
    q.knee = hipFwd + acosf(c);
  }
  if (q.hip > HIP_BACK_MAX) return IK_HIP_BACK;
  if (q.knee > KNEE_MAX) {
    if (onFloor || q.knee > KNEE_MAX + LEG_SOFT) return IK_KNEE;
    q.knee = KNEE_MAX;
  }
  q.ankle = f.sole - q.hip - q.knee;
  if (fabsf(q.ankle) > ANKLE_MAX) {
    if (onFloor) return IK_ANKLE;
    q.ankle = q.ankle > 0 ? ANKLE_MAX : -ANKLE_MAX;
  }
  return IK_OK;
}

// ---- Foot paths: s runs 0..1 over one cycle ------------------------------------------------
enum MoveType : uint8_t { MV_NONE, MV_STAND, MV_GOTO, MV_LIFT, MV_SWING, MV_SQUAT, MV_SIM };
static const char* const HAND_MOVES[] = {"", "stand", "goto", "lift", "swing", "squat"};   // same order as MoveType
struct MoveParams { MoveType type; float x, h, hipFwd; const SimMove* sim; };

inline const char* moveName(const MoveParams& m) { return m.type == MV_SIM ? m.sim->name : HAND_MOVES[m.type]; }
inline bool moveOnFloor(MoveType t) { return t == MV_SQUAT; }
inline bool simFitted(const MoveParams& m) { return m.sim->hipDeg * LEG_DEG > m.hipFwd; }
static SimMove customMove = {"", nullptr, 0, 0, 1, 0, 0};       // foot move sent by the PC, see pose_moves.h
static bool customOneLeg = false;
inline bool simOneLeg(const SimMove& m) { return &m == &customMove ? customOneLeg : !strcmp(m.name, "fixkick"); }   // simulated with the right leg, works for either
inline float simSeconds(const SimMove& m) { return m.keys[m.n - 1].t_ms / 1000.0f; }

// Foot of the simulated robot. If the move needs more hip than allowed, the path is moved (and
// scaled about its first point) into the as-built hip range; its shape stays the same.
inline FootMm simFoot(const MoveParams& m, int leg, float s) {
  const SimMove& mv = *m.sim;
  if (simOneLeg(mv)) leg = 1;
  const float t = s * mv.keys[mv.n - 1].t_ms;
  int i = 0; while (i < mv.n - 2 && t > mv.keys[i + 1].t_ms) i++;
  const SimKey &a = mv.keys[i], &b = mv.keys[i + 1];
  const float w = (t - a.t_ms) / (float)(b.t_ms - a.t_ms);
  FootMm f = {0.1f * (a.foot[leg][0] + w * (b.foot[leg][0] - a.foot[leg][0])),
              0.1f * (a.foot[leg][1] + w * (b.foot[leg][1] - a.foot[leg][1])),
              0.001f * (a.foot[leg][2] + w * (b.foot[leg][2] - a.foot[leg][2]))};
  if (simFitted(m)) {
    const float x0 = 0.1f * mv.keys[0].foot[0][0], h0 = 0.1f * mv.keys[0].foot[0][1];
    // READY starts with straight legs, so there the shift grows with the crouch.
    const float end = 0.1f * mv.keys[mv.n - 1].foot[0][1], shift = h0 < 1 && end > 1 ? f.h / end : 1;
    f.x = x0 + mv.scale * (f.x - x0) + shift * mv.dx;
    f.h = h0 + mv.scale * (f.h - h0) + shift * mv.dh;
  }
  return f;
}

inline FootMm footPath(const MoveParams& m, int leg, float s) {
  const float w = 2 * (float)M_PI;
  switch (m.type) {
    case MV_SIM: return simFoot(m, leg, s);
    case MV_GOTO: return {m.x, m.h, 0};
    case MV_LIFT: return {m.x, m.h * (0.5f - 0.5f * cosf(w * s)), 0};
    case MV_SQUAT: return {0, m.h * (0.5f - 0.5f * cosf(w * s)), 0};
    case MV_SWING: {                                  // pendulum, leg almost straight
      const float x = m.x * sinf(w * s), r = LEG_L1_MM + LEG_L2_MM;
      return {x, r - sqrtf((r - 0.3f) * (r - 0.3f) - x * x), 0};
    }
    default: return {0, 0, 0};
  }
}
