"""Planar 2-DOF leg kinematics (thigh + shin) for the kicking leg, plus the kick strike patch.

Frames and signs (same as the URDF, REP-103):
  hip frame: origin at the hip pitch axis, x forward, z up. Every leg joint turns about +y,
  so a negative hip angle swings the leg forward and a positive knee angle bends the knee
  (shin goes back). At zero angles the leg hangs straight down.

  ankle(q1, q2) = ( -L1 sin q1 - L2 sin(q1 + q2),
                    -L1 cos q1 - L2 cos(q1 + q2) )

This is the course formula x = L1 cos t1 + L2 cos(t1 + t2), y = L1 sin t1 + L2 sin(t1 + t2)
with the brief's x = our -z (down), the brief's y = our -x, t1 = q1 and t2 = q2, i.e. the
angles are measured from the downward vertical. IK uses the law of cosines.
"""
import math

L1 = 0.085            # m, hip axis -> knee axis (thigh)
L2 = 0.085            # m, knee axis -> ankle axis (shin)
ANKLE_TO_SOLE = 0.025  # m, ankle axis -> sole (foot frame z = -0.025)
HIP_Y = 0.051          # m, hip axis offset from the torso origin (left +, right -)

# Joint limits from the URDF (rad)
HIP_LIM = (-1.570796, 1.047198)
KNEE_LIM = (0.0, 1.570796)
ANKLE_LIM = (-0.785398, 0.785398)

READY_Q = (-0.629, 1.296, -0.666)          # walking crouch (moves.h K_READY_0), both legs

# Tuned kick (moves.h K_KICK_0). Stance (left) leg during the strike and the right-leg
# strike pose; the strike is the two keyframes where the right hip is furthest forward.
STANCE_Q = (-0.666, 1.029, -0.363)          # hip, knee, ankle of the left leg
STRIKE_Q = (-1.170, 0.800, -0.139)          # hip, knee, ankle of the right leg
BALL_SWEET_FX = 0.12                        # m, ball ahead of the torso at the sweet spot
# The strike ankle sits 15.7 of 17 cm from the hip, so it can move back 2.5 cm (ball near)
# but only 1.2 cm forward (ball far) before the leg is straight.
SHIFT_RANGE = (-0.025, 0.0)                # m: only pull the strike back (MuJoCo: forward shifts tip the robot over)
MAX_DQ = 0.50                               # rad, largest change from the tuned strike angles


def fk(q1, q2):
    """Ankle position (x fwd, z up) in the hip frame for hip q1 and knee q2 (rad)."""
    return (-L1 * math.sin(q1) - L2 * math.sin(q1 + q2),
            -L1 * math.cos(q1) - L2 * math.cos(q1 + q2))


def ik(x, z):
    """Hip and knee angles that put the ankle at (x, z) in the hip frame.

    Returns (q1, q2, reachable). Knee-forward branch (q2 >= 0), the only one the knee
    allows. Out-of-reach targets are pulled onto the workspace edge and flagged."""
    d2 = x * x + z * z
    d = math.sqrt(d2)
    reachable = abs(L1 - L2) <= d <= L1 + L2
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    c2 = max(-1.0, min(1.0, c2))
    q2 = math.acos(c2)
    psi = math.atan2(-x, -z)                 # direction of the target from straight down
    q1 = psi - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    within = HIP_LIM[0] <= q1 <= HIP_LIM[1] and KNEE_LIM[0] <= q2 <= KNEE_LIM[1]
    return q1, q2, reachable and within


def flat_foot_ankle(q1, q2, toe=0.0):
    """Ankle angle that keeps the sole level (plus an optional toe pitch)."""
    return -(q1 + q2) + toe


def hip_height(stance=STANCE_Q):
    """Hip axis height above the floor for a stance leg with a flat foot."""
    _, z = fk(stance[0], stance[1])
    return -z + ANKLE_TO_SOLE


def strike_angles(ball_fx):
    """Right-leg strike angles for a ball `ball_fx` m ahead of the torso origin.

    The tuned strike (MuJoCo) hits a ball at BALL_SWEET_FX. For a nearer or farther ball the
    ankle target moves by the same amount along x (pitch-only leg: no sideways reach), and IK
    gives the hip and knee. The foot keeps the tuned pitch. Returns a dict with the target,
    the angles, the FK check and whether the result was usable without clamping."""
    x0, z0 = fk(STRIKE_Q[0], STRIKE_Q[1])
    shift = max(SHIFT_RANGE[0], min(SHIFT_RANGE[1], ball_fx - BALL_SWEET_FX))
    tx, tz = x0 + shift, z0
    q1, q2, ok = ik(tx, tz)
    foot_pitch = STRIKE_Q[0] + STRIKE_Q[1] + STRIKE_Q[2]
    q3 = foot_pitch - q1 - q2
    clamped = (abs(shift) < abs(ball_fx - BALL_SWEET_FX) - 1e-9)
    for q, q0 in ((q1, STRIKE_Q[0]), (q2, STRIKE_Q[1]), (q3, STRIKE_Q[2])):
        if abs(q - q0) > MAX_DQ:
            ok = False
    if not ANKLE_LIM[0] <= q3 <= ANKLE_LIM[1]:
        ok = False
    fx, fz = fk(q1, q2)
    return {"target": (tx, tz), "q": (q1, q2, q3), "fk": (fx, fz),
            "fk_error": math.hypot(fx - tx, fz - tz), "ok": ok, "clamped": clamped}
