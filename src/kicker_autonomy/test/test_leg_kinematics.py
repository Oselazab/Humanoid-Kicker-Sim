import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from kicker_autonomy import leg_kinematics as K   # noqa: E402


def test_ik_inverts_fk_over_the_joint_range():
    for i in range(-15, 11):
        for j in range(1, 16):
            q1, q2 = i * 0.1, j * 0.1
            x, z = K.fk(q1, q2)
            r1, r2, ok = K.ik(x, z)
            assert ok
            assert abs(r1 - q1) < 1e-9 and abs(r2 - q2) < 1e-9


def test_matches_course_formula():
    # brief: x = L1 cos t1 + L2 cos(t1+t2), y = L1 sin t1 + L2 sin(t1+t2), angles from straight down
    q1, q2 = -0.7, 1.1
    x, z = K.fk(q1, q2)
    bx = K.L1 * math.cos(q1) + K.L2 * math.cos(q1 + q2)
    by = K.L1 * math.sin(q1) + K.L2 * math.sin(q1 + q2)
    assert abs(bx - (-z)) < 1e-12 and abs(by - (-x)) < 1e-12


def test_out_of_reach_is_flagged():
    assert not K.ik(0.2, -0.1)[2]          # 22 cm away, leg is 17 cm
    assert not K.ik(0.0, -0.17 - 1e-3)[2]


def test_ready_pose_heights():
    assert abs(K.hip_height(K.READY_Q) - 0.1605) < 1e-3
    assert abs(K.hip_height(K.STANCE_Q) - 0.1713) < 1e-3


def test_strike_angles():
    r = K.strike_angles(K.BALL_SWEET_FX)
    assert r["ok"] and max(abs(a - b) for a, b in zip(r["q"], K.STRIKE_Q)) < 1e-9
    near = K.strike_angles(0.10)
    assert near["ok"] and near["fk_error"] < 1e-9
    assert near["q"][0] < K.STRIKE_Q[0] and near["q"][1] > K.STRIKE_Q[1]   # hip further forward, knee more bent
    far = K.strike_angles(0.14)                                           # forward shifts are not used
    assert far["clamped"] and far["q"] == K.strike_angles(K.BALL_SWEET_FX)["q"]
    # foot pitch kept
    for f in (0.095, 0.11, 0.12):
        q = K.strike_angles(f)["q"]
        assert abs(sum(q) - sum(K.STRIKE_Q)) < 1e-9
