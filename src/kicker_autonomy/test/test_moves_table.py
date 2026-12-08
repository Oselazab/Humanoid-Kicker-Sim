import os
import sys

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
from kicker_autonomy import leg_kinematics as K     # noqa: E402
from kicker_autonomy.moves_table import HIP_R, KNEE_R, ANKLE_R, MoveTable, Player, patch_strike  # noqa: E402

MOVES_H = os.path.join(HERE, "..", "..", "..", "firmware", "humanoid_kicker_esp32", "moves.h")


def test_reads_every_move():
    t = MoveTable(MOVES_H)
    assert len(t.moves) == 28 and abs(t.speed - 7.48) < 1e-6
    assert t.find("WALK", 4) is not None and t.find("KICK", 3) is t.find("KICK", 0)
    assert 4.0 < t.duration("KICK") < 5.0


def test_tuned_strike_matches_leg_kinematics():
    keys = MoveTable(MOVES_H).find("KICK")
    hip_min = min(q[HIP_R] for _, q in keys)
    strike = [q for _, q in keys if q[HIP_R] == hip_min]
    assert len(strike) == 2
    assert tuple(strike[0][j] for j in (HIP_R, KNEE_R, ANKLE_R)) == K.STRIKE_Q
    ready = MoveTable(MOVES_H).find("READY")[-1][1]
    assert tuple(ready[j] for j in (0, 2, 4)) == K.READY_Q


def test_patch_strike_and_player():
    t = MoveTable(MOVES_H)
    keys = patch_strike(t.find("KICK"), -1.2, 1.0, -0.3)
    assert sum(1 for _, q in keys if q[HIP_R] == -1.2) == 2
    pl = Player(t, t.find("READY")[-1][1])
    pl.start(keys)
    steps = 0
    while not pl.step(0.01):
        steps += 1
    assert abs(steps * 0.01 - t.duration("KICK")) < 0.02
