"""Walking for the pitch-only humanoid, plus the full walk -> kick -> celebrate show.

With no roll joints the robot can't shift its weight over one foot slowly, so the
gait is dynamic: a quick forward swing of one leg (knee lifted) rocks the body onto
that side, the foot lands ahead, then both hips return to the crouch, which
carries the torso forward. Same keyframe player and MG996R speed limit as kick.py.
"""
import sys, os, json, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import kick
from kick import pose

GAIT_DEFAULT = dict(crouch=0.5, swing=0.35, lift=0.5, push=0.15, arm=0.3,
                    t_lift=0.10, t_place=0.10, t_shift=0.20, lean=0.05)

def gait_keys(p, steps, t0=0.0, start=None, first="r"):
    """Keyframes for `steps` steps starting at time t0. Returns (keys, end time)."""
    p = {**GAIT_DEFAULT, **p}
    c, ln = p["crouch"], p["lean"]
    stand = pose((-c - ln, 2 * c), (-c - ln, 2 * c))
    keys, t = [(t0, start or stand)], t0
    if start is not None:
        t += 0.6; keys.append((t, stand)); t += 0.3; keys.append((t, stand))
    side = first
    for _ in range(steps):
        sw = (-c - ln - p["swing"], 2 * c + p["lift"])        # swing leg: forward + knee up
        st = (-c - ln + p["push"], 2 * c)                     # stance leg: pushes back
        down = (-c - ln - p["swing"], 2 * c)                  # swing foot down, ahead
        A = p["arm"] if side == "r" else -p["arm"]            # arms counter-swing
        arms = (A, -A, -0.3, -0.3)
        if side == "r":
            lift_pose, place_pose = pose(st, sw, arms=arms), pose(st, down, arms=arms)
        else:
            lift_pose, place_pose = pose(sw, st, arms=arms), pose(down, st, arms=arms)
        t += p["t_lift"]; keys.append((t, lift_pose))
        t += p["t_place"]; keys.append((t, place_pose))
        t += p["t_shift"]; keys.append((t, stand))
        side = "l" if side == "r" else "r"
    return keys, t

def far_ball(m):
    m.body_pos[m.body("ball").id] = [5, 5, 0.0325]
    adr = m.jnt_qposadr[m.joint("ball").id]   # a free body starts from qpos0
    m.qpos0[adr:adr + 3] = [5, 5, 0.0325]

def run_gait(p, steps=8, model="model/kicker.xml"):
    m = mujoco.MjModel.from_xml_path(model); far_ball(m)
    d = mujoco.MjData(m)
    keys, end = gait_keys(p, steps, start=kick.pose())
    keys.append((end + 0.8, keys[-1][1]))
    pl = kick.Player(m, keys)
    t = m.body("torso").id
    max_tilt = 0
    while d.time < pl.end:
        pl.step(d); mujoco.mj_step(m, d)
        z = d.xmat[t].reshape(3, 3)[:, 2]
        max_tilt = max(max_tilt, np.degrees(np.arccos(np.clip(z[2], -1, 1))))
    R = d.xmat[t].reshape(3, 3)
    return dict(dx=d.xpos[t][0], dy=d.xpos[t][1], yaw=np.degrees(np.arctan2(R[1, 0], R[0, 0])),
                tilt=np.degrees(np.arccos(R[2, 2])), max_tilt=max_tilt, time=pl.end)

if __name__ == "__main__":
    p = json.load(open(sys.argv[1])) if len(sys.argv) > 1 else {}
    print({k: round(float(v), 3) for k, v in run_gait(p).items()})
