"""Scripted kick for the humanoid kicker in MuJoCo.

Joint targets are keyframes (seconds, {joint: rad}); between keyframes the
target is linearly interpolated and then rate-limited to the MG996R no-load
speed, so the servo command is something the real servo could follow.
"""
import numpy as np, mujoco

SERVO_SPEED = 7.48  # rad/s, MG996R no-load at 6 V (0.14 s/60 deg)
JOINTS = ["hip_pitch_l", "hip_pitch_r", "knee_pitch_l", "knee_pitch_r", "ankle_pitch_l",
          "ankle_pitch_r", "shoulder_pitch_l", "shoulder_pitch_r", "elbow_pitch_l", "elbow_pitch_r"]

def leg(h, k, a=None):
    """hip, knee, ankle; ankle defaults to keeping the foot flat."""
    return h, k, -(h + k) if a is None else a

def pose(l=(0, 0), r=(0, 0), la=None, ra=None, arms=(0, 0, -0.3, -0.3)):
    hl, kl, al = leg(*l, la); hr, kr, ar = leg(*r, ra)
    return dict(hip_pitch_l=hl, knee_pitch_l=kl, ankle_pitch_l=al,
                hip_pitch_r=hr, knee_pitch_r=kr, ankle_pitch_r=ar,
                shoulder_pitch_l=arms[0], shoulder_pitch_r=arms[1],
                elbow_pitch_l=arms[2], elbow_pitch_r=arms[3])

def default_kick(p=None):
    p = {**dict(crouch=0.35, lean=0.0, back_hip=0.45, back_knee=1.0, fwd_hip=-0.75, fwd_knee=0.15,
             toe=-0.35, arm=0.5, t_back=0.12, t_kick=0.12, t_hold=0.10, t_down=0.15), **(p or {})}
    c, ln, A = p["crouch"], p["lean"], p["arm"]
    stand = pose((-c, 2 * c), (-c, 2 * c))
    sup = (-c - ln, 2 * c)  # support leg, torso leaned forward by `lean`
    t = 1.0
    keys = [(0.0, pose()), (t, stand)]
    t += 0.3
    keys.append((t, stand))
    t += p["t_back"]
    keys.append((t, pose(sup, (p["back_hip"] - ln, p["back_knee"]), arms=(A, -A, -0.3, -0.3))))
    t += p["t_kick"]
    keys.append((t, pose(sup, (p["fwd_hip"] - ln, p["fwd_knee"]), ra=p["toe"], arms=(-A, A, -0.3, -0.3))))
    t += p["t_hold"]
    keys.append((t, keys[-1][1]))
    t += p["t_down"]
    keys.append((t, stand))
    keys.append((t + 1.5, stand))
    return keys

class Player:
    def __init__(self, model, keys):
        self.m, self.keys = model, keys
        self.ids = [model.actuator(j).id for j in JOINTS]
        self.cmd = np.array([keys[0][1][j] for j in JOINTS])
        self.end = keys[-1][0]

    def target(self, t):
        ks = self.keys
        if t >= ks[-1][0]:
            return np.array([ks[-1][1][j] for j in JOINTS])
        i = max(i for i, k in enumerate(ks) if k[0] <= t)
        (t0, a), (t1, b) = ks[i], ks[i + 1]
        s = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
        return np.array([a[j] + s * (b[j] - a[j]) for j in JOINTS])

    def step(self, d):
        dt = self.m.opt.timestep
        lim = SERVO_SPEED * dt
        self.cmd += np.clip(self.target(d.time) - self.cmd, -lim, lim)
        d.ctrl[self.ids] = self.cmd

def run(model_path="model/kicker.xml", params=None, record=None, fps=30, tweak=None, keys=None):
    m = mujoco.MjModel.from_xml_path(model_path)
    if tweak: tweak(m)
    d = mujoco.MjData(m)
    pl = Player(m, keys or default_kick(params))
    ball = m.body("ball").id
    torso = m.body("torso").id
    max_tilt, vmax = 0.0, 0.0
    frames = []
    while d.time < pl.end:
        pl.step(d)
        mujoco.mj_step(m, d)
        z = d.xmat[torso].reshape(3, 3)[:, 2]
        max_tilt = max(max_tilt, np.degrees(np.arccos(np.clip(z[2], -1, 1))))
        vmax = max(vmax, np.linalg.norm(d.cvel[ball][3:]) if False else np.linalg.norm(d.qvel[-6:-3]))
        if record is not None and len(frames) < d.time * fps:
            frames.append(record(d))
    z = d.xmat[torso].reshape(3, 3)[:, 2]
    R = d.xmat[torso].reshape(3, 3)
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    b0 = m.body_pos[ball]
    dx, dy = d.xpos[ball][0] - b0[0], d.xpos[ball][1] - b0[1]
    return dict(yaw_deg=yaw, ball_dist=np.hypot(dx, dy), ball_heading_deg=np.degrees(np.arctan2(dy, dx)),
                feet_slip=np.linalg.norm(d.xpos[m.body("foot_l").id][:2] - [0, 0.051]),
                roll_deg=np.degrees(np.arctan2(R[2, 1], R[2, 2])), pitch_deg=np.degrees(np.arcsin(-R[2, 0])),ball_speed=vmax, ball_x=d.xpos[ball][0], ball_y=d.xpos[ball][1],
                max_tilt_deg=max_tilt, final_tilt_deg=np.degrees(np.arccos(z[2])),
                torso_z=d.xpos[torso][2], frames=frames)

def trajectory_keys(path):
    """Keyframes from an exported kick_trajectory.json (to check the replay)."""
    import json
    tr = json.load(open(path))
    return [(p["t"], dict(zip(tr["joints"], p["q"]))) for p in tr["points"]]

if __name__ == "__main__":
    import json, sys
    arg = sys.argv[1] if len(sys.argv) > 1 else "kick_right.json"
    data = json.load(open(arg))  # kick parameters, or an exported trajectory (has "points")
    r = run(keys=trajectory_keys(arg)) if "points" in data else run(params=data)
    r.pop("frames")
    print({k: round(float(v), 3) for k, v in r.items()})
