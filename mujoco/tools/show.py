"""Full demo: walk up to the ball, settle into the shooting stance, kick, celebrate.

  python tools/show.py                  # run it, print what happened
  python tools/show.py show.mp4         # also render a video (xvfb-run -a + MUJOCO_GL=glfw when headless)
  python tools/show.py --export ../src/humanoid_kicker/trajectories/walk_kick_celebrate.json

The ball is placed where the walk ends (in front of the right foot, at the same
offset the kick was tuned for). The walk is open-loop, so on the real robot the
off-board cameras would tell it how many steps to take.
"""
import sys, os, json, subprocess, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import kick, gait
from kick import pose

STEPS = 10
BALL_OFFSET = 0.115  # m ahead of the right ankle axis, as in the tuned kick

def celebrate_keys(t, stand, crouch):
    """Fist pumps (shoulders only reach horizontal) with knee bobs, feet flat."""
    keys = []
    c = crouch
    for i in range(4):
        up = 0.12 if i % 2 == 0 else 0.0
        bob = pose((-(c - up), 2 * (c - up)), (-(c - up), 2 * (c - up)),
                   arms=(-1.5, -1.5, -1.4, -1.4) if i % 2 == 0 else (-1.0, -1.0, 0.0, 0.0))
        t += 0.35; keys.append((t, bob))
    for i in range(4):  # alternate arm pumps
        a = (-1.5, -0.3, -1.4, -0.2) if i % 2 == 0 else (-0.3, -1.5, -0.2, -1.4)
        t += 0.3; keys.append((t, pose((-c, 2 * c), (-c, 2 * c), arms=a)))
    t += 0.6; keys.append((t, stand))
    t += 0.8; keys.append((t, stand))
    return keys

def show_keys():
    gp = json.load(open("walk.json")); kp = json.load(open("kick_after_walk.json"))
    keys, t = gait.gait_keys(gp, STEPS, start=pose())
    kick_keys = kick.default_kick(kp)           # (0, zero), (1.0, stand), (1.3, stand), back, kick, hold, down, end
    kstand = kick_keys[1][1]
    t += 0.7; keys.append((t, kstand))          # settle into the shooting stance
    t_kick0 = t + 0.5; keys.append((t_kick0, kstand))
    t_ball = t_kick0                            # ball gets placed here
    for tk, q in kick_keys[3:-1]:
        keys.append((t_kick0 + tk - kick_keys[2][0], q))
    t = keys[-1][0] + 0.6; keys.append((t, kstand))
    keys += celebrate_keys(t, kstand, kp["crouch"])
    return keys, t_ball

def simulate(record=None, fps=30):
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    keys, t_ball = show_keys()
    # dry run without the ball to find where the walk ends
    gait.far_ball(m); d = mujoco.MjData(m); pl = kick.Player(m, keys)
    while d.time < t_ball:
        pl.step(d); mujoco.mj_step(m, d)
    fr = d.xpos[m.body("foot_r").id]; R = d.xmat[m.body("torso").id].reshape(3, 3)
    fwd = np.array([R[0, 0], R[1, 0], 0]); fwd /= np.linalg.norm(fwd)
    ball0 = np.array([fr[0], fr[1], 0]) + BALL_OFFSET * fwd
    ball0[2] = 0.0325
    # real run
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    m.body_pos[m.body("ball").id] = ball0
    adr = m.jnt_qposadr[m.joint("ball").id]   # a free body starts from qpos0
    m.qpos0[adr:adr + 3] = ball0
    d = mujoco.MjData(m); pl = kick.Player(m, keys)
    t_id, b_id = m.body("torso").id, m.body("ball").id
    frames, start = [], d.xpos[t_id].copy()
    max_tilt, vmax = 0.0, 0.0
    while d.time < pl.end:
        pl.step(d); mujoco.mj_step(m, d)
        z = d.xmat[t_id].reshape(3, 3)[:, 2]
        max_tilt = max(max_tilt, np.degrees(np.arccos(np.clip(z[2], -1, 1))))
        vmax = max(vmax, np.linalg.norm(d.qvel[-6:-3]))
        if record and len(frames) < d.time * fps:
            frames.append(record(m, d))
    R = d.xmat[t_id].reshape(3, 3)
    res = dict(walked_m=float(np.linalg.norm(fr[:2] - [0, -0.051])), ball_speed=vmax,
               ball_dist=float(np.linalg.norm(d.xpos[b_id][:2] - ball0[:2])),
               final_tilt_deg=float(np.degrees(np.arccos(R[2, 2]))), max_tilt_deg=max_tilt,
               duration_s=pl.end)
    return res, frames

def renderer_factory(w=1280, h=720):
    r = None; cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 1.3, 120, -14
    def grab(m, d):
        nonlocal r
        if r is None: r = mujoco.Renderer(m, h, w)
        tx = d.xpos[m.body("torso").id]
        cam.lookat[:] = 0.9 * cam.lookat + 0.1 * np.array([tx[0] + 0.15, tx[1], 0.17]) if cam.lookat.any() else [tx[0] + 0.15, tx[1], 0.17]
        r.update_scene(d, cam); return r.render()
    return grab

def export(path, dt=0.01):
    """Joint trajectory of the whole show for ROS (play_kick -p file:=...) or the ESP32."""
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    keys, _ = show_keys(); pl = kick.Player(m, keys); d = mujoco.MjData(m)
    every, n, pts = round(dt / m.opt.timestep), 0, []
    while d.time < pl.end:
        pl.step(d)
        if n % every == 0:
            pts.append(json.dumps({"t": round(n * m.opt.timestep, 4), "q": [round(float(x), 5) for x in pl.cmd]}))
        n += 1; d.time = n * m.opt.timestep
    with open(path, "w") as f:
        f.write('{"joints": %s, "dt": %s, "units": "s, rad", "points": [\n' % (json.dumps(kick.JOINTS), dt))
        f.write(",\n".join(pts) + "\n]}\n")
    print(f"{path}: {len(pts)} points")

if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--export":
        export(sys.argv[2]); sys.exit()
    out = sys.argv[1] if len(sys.argv) > 1 else None
    res, frames = simulate(renderer_factory() if out else None)
    print({k: round(v, 3) for k, v in res.items()})
    if out:
        H, W = frames[0].shape[:2]
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                              "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", "-vcodec", "libx264", "-crf", "23", out], stdin=subprocess.PIPE)
        for f in frames: p.stdin.write(f.tobytes())
        p.stdin.close(); p.wait(); print("wrote", out)
