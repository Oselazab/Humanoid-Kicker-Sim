"""Record the simulations that the demo replays. Nothing in the demo is hand-animated.

Run from the repo root (MuJoCo 4.1.0; matches need a display, or xvfb-run -a + MUJOCO_GL=glfw):

  python demo/tools/record.py kick  OUT_DIR            # tuned kick, 64 varied kicks, mass sweep, show
  python demo/tools/record.py match OUT_DIR SEED       # one match, every link pose at 30 fps
  python demo/tools/record.py stats OUT_DIR SEED N     # N matches: outcome, moves, paths, tracking error

Rendering leaks memory, so run about 6 matches per process.
"""
import base64, json, os, sys
import numpy as np, mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "vision", "sim"), os.path.join(ROOT, "vision"), os.path.join(ROOT, "mujoco", "tools")]

LINKS = ["torso", "thigh_l", "thigh_r", "shin_l", "shin_r", "foot_l", "foot_r",
         "upper_arm_l", "upper_arm_r", "forearm_l", "forearm_r", "ball"]
JOINTS = ["hip_pitch_l", "hip_pitch_r", "knee_pitch_l", "knee_pitch_r", "ankle_pitch_l",
          "ankle_pitch_r", "shoulder_pitch_l", "shoulder_pitch_r", "elbow_pitch_l", "elbow_pitch_r"]


def b64(a, scale):
    return base64.b64encode(np.clip(np.round(np.asarray(a) * scale), -32767, 32767).astype("<i2").tobytes()).decode()


class Log:
    """Link poses (0.1 mm, unit quaternion), joint angles and torso tilt at a fixed rate."""

    def __init__(self, m, fps):
        self.m, self.fps, self.next = m, fps, None
        self.ids = [m.body(n).id for n in LINKS]
        self.adr = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS]
        self.pos, self.quat, self.q, self.tilt = [], [], [], []

    def __call__(self, d):
        if self.next is None: self.next = d.time
        if d.time + 1e-9 < self.next: return
        self.next += 1.0 / self.fps
        self.pos.append(d.xpos[self.ids].copy()); self.quat.append(d.xquat[self.ids].copy())
        self.q.append(d.qpos[self.adr].copy())
        self.tilt.append(np.degrees(np.arccos(np.clip(d.xmat[self.ids[0]][8], -1, 1))))

    def dump(self):
        return dict(fps=self.fps, n=len(self.pos), links=LINKS, joints=JOINTS, pos=b64(self.pos, 1e4),
                    quat=b64(self.quat, 32767), q=b64(self.q, 1e4), tilt=b64(self.tilt, 100))


def play(m, keys, fps):
    import kick
    d = mujoco.MjData(m); pl = kick.Player(m, keys); log = Log(m, fps)
    mujoco.mj_forward(m, d)
    vmax = 0.0
    while d.time < pl.end:
        pl.step(d); mujoco.mj_step(m, d); log(d)
        vmax = max(vmax, float(np.linalg.norm(d.qvel[-6:-3])))
    out = log.dump(); out["ball_speed"] = round(vmax, 3)
    return out


def _mass(args):
    """One varied kick with a board, bucks and wiring of `grams` at the chest centre (assumed place).
    Same variations as robustness.py; 110 g battery without extra mass, 130 g with it."""
    import kick, robustness
    grams, seed = args
    v = robustness.variant(seed); v["payload"] = 0.0

    def tweak(m):
        robustness.apply(m, v)
        t, b = m.body("torso").id, m.body("battery_pack").id
        s = (0.130 if grams else 0.110) / m.body_mass[b]; m.body_mass[b] *= s; m.body_inertia[b] *= s
        mt, e = m.body_mass[t], grams / 1000
        m.body_ipos[t] = (m.body_ipos[t] * mt + np.array([0.03, 0, 0.09]) * e) / (mt + e)
        m.body_mass[t] = mt + e
    r = kick.run(params=json.load(open("kick_right.json")), tweak=tweak)
    return bool(r["final_tilt_deg"] < 15 and abs(r["yaw_deg"]) < 20)


def _variant(seed):
    import kick, robustness
    v = robustness.variant(seed)
    m = mujoco.MjModel.from_xml_path("model/kicker.xml"); robustness.apply(m, v)
    r = play(m, kick.default_kick(json.load(open("kick_right.json"))), 25)
    pos = np.frombuffer(base64.b64decode(r["pos"]), "<i2").reshape(-1, len(LINKS), 3) / 1e4
    tilt = np.frombuffer(base64.b64decode(r["tilt"]), "<i2") / 100
    return dict(ok=bool(tilt[-1] < 15), tilt=round(float(tilt[-1]), 1), ball=np.round(pos[:, -1, :2], 3).tolist()[::3],
                friction=round(v["friction"], 2), payload_g=round(v["payload"] * 1000))


def kick_data(out):
    import multiprocessing as mp, kick, show, gait
    os.chdir(os.path.join(ROOT, "mujoco"))
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    json.dump(play(m, kick.default_kick(json.load(open("kick_right.json"))), 100), open(f"{out}/kick.json", "w"))
    # the show places the ball where the walk ends, so find that first (as tools/show.py does)
    keys, t_ball = show.show_keys()
    gait.far_ball(m); d = mujoco.MjData(m); pl = kick.Player(m, keys)
    while d.time < t_ball: pl.step(d); mujoco.mj_step(m, d)
    fr, R = d.xpos[m.body("foot_r").id], d.xmat[m.body("torso").id].reshape(3, 3)
    fwd = np.array([R[0, 0], R[1, 0]]); fwd /= np.linalg.norm(fwd)
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    adr = m.jnt_qposadr[m.joint("ball").id]
    m.qpos0[adr:adr + 3] = [*(fr[:2] + show.BALL_OFFSET * fwd), 0.0325]
    json.dump(play(m, keys, 50), open(f"{out}/show.json", "w"))
    with mp.Pool() as pool:
        var = pool.map(_variant, range(64))
        grams = [0, 100, 200, 300]
        up = pool.map(_mass, [(g, s) for g in grams for s in range(64)])
    mass = [dict(extra_g=g, up=int(sum(up[i * 64:(i + 1) * 64]))) for i, g in enumerate(grams)]
    json.dump(dict(variants=var, mass=mass, mujoco=mujoco.__version__), open(f"{out}/robust.json", "w"))
    print("varied kicks up:", sum(v["ok"] for v in var), "/ 64; extra mass:", mass)


def match_class():
    import sim_test
    from field_vision import config as C
    from field_vision.tracker import Tracker
    from field_vision.planner import Planner

    class Match(sim_test.Episode):
        """sim_test.Episode, plus a record of what the camera saw and what was true at each decision."""

        def __init__(self, seed, fps=None):
            super().__init__(seed)
            self.look, self.cmds, self.path = [], [], []
            self.log = Log(self.r.m, fps) if fps else None
            self.frames = []
            rate = fps or 10
            self.r.on_frame, self.r.fps, self.r._next = self._frame, max(rate, 15), self.r.d.time
            self.t0 = self.r.d.time
            send, run_keys = self.r.send, self.r.run_keys

            def logged(cmd, arg=0):
                self.cmds.append([round(self.r.d.time - self.t0, 2), cmd, int(arg)]); send(cmd, arg)
            self.r.send = logged

        def _frame(self, m, d):
            self._watch(m, d)
            if self.log: self.log(d)
            b, t = d.xpos[m.body("ball").id], d.xpos[m.body("torso").id]
            self.path.append([t[0], t[1], b[0], b[1]])

        def run_logged(self):
            ep, orig = self, Tracker.update

            def update(trk, frame):
                robot, ball = orig(trk, frame)
                if ep.log: ep.frames.append(frame); ep.cam = trk.cam
                d, m = ep.r.d, ep.r.m
                b = d.xpos[m.body("ball").id]; x, y, a = ep.r.pose2d()
                ep.look.append(dict(t=round(d.time - ep.t0, 2),
                                    ball=None if ball is None else np.round(ball, 4).tolist(), ball_true=np.round(b[:2], 4).tolist(),
                                    robot=None if robot is None else np.round(robot, 4).tolist(), robot_true=np.round([x, y, a], 4).tolist()))
                return robot, ball
            nxt = Planner.next

            def plan(pl, *a, **k):
                c = nxt(pl, *a, **k); ep.look[-1]["state"] = pl.state; return c
            Tracker.update, Planner.next = update, plan
            try: res, n = self.run()
            finally: Tracker.update, Planner.next = orig, nxt
            return res, n
    return Match, C


def match(out, seed):
    Match, C = match_class()
    e = Match(seed, 30); res, n = e.run_logged()
    r = e.log.dump(); r.update(seed=seed, result=res, moves=n, cmds=e.cmds, look=e.look)
    # one camera picture for the vision slide, with the pixel positions the tracker found in it
    import cv2
    i = max((k for k, l in enumerate(e.look) if l["robot"] and l["ball"]),
            key=lambda k: -abs(np.hypot(*np.subtract(e.look[k]["robot"][:2], e.look[k]["ball"])) - 0.45))
    (x, y, a), b = e.look[i]["robot"], e.look[i]["ball"]
    px = lambda p: np.round(e.cam.project([p])[0], 1).tolist()
    r["view"] = dict(index=i, size=[1920, 1080], robot=px([x, y, C.ROBOT_MARKER_HEIGHT]),
                     nose=px([x + 0.2 * np.cos(a), y + 0.2 * np.sin(a), C.ROBOT_MARKER_HEIGHT]), ball=px([*b, C.BALL_RADIUS]),
                     corners={str(k): px([*p, 0]) for k, p in C.CORNER_MARKERS.items()})
    cv2.imwrite(f"{out}/overhead_{seed}.jpg", e.frames[i], [cv2.IMWRITE_JPEG_QUALITY, 88])
    json.dump(r, open(f"{out}/match_{seed}.json", "w")); print(seed, res, n, "commands", round(r["n"] / 30, 1), "s")


def stats(out, seed, count):
    Match, C = match_class()
    for s in range(seed, seed + count):
        e = Match(s); res, n = e.run_logged()
        p = np.array(e.path)[::3]
        json.dump(dict(seed=s, result=res, moves=n, seconds=round(e.r.d.time - e.t0, 1), cmds=e.cmds, look=e.look,
                       n=len(p), path=b64(p, 1000)), open(f"{out}/stat_{s:03d}.json", "w"))
        print(s, res, n, flush=True)


if __name__ == "__main__":
    what, out = sys.argv[1], os.path.abspath(sys.argv[2]); os.makedirs(out, exist_ok=True)
    if what == "kick": kick_data(out)
    elif what == "match": match(out, int(sys.argv[3]))
    elif what == "stats": stats(out, int(sys.argv[3]), int(sys.argv[4]))
    else: sys.exit(__doc__)
