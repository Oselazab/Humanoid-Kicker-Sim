"""Motion primitives for closed-loop play (field camera -> laptop -> ESP32).

Every primitive starts and ends in the READY crouch (the walking stance), so the
laptop can chain them in any order:  ready, walk(n), turn(dir, n), kick, celebrate.
The same keyframes are exported for the ESP32 (tools/export_moves.py) and run in
MuJoCo by SimRobot below.
"""
import os, sys, json, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import kick, gait, show
from kick import pose, JOINTS

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_WCL = os.path.join(HERE, "walk_cl.json")   # walk tuned for start/stop chains (tune_primitives.py)
WALK = json.load(open(_WCL if os.path.exists(_WCL) else os.path.join(HERE, "walk.json")))
KICK = json.load(open(os.path.join(HERE, "kick_after_walk.json")))   # celebrate stance
KICK_READY = json.load(open(os.path.join(HERE, "kick_right.json")))  # kick from a standstill
SETTLE_FILE = os.path.join(HERE, "settle.json")
SETTLE = json.load(open(SETTLE_FILE))["settle"] if os.path.exists(SETTLE_FILE) else 1.2  # s held in READY at the end of walk/turn so the rocking dies down
TURN_FILE = os.path.join(HERE, "turn.json")
TURN = json.load(open(TURN_FILE)) if os.path.exists(TURN_FILE) else dict(
    fwd=0.25, back=-0.15, lift=0.8, push=0.1, arm=0.1, t_lift=0.08, t_place=0.06, t_shift=0.16)

def ready_pose():
    c, ln = WALK["crouch"], WALK["lean"]
    return pose((-c - ln, 2 * c), (-c - ln, 2 * c))

def _step(side, swing, p, t, keys, arm):
    c, ln = WALK["crouch"], WALK["lean"]
    stand = ready_pose()
    sw = (-c - ln - swing, 2 * c + p["lift"]); st = (-c - ln + p["push"], 2 * c); down = (-c - ln - swing, 2 * c)
    A = arm if side == "r" else -arm
    arms = (A, -A, -0.3, -0.3)
    lift_pose = pose(st, sw, arms=arms) if side == "r" else pose(sw, st, arms=arms)
    place_pose = pose(st, down, arms=arms) if side == "r" else pose(down, st, arms=arms)
    t += p["t_lift"]; keys.append((t, lift_pose))
    t += p["t_place"]; keys.append((t, place_pose))
    t += p["t_shift"]; keys.append((t, stand))
    return t

def m_ready(t=0.0):
    return [(t, pose()), (t + 0.9, ready_pose()), (t + 1.4, ready_pose())]

def m_walk(steps, t=0.0, scale=1.0):
    keys = [(t, ready_pose())]
    side = "r"
    for _ in range(steps):
        t = _step(side, WALK["swing"] * scale, WALK, t, keys, WALK["arm"])
        side = "l" if side == "r" else "r"
    keys.append((t + SETTLE, ready_pose()))
    return keys

def m_turn(direction, pairs, t=0.0, p=None):
    """direction +1 = turn left (counter-clockwise), -1 = right. One pair = two steps."""
    p = p or TURN
    keys = [(t, ready_pose())]
    first, second = ("r", "l") if direction > 0 else ("l", "r")
    for i in range(pairs):
        if i:                                   # settle between pairs: back-to-back pairs tip it over
            t += SETTLE; keys.append((t, ready_pose()))
        t = _step(first, p["fwd"], p, t, keys, p["arm"])
        t = _step(second, p["back"], p, t, keys, p["arm"])
    keys.append((t + SETTLE, ready_pose()))
    return keys

def m_kick(t=0.0):
    """From READY: settle into the kick stance (1 s), hold still (1 s), kick, back to READY."""
    kk = kick.default_kick(KICK_READY)
    kstand = kk[1][1]
    keys = [(t, ready_pose()), (t + 1.0, kstand), (t + 2.0, kstand)]
    t0 = t + 2.0
    keys += [(t0 + tk - kk[2][0], q) for tk, q in kk[3:-1]]
    t = keys[-1][0] + 0.6; keys.append((t, kstand))
    t += 0.7; keys.append((t, ready_pose())); keys.append((t + 0.5, ready_pose()))
    return keys

def m_celebrate(t=0.0):
    kstand = kick.default_kick(KICK)[1][1]
    keys = [(t, ready_pose()), (t + 0.6, kstand)]
    keys += show.celebrate_keys(t + 0.6, kstand, KICK["crouch"])
    t = keys[-1][0]; keys.append((t + 0.7, ready_pose())); keys.append((t + 1.1, ready_pose()))
    return keys

NUDGE_FILE = os.path.join(HERE, "nudge.json")
NUDGE = json.load(open(NUDGE_FILE)) if os.path.exists(NUDGE_FILE) else None

def nudge_params():
    """Small turn: its own tuned parameters, else the turn move with smaller leg swings."""
    if NUDGE: return NUDGE
    p = dict(TURN); p["fwd"] *= 0.3; p["back"] *= 0.3
    return p

def keys_for(cmd, arg=0, t=0.0):
    if cmd == "READY": return m_ready(t)
    if cmd == "WALK": return m_walk(int(arg), t)
    if cmd == "STEP": return m_walk(2, t, scale=0.5)          # short pair of steps for fine approach
    if cmd == "TURN_L": return m_turn(+1, int(arg), t)
    if cmd == "TURN_R": return m_turn(-1, int(arg), t)
    if cmd == "NUDGE_L": return m_turn(+1, int(arg), t, nudge_params())
    if cmd == "NUDGE_R": return m_turn(-1, int(arg), t, nudge_params())
    if cmd == "KICK": return m_kick(t)
    if cmd == "CELEBRATE": return m_celebrate(t)
    raise ValueError(cmd)

class SimRobot:
    """Runs primitives in MuJoCo. Same interface as the ESP32 link: send(cmd, arg) blocks until done."""
    def __init__(self, model_path=os.path.join(HERE, "model", "kicker.xml"), xml=None, on_frame=None, fps=0):
        self.m = mujoco.MjModel.from_xml_string(xml) if xml else mujoco.MjModel.from_xml_path(model_path)
        self.d = mujoco.MjData(self.m)
        self.cmd = np.array([pose()[j] for j in JOINTS])
        self.on_frame, self.fps, self._next = on_frame, fps, 0.0
        self.ids = [self.m.actuator(j).id for j in JOINTS]

    def place_ball(self, xy, r=0.0325):
        adr = self.m.jnt_qposadr[self.m.joint("ball").id]
        self.d.qpos[adr:adr + 7] = [xy[0], xy[1], r, 1, 0, 0, 0]
        self.d.qvel[self.m.jnt_dofadr[self.m.joint("ball").id]:][:6] = 0
        mujoco.mj_forward(self.m, self.d)

    def place_robot(self, x, y, yaw):
        """Move the robot (keeping its current posture) so the torso is at x, y facing yaw."""
        x0, y0, a0 = self.pose2d()
        dq = np.array([np.cos((yaw - a0) / 2), 0, 0, np.sin((yaw - a0) / 2)])
        q = np.zeros(4); mujoco.mju_mulQuat(q, dq, self.d.qpos[3:7].copy()); self.d.qpos[3:7] = q
        mujoco.mj_forward(self.m, self.d)
        t = self.m.body("torso").id
        self.d.qpos[0:2] += np.array([x, y]) - self.d.xpos[t][:2]
        self.d.qvel[:6] = 0
        mujoco.mj_forward(self.m, self.d)

    def run_keys(self, keys):
        t0 = self.d.time
        keys = [(t0 + t, q) for t, q in keys]
        pl = kick.Player(self.m, keys); pl.cmd = self.cmd
        while self.d.time < pl.end:
            pl.step(self.d); mujoco.mj_step(self.m, self.d)
            if self.on_frame and self.fps and self.d.time >= self._next:
                self.on_frame(self.m, self.d); self._next += 1.0 / self.fps
        self.cmd = pl.cmd

    def send(self, cmd, arg=0):
        self.run_keys(keys_for(cmd, arg))

    def pose2d(self):
        t = self.m.body("torso").id; R = self.d.xmat[t].reshape(3, 3)
        return self.d.xpos[t][0], self.d.xpos[t][1], np.arctan2(R[1, 0], R[0, 0])

    def fallen(self):
        return self.d.xmat[self.m.body("torso").id][8] < np.cos(np.radians(35))
