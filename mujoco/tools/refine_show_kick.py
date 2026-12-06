"""Retune the kick for the state the robot is in after walking (show.py), keeping
it robust to ball placement, friction and servo stiffness errors.
usage: python tools/refine_show_kick.py kick_right.json iters > log (last line = params)"""
import sys, os, json, numpy as np, multiprocessing as mp, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import kick, gait, show, robustness
from search_kick import BOUNDS

def walk_state():
    m = mujoco.MjModel.from_xml_path("model/kicker.xml"); gait.far_ball(m)
    keys, t_ball = show.show_keys()
    d = mujoco.MjData(m); pl = kick.Player(m, keys)
    while d.time < t_ball:
        pl.step(d); mujoco.mj_step(m, d)
    fr = d.xpos[m.body("foot_r").id]; R = d.xmat[m.body("torso").id].reshape(3, 3)
    return d.qpos.copy(), d.qvel.copy(), d.time, pl.cmd.copy(), fr.copy(), R.copy()

STATE = walk_state()

def kick_from_state(kp, seed=None):
    qpos, qvel, t0, cmd, fr, R = STATE
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    v = robustness.variant(seed) if seed is not None else None
    if v: v["payload"] = 0.0; v["batt_dx"] = v["batt_dz"] = 0.0; robustness.apply(m, v)
    d = mujoco.MjData(m)
    d.qpos[:] = qpos; d.qvel[:] = qvel; d.time = t0
    fwd = np.array([R[0, 0], R[1, 0], 0]); fwd /= np.linalg.norm(fwd)
    b = m.body("ball").id
    off = np.array([v["ball_dx"], v["ball_dy"], 0]) if v else 0
    ball0 = np.array([fr[0], fr[1], 0.0325]) + show.BALL_OFFSET * fwd + off
    d.qpos[-7:-4] = ball0; d.qpos[-4:] = [1, 0, 0, 0]; d.qvel[-6:] = 0
    kk = kick.default_kick(kp)
    keys = [(t0, kk[1][1])] + [(t0 + tk - kk[2][0], q) for tk, q in kk[3:-1]]
    keys.append((keys[-1][0] + 1.5, kk[1][1]))
    pl = kick.Player(m, keys); pl.cmd[:] = cmd
    t_id = m.body("torso").id; vmax = 0; max_tilt = 0
    while d.time < pl.end:
        pl.step(d); mujoco.mj_step(m, d)
        vmax = max(vmax, np.linalg.norm(d.qvel[-6:-3]))
        max_tilt = max(max_tilt, np.degrees(np.arccos(np.clip(d.xmat[t_id][8], -1, 1))))
    Rt = d.xmat[t_id].reshape(3, 3)
    db = d.xpos[b][:2] - ball0[:2]
    heading = np.degrees(np.arctan2(fwd[0] * db[1] - fwd[1] * db[0], fwd @ np.r_[db, 0]))
    up = np.degrees(np.arccos(Rt[2, 2])) < 10 and max_tilt < 30
    return up, vmax * np.cos(np.radians(heading)) - 0.01 * abs(heading), max_tilt

def one(a): return kick_from_state(*a)

def score(pool, p):
    res = pool.map(one, [(p, s) for s in [None, *range(2000, 2011)]])
    up = np.mean([r[0] for r in res]); fwd = np.mean([r[1] if r[0] else 0 for r in res])
    return up * 3 + fwd, up, fwd

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    best = json.load(open(sys.argv[1])); iters = int(sys.argv[2])
    rng = np.random.default_rng(0)
    with parallel.pool(JOBS) as pool:
        bs = score(pool, best); print("start", [round(float(x), 3) for x in bs], flush=True)
        for it in range(iters):
            sig = 0.08 if it < iters // 2 else 0.04
            c = {k: float(np.clip(best[k] + rng.normal(0, sig * (hi - lo)), lo, hi)) for k, (lo, hi) in BOUNDS.items()}
            s = score(pool, c)
            if s[0] > bs[0]:
                best, bs = c, s; print(it, [round(float(x), 3) for x in bs], flush=True)
    print(json.dumps(best))
