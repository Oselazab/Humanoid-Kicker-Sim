"""Re-run a kick under model perturbations and report how often it still works.
usage: python tools/robustness.py params.json [n]"""
import sys, json, os, tempfile, itertools, numpy as np, multiprocessing as mp, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import kick

BASE = open("model/kicker.xml").read()

def variant(seed):
    rng = np.random.default_rng(seed)
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    v = dict(ball_dx=rng.uniform(-0.01, 0.01), ball_dy=rng.uniform(-0.01, 0.01),
             friction=rng.uniform(0.5, 1.0), kp_scale=rng.uniform(0.8, 1.2),
             payload=rng.uniform(0.0, 0.06), batt_dx=rng.uniform(-0.015, 0.015), batt_dz=rng.uniform(-0.015, 0.015), torque_scale=rng.uniform(0.85, 1.0))
    return v

def apply(m, v):
    b = m.body("ball").id
    m.body_pos[b] += [v["ball_dx"], v["ball_dy"], 0]
    adr = m.jnt_qposadr[m.joint("ball").id]   # a free body starts from qpos0, not body_pos
    m.qpos0[adr:adr + 2] += [v["ball_dx"], v["ball_dy"]]
    m.geom_friction[:, 0] = v["friction"]
    kp = m.actuator_gainprm[:, 0] * v["kp_scale"]
    m.actuator_gainprm[:, 0] = kp; m.actuator_biasprm[:, 1] = -kp
    m.actuator_forcerange *= v["torque_scale"]
    bp = m.body("battery_pack").id   # battery position is an estimate
    m.body_pos[bp] += [v["batt_dx"], 0, v["batt_dz"]]
    t = m.body("torso").id   # ESP32 board + wiring (not weighed yet), put at the IMU spot
    mt = m.body_mass[t]
    m.body_ipos[t] = (m.body_ipos[t] * mt + np.array([0.019, 0, 0.026]) * v["payload"]) / (mt + v["payload"])
    m.body_mass[t] = mt + v["payload"]

def one(args):
    p, seed = args
    v = variant(seed)
    r = kick.run(params=p, tweak=lambda m: apply(m, v)); r.pop("frames")
    ok = r["final_tilt_deg"] < 15 and abs(r["yaw_deg"]) < 20
    return ok, r["ball_dist"], v

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    p = json.load(open(sys.argv[1])); n = int(sys.argv[2]) if len(sys.argv) > 2 else 64
    with parallel.pool(JOBS) as pool:
        res = pool.map(one, [(p, s) for s in range(n)])
    oks = [r for r in res if r[0]]
    print(f"stayed up {len(oks)}/{n}; ball distance when up: median {np.median([r[1] for r in oks]) if oks else 0:.2f} m")
    for ok, dist, v in res:
        if not ok: print("FELL", {k: round(x, 3) for k, x in v.items()})
