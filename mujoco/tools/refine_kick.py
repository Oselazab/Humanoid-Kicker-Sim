"""Robust local refinement of a kick: perturb the current parameters and keep
changes that do better averaged over a fixed set of model variations
(from tools/robustness.py). usage: python tools/refine_kick.py kick_right.json [iters]"""
import sys, os, json, numpy as np, multiprocessing as mp
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import kick, robustness
from search_kick import BOUNDS

SEEDS = range(1000, 1012)  # 12 fixed variations + the nominal model

def one(args):
    p, seed = args
    tweak = None if seed is None else (lambda m, v=robustness.variant(seed): robustness.apply(m, v))
    r = kick.run(params=p, tweak=tweak); r.pop("frames")
    up = r["final_tilt_deg"] < 10 and abs(r["yaw_deg"]) < 15 and r["max_tilt_deg"] < 30
    fwd = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"]))
    fwd -= 0.01 * abs(r["ball_heading_deg"]) + 2.0 * r["feet_slip"]  # straight kick, planted foot
    return (1.0 if up else 0.0), fwd if up else 0.0, abs(r["yaw_deg"])

def score(pool, p):
    res = pool.map(one, [(p, s) for s in [None, *SEEDS]])
    up = np.mean([r[0] for r in res]); fwd = np.mean([r[1] for r in res]); yaw = np.mean([r[2] for r in res])
    return up * 3 + fwd - 0.02 * yaw, up, fwd

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    best = json.load(open(sys.argv[1])); iters = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    rng = np.random.default_rng(int(sys.argv[3]) if len(sys.argv) > 3 else 0)
    with parallel.pool(JOBS) as pool:
        bs = score(pool, best); print("start", [round(x, 3) for x in bs], flush=True)
        for it in range(iters):
            sig = 0.06 if it < iters // 2 else 0.03
            cand = {k: float(np.clip(best[k] + rng.normal(0, sig * (hi - lo)), lo, hi)) for k, (lo, hi) in BOUNDS.items()}
            s = score(pool, cand)
            if s[0] > bs[0]:
                best, bs = cand, s
                print(it, "better", [round(x, 3) for x in bs], flush=True)
    print(json.dumps(best))
