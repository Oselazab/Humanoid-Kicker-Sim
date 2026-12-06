"""Robust local tuning of walk.json: must walk straight for 6, 8, 10 and 12 steps.
usage: python tools/refine_gait.py walk.json iters"""
import sys, os, json, numpy as np, multiprocessing as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import gait
import parallel
from search_gait import BOUNDS
def ev(args):
    p, steps = args
    r = gait.run_gait(p, steps=steps)
    ok = r["tilt"] < 10 and r["max_tilt"] < 30 and abs(r["yaw"]) < 10
    return (r["dx"] - 1.0 * abs(r["dy"]) - 0.01 * abs(r["yaw"]) - 0.01 * r["tilt"]) if ok else -1, r
def score(pool, p):
    res = pool.map(ev, [(p, s) for s in (6, 8, 10, 12)])
    return sum(x[0] for x in res), res[-1][1]
if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    best = json.load(open(sys.argv[1])); rng = np.random.default_rng(1)
    with parallel.pool(JOBS) as pool:
        bs = score(pool, best); print('start', round(bs[0], 3), {k: round(float(v), 3) for k, v in bs[1].items()}, flush=True)
        for it in range(int(sys.argv[2])):
            sig = 0.05 if it < 100 else 0.025
            c = {k: float(np.clip(best[k] + rng.normal(0, sig * (hi - lo)), lo, hi)) for k, (lo, hi) in BOUNDS.items()}
            s = score(pool, c)
            if s[0] > bs[0]:
                best, bs = c, s; print(it, round(s[0], 3), {k: round(float(v), 3) for k, v in s[1].items()}, flush=True)
    print(json.dumps(best))
