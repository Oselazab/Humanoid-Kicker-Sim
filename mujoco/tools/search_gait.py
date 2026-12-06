"""Random search for gait parameters: walk forward straight without falling.
usage: python tools/search_gait.py seed > log; last line is the best params."""
import sys, os, json, numpy as np, multiprocessing as mp
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import gait

BOUNDS = dict(crouch=(0.2, 0.7), swing=(0.05, 0.6), lift=(0.1, 1.0), push=(-0.1, 0.4), arm=(0.0, 1.0),
              t_lift=(0.04, 0.3), t_place=(0.04, 0.3), t_shift=(0.05, 0.5), lean=(-0.1, 0.3))

def score(p):
    r = gait.run_gait(p)
    ok = r["tilt"] < 12 and r["max_tilt"] < 35 and abs(r["yaw"]) < 15
    s = r["dx"] - 0.5 * abs(r["dy"]) - 0.003 * abs(r["yaw"]) if ok else -1 + 0.01 * min(r["dx"], 0.5)
    return s, p, {k: float(v) for k, v in r.items()}

def sample(rng, center=None, sig=None):
    return {k: float(np.clip(rng.uniform(lo, hi) if center is None else rng.normal(center[k], sig * (hi - lo)), lo, hi))
            for k, (lo, hi) in BOUNDS.items()}

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
    best = None
    with parallel.pool(JOBS) as pool:
        cands = [sample(rng) for _ in range(400)]
        for it in range(14):
            res = sorted(pool.map(score, cands), key=lambda x: -x[0])
            if best is None or res[0][0] > best[0]: best = res[0]
            print(it, round(best[0], 3), {k: round(v, 3) for k, v in best[2].items()}, sum(r[0] > -0.5 for r in res), flush=True)
            elite = [r[1] for r in res[:20]]
            cands = [sample(rng, elite[i % 20], 0.15 * 0.8 ** it) for i in range(200)] + [best[1]]
    print(json.dumps(best[1]))
