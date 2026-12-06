"""Random search over kick keyframe parameters: maximise ball speed while staying upright."""
import sys, json, numpy as np, multiprocessing as mp
sys.path.insert(0, __import__("os").path.dirname(__file__))
import parallel
import kick

BOUNDS = dict(crouch=(0.1, 0.6), lean=(-0.2, 0.4), back_hip=(0.0, 0.9), back_knee=(0.2, 1.5),
              fwd_hip=(-1.3, -0.2), fwd_knee=(0.0, 0.8), toe=(-0.78, 0.2), arm=(0.0, 1.2),
              t_back=(0.05, 0.4), t_kick=(0.05, 0.3), t_hold=(0.0, 0.2), t_down=(0.05, 0.5))

def score(p):
    r = kick.run(params=p); r.pop("frames")
    ok = (r["final_tilt_deg"] < 10 and r["max_tilt_deg"] < 25 and abs(r["yaw_deg"]) < 10
          and r["feet_slip"] < 0.03)
    # reward the ball's forward speed, penalise sideways heading
    s = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"])) - 0.01 * abs(r["ball_heading_deg"])
    s = s if ok else -1 + 0.001 * min(r["ball_speed"], 1)
    return s, p, {k: float(v) for k, v in r.items()}

def sample(rng, center=None, sigma=None):
    p = {}
    for k, (lo, hi) in BOUNDS.items():
        v = rng.uniform(lo, hi) if center is None else rng.normal(center[k], sigma * (hi - lo))
        p[k] = float(np.clip(v, lo, hi))
    return p

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
    best = None
    with parallel.pool(JOBS) as pool:
        cands = [sample(rng) for _ in range(400)]
        for it in range(12):
            res = pool.map(score, cands)
            res.sort(key=lambda x: -x[0])
            if best is None or res[0][0] > best[0]: best = res[0]
            ok = sum(r[0] > 0 for r in res)
            print(it, "best", round(best[0], 3), "upright", ok, "/", len(res), flush=True)
            elite = [r[1] for r in res[:20]]
            sig = 0.15 * (0.8 ** it)
            cands = [sample(rng, elite[i % 20], sig) for i in range(200)] + [best[1]]
    print(json.dumps(best[1])); print(json.dumps(best[2]))
