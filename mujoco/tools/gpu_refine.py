"""Robust tuning on the GPU, with the objectives of refine_kick.py and refine_gait.py but a
whole population per generation instead of one candidate at a time.

kick: every candidate is scored on the nominal model plus model variations (ball placement,
      friction, servo stiffness/torque, payload, battery; see robustness.py). Default: the 12
      variations of refine_kick.py. --variants N uses N other variations (seeds 5000...), so
      robustness.py's 64 variations (seeds 0-63) stay an unseen test.
gait: every candidate walks 6, 8, 10 and 12 steps. --objective distance (default, as
      refine_gait.py) rewards distance per step; --objective speed rewards forward speed (m/s)
      and penalises sideways drift harder.
The best few are re-scored on the CPU with the same objective (exact physics) and saved to
results/refine_<kind>_gpu.json (or --out FILE).

usage (from the mujoco folder, in the Python that has mujoco-warp):
    python tools/gpu_refine.py kick|gait start.json [more.json ...] [--pop 1024] [--gens 8] [--seed 0]
           [--variants N] [--objective distance|speed] [--out FILE] [-j N]"""
import sys, os, json, time, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel, robustness, refine_kick, kick, gait
from search_kick import BOUNDS as KB
from search_gait import BOUNDS as GB

CHUNK = 2048
STEPS = (6, 8, 10, 12)


def chunks(fn, cands, *a, **k):
    out = []
    for i in range(0, len(cands), CHUNK):
        out += fn(cands[i:i + CHUNK], *a, **k)
    return out


def kick_seeds(nvar):
    return [None, *(refine_kick.SEEDS if nvar is None else range(5000, 5000 + nvar))]


def tweak_for(seed):
    return None if seed is None else (lambda m, v=robustness.variant(seed): robustness.apply(m, v))


def kick_terms(r):
    """refine_kick.one on a result dict: (up, fwd, |yaw|)."""
    u = r["final_tilt_deg"] < 10 and abs(r["yaw_deg"]) < 15 and r["max_tilt_deg"] < 30
    f = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"])) - 0.01 * abs(r["ball_heading_deg"]) - 2.0 * r["feet_slip"]
    return float(u), (f if u else 0.0), abs(r["yaw_deg"])


def kick_total(terms):
    up, fwd, yaw = np.mean(terms, axis=0)
    return float(up * 3 + fwd - 0.02 * yaw), float(up), float(fwd)


def gait_term(r, objective):
    ok = r["tilt"] < 10 and r["max_tilt"] < 30 and abs(r["yaw"]) < 10
    if not ok: return -1.0
    if objective == "speed":
        return 10 * r["dx"] / r["time"] - 5.0 * abs(r["dy"]) - 0.01 * abs(r["yaw"]) - 0.01 * r["tilt"]
    return r["dx"] - 1.0 * abs(r["dy"]) - 0.01 * abs(r["yaw"]) - 0.01 * r["tilt"]


def kick_scores_gpu(cands, nvar, objective):
    import gpu_sim
    terms = [[] for _ in cands]
    for seed in kick_seeds(nvar):
        for i, r in enumerate(chunks(gpu_sim.kick_results, cands, tweak=tweak_for(seed))):
            terms[i].append(kick_terms(r))
    return [kick_total(t) for t in terms]


def gait_scores_gpu(cands, nvar, objective):
    import gpu_sim
    tot = np.zeros(len(cands)); last = None
    for steps in STEPS:
        last = chunks(gpu_sim.gait_results, cands, steps=steps)
        tot += [gait_term(r, objective) for r in last]
    return [(float(s), float(r["dx"] / r["time"])) for s, r in zip(tot, last)]


def cpu_check(args):
    """The same objective on the CPU (kick.run / gait.run_gait)."""
    kind, p, nvar, objective = args
    if kind == "kick":
        terms = []
        for seed in kick_seeds(nvar):
            r = kick.run(params=p, tweak=tweak_for(seed)); r.pop("frames")
            terms.append(kick_terms(r))
        return kick_total(terms)
    rs = [gait.run_gait(p, steps=s) for s in STEPS]
    return float(sum(gait_term(r, objective) for r in rs)), float(rs[-1]["dx"] / rs[-1]["time"])


def opt(a, name, default, cast):
    if name in a:
        i = a.index(name); v = cast(a[i + 1]); del a[i:i + 2]; return v
    return default


if __name__ == "__main__":
    jobs = parallel.take_jobs()
    a = sys.argv[1:]
    pop = opt(a, "--pop", 1024, int); gens = opt(a, "--gens", 8, int); seed = opt(a, "--seed", 0, int)
    nvar = opt(a, "--variants", None, int); objective = opt(a, "--objective", "distance", str)
    out_file = opt(a, "--out", None, str)
    kind, starts = a[0], [json.load(open(f)) for f in a[1:]]
    out_file = out_file or f"results/refine_{kind}_gpu.json"
    B, scores = (KB, kick_scores_gpu) if kind == "kick" else (GB, gait_scores_gpu)
    rng = np.random.default_rng(seed)
    perturb = lambda p, s: {k: float(np.clip(p[k] + rng.normal(0, s * (hi - lo)), lo, hi)) for k, (lo, hi) in B.items()}
    t0, n = time.perf_counter(), 0
    cands = starts + [perturb(starts[i % len(starts)], 0.06) for i in range(pop - len(starts))]
    best = []
    for g in range(gens):
        res = sorted(zip(scores(cands, nvar, objective), cands), key=lambda x: -x[0][0]); n += len(cands)
        best = sorted(best + res[:32], key=lambda x: -x[0][0])[:32]
        print(f"gen {g}: best {[round(v, 3) for v in best[0][0]]}, median {res[len(res) // 2][0][0]:.3f}, "
              f"{n} candidates in {time.perf_counter() - t0:.0f} s", flush=True)
        sig = 0.06 * 0.75 ** g
        elite = [b[1] for b in best[:16]]
        cands = [b[1] for b in best[:4]] + [perturb(elite[i % 16], sig) for i in range(pop - 4)]
    gpu_t = time.perf_counter() - t0
    top = best[:12]
    with parallel.pool(jobs) as pool:
        cpu = pool.map(cpu_check, [(kind, b[1], nvar, objective) for b in top])
    ranked = sorted(zip(cpu, top), key=lambda x: -x[0][0])
    os.makedirs(os.path.dirname(out_file) or ".", exist_ok=True)
    json.dump(dict(kind=kind, candidates=n, gpu_seconds=round(gpu_t, 1), variants=nvar, objective=objective,
                   best=[dict(cpu=[float(v) for v in c], gpu=list(b[0]), params=b[1]) for c, b in ranked]),
              open(out_file, "w"), indent=1)
    print(f"{n} candidates on the GPU in {gpu_t:.0f} s. Top on CPU: "
          + ", ".join(f"{c[0]:.3f} (gpu {b[0][0]:.3f})" for c, b in ranked[:5]))
    print(json.dumps(ranked[0][1][1]))
