"""Robust tuning on the GPU, with the objectives of refine_kick.py and refine_gait.py but a
whole population per generation instead of one candidate at a time.

kick: every candidate is scored on the nominal model plus the 12 model variations of
      refine_kick.py (ball placement, friction, servo stiffness/torque, payload, battery).
gait: every candidate must walk straight for 6, 8, 10 and 12 steps (refine_gait.py).
The best few are re-scored on the CPU (exact physics) and saved to results/refine_<kind>_gpu.json.

usage (from the mujoco folder, in the Python that has mujoco-warp):
    python tools/gpu_refine.py kick|gait start.json [more.json ...] [--pop 1024] [--gens 8] [--seed 0] [-j N]"""
import sys, os, json, time, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel, gpu_sim, robustness, refine_kick, refine_gait
from search_kick import BOUNDS as KB
from search_gait import BOUNDS as GB

CHUNK = 2048


def chunks(fn, cands, *a, **k):
    out = []
    for i in range(0, len(cands), CHUNK):
        out += fn(cands[i:i + CHUNK], *a, **k)
    return out


def kick_scores(cands):
    """refine_kick.score for every candidate: (score, up, fwd)."""
    up = np.zeros(len(cands)); fwd = np.zeros(len(cands)); yaw = np.zeros(len(cands))
    seeds = [None, *refine_kick.SEEDS]
    for seed in seeds:
        tweak = None if seed is None else (lambda m, v=robustness.variant(seed): robustness.apply(m, v))
        for i, r in enumerate(chunks(gpu_sim.kick_results, cands, tweak=tweak)):
            u = r["final_tilt_deg"] < 10 and abs(r["yaw_deg"]) < 15 and r["max_tilt_deg"] < 30
            f = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"])) - 0.01 * abs(r["ball_heading_deg"]) - 2.0 * r["feet_slip"]
            up[i] += u; fwd[i] += f if u else 0.0; yaw[i] += abs(r["yaw_deg"])
    up, fwd, yaw = up / len(seeds), fwd / len(seeds), yaw / len(seeds)
    return [(float(s), float(u), float(f)) for s, u, f in zip(up * 3 + fwd - 0.02 * yaw, up, fwd)]


def gait_scores(cands):
    """refine_gait.score for every candidate: (score, dx over 12 steps)."""
    tot = np.zeros(len(cands)); last = None
    for steps in (6, 8, 10, 12):
        res = chunks(gpu_sim.gait_results, cands, steps=steps)
        for i, r in enumerate(res):
            ok = r["tilt"] < 10 and r["max_tilt"] < 30 and abs(r["yaw"]) < 10
            tot[i] += (r["dx"] - 1.0 * abs(r["dy"]) - 0.01 * abs(r["yaw"]) - 0.01 * r["tilt"]) if ok else -1
        last = res
    return [(float(s), float(r["dx"])) for s, r in zip(tot, last)]


def cpu_check(args):
    kind, p = args
    if kind == "kick":
        return refine_kick.score(parallel._Serial(), p)
    s, r = refine_gait.score(parallel._Serial(), p)
    return s, float(r["dx"])


def opt(a, name, default, cast):
    if name in a:
        i = a.index(name); v = cast(a[i + 1]); del a[i:i + 2]; return v
    return default


if __name__ == "__main__":
    jobs = parallel.take_jobs()
    a = sys.argv[1:]
    pop = opt(a, "--pop", 1024, int); gens = opt(a, "--gens", 8, int); seed = opt(a, "--seed", 0, int)
    kind, starts = a[0], [json.load(open(f)) for f in a[1:]]
    B, scores = (KB, kick_scores) if kind == "kick" else (GB, gait_scores)
    rng = np.random.default_rng(seed)
    perturb = lambda p, s: {k: float(np.clip(p[k] + rng.normal(0, s * (hi - lo)), lo, hi)) for k, (lo, hi) in B.items()}
    t0, n = time.perf_counter(), 0
    cands = starts + [perturb(starts[i % len(starts)], 0.06) for i in range(pop - len(starts))]
    best = []
    for g in range(gens):
        res = sorted(zip(scores(cands), cands), key=lambda x: -x[0][0]); n += len(cands)
        best = sorted(best + res[:32], key=lambda x: -x[0][0])[:32]
        print(f"gen {g}: best {[round(v, 3) for v in best[0][0]]}, median {res[len(res) // 2][0][0]:.3f}, "
              f"{n} candidates in {time.perf_counter() - t0:.0f} s", flush=True)
        sig = 0.06 * 0.75 ** g
        elite = [b[1] for b in best[:16]]
        cands = [b[1] for b in best[:4]] + [perturb(elite[i % 16], sig) for i in range(pop - 4)]
    gpu_t = time.perf_counter() - t0
    top = best[:12]
    with parallel.pool(jobs) as pool:
        cpu = pool.map(cpu_check, [(kind, b[1]) for b in top])
    ranked = sorted(zip(cpu, top), key=lambda x: -x[0][0])
    json.dump(dict(kind=kind, candidates=n, gpu_seconds=round(gpu_t, 1),
                   best=[dict(cpu=[float(v) for v in c], gpu=list(b[0]), params=b[1]) for c, b in ranked]),
              open(f"results/refine_{kind}_gpu.json", "w"), indent=1)
    print(f"{n} candidates on the GPU in {gpu_t:.0f} s. Top on CPU: "
          + ", ".join(f"{c[0]:.3f} (gpu {b[0][0]:.3f})" for c, b in ranked[:5]))
    print(json.dumps(ranked[0][1][1]))
