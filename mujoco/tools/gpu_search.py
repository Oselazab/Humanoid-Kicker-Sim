"""Large random search for the kick or the walk on the GPU (MuJoCo Warp), same objective
as search_kick.py / search_gait.py but with far more candidates per generation. The best
candidates are then re-scored on the CPU (exact physics) and saved.

usage (from the mujoco folder, in the Python that has mujoco-warp):
    python tools/gpu_search.py kick [seed] [first] [per_gen] [gens] [-j N]
    python tools/gpu_search.py gait [seed] [first] [per_gen] [gens] [-j N]
defaults: first 8192, per_gen 4096, gens 10 (kick) / 8 (gait).
Writes results/search_<kind>_gpu.json: the best candidates with GPU and CPU scores."""
import sys, os, json, time, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel, gpu_sim, search_kick, search_gait

CHUNK = 2048   # worlds per GPU batch (fits a 6 GB card)


def kick_score(r):
    ok = (r["final_tilt_deg"] < 10 and r["max_tilt_deg"] < 25 and abs(r["yaw_deg"]) < 10 and r["feet_slip"] < 0.03)
    s = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"])) - 0.01 * abs(r["ball_heading_deg"])
    return float(s if ok else -1 + 0.001 * min(r["ball_speed"], 1))


def gait_score(r):
    ok = r["tilt"] < 12 and r["max_tilt"] < 35 and abs(r["yaw"]) < 15
    return float(r["dx"] - 0.5 * abs(r["dy"]) - 0.003 * abs(r["yaw"]) if ok else -1 + 0.01 * min(r["dx"], 0.5))


KINDS = dict(kick=(search_kick, gpu_sim.kick_results, kick_score, 10),
             gait=(search_gait, gpu_sim.gait_results, gait_score, 8))


def evaluate(fn, score, cands):
    out = []
    for i in range(0, len(cands), CHUNK):
        part = cands[i:i + CHUNK]
        out += [(score(r), p, r) for p, r in zip(part, fn(part))]
    return out


def cpu_score(args):
    kind, p = args
    return KINDS[kind][0].score(p)[0]


if __name__ == "__main__":
    jobs = parallel.take_jobs()
    a = sys.argv[1:]
    kind = a[0]
    mod, fn, score, gens = KINDS[kind]
    seed = int(a[1]) if len(a) > 1 else 0
    first = int(a[2]) if len(a) > 2 else 8192
    per_gen = int(a[3]) if len(a) > 3 else 4096
    gens = int(a[4]) if len(a) > 4 else gens
    rng = np.random.default_rng(seed)
    sample = mod.sample
    t0, n, best, elite_n = time.perf_counter(), 0, None, 64
    cands = [sample(rng) for _ in range(first)]
    for it in range(gens + 1):
        res = sorted(evaluate(fn, score, cands), key=lambda x: -x[0]); n += len(cands)
        if best is None or res[0][0] > best[0][0]:
            best = res[:elite_n] if best is None else sorted(best + res[:elite_n], key=lambda x: -x[0])[:elite_n]
        else:
            best = sorted(best + res[:elite_n], key=lambda x: -x[0])[:elite_n]
        up = sum(r[0] > (0 if kind == "kick" else -0.5) for r in res)
        print(f"gen {it}: {len(cands)} trials, best {best[0][0]:.3f}, good {up}/{len(res)}, "
              f"{n} trials in {time.perf_counter() - t0:.0f} s", flush=True)
        if it == gens: break
        elite = [r[1] for r in best]
        sig = 0.15 * 0.8 ** it
        cands = [sample(rng, elite[i % elite_n], sig) for i in range(per_gen)]
    gpu_t = time.perf_counter() - t0
    # exact re-check of the top candidates on the CPU
    top = best[:32]
    with parallel.pool(jobs) as pool:
        cpu = pool.map(cpu_score, [(kind, r[1]) for r in top])
    ranked = sorted(zip(cpu, top), key=lambda x: -x[0])
    out = [dict(cpu_score=c, gpu_score=r[0], params=r[1]) for c, r in ranked]
    json.dump(dict(kind=kind, seed=seed, trials=n, gpu_seconds=round(gpu_t, 1), best=out),
              open(f"results/search_{kind}_gpu.json", "w"), indent=1)
    print(f"{n} trials on the GPU in {gpu_t:.0f} s ({n / gpu_t:.0f}/s). Top on CPU: "
          + ", ".join(f"{c:.3f} (gpu {r[0]:.3f})" for c, r in ranked[:5]))
    print(json.dumps(ranked[0][1][1]))
