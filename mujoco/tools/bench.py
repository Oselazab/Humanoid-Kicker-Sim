"""Speed benchmark: a fixed batch of kick-search trials (search_kick.score on random
parameters from a fixed seed), timed with 1 core and with more, and checked to give
identical results.  Run from the mujoco folder:
    python tools/bench.py [N trials, default 96] [seed, default 0] [-j list, default "1,all"]
e.g. python tools/bench.py 96 0 1,4,8,all"""
import sys, os, time, platform, numpy as np, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import parallel, search_kick


def batch(n, seed):
    rng = np.random.default_rng(seed)
    return [search_kick.sample(rng) for _ in range(n)]


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 96
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    plan = sys.argv[3] if len(sys.argv) > 3 else "1,all"
    jobs = [os.cpu_count() if j == "all" else int(j) for j in plan.split(",")]
    print(f"{platform.platform()} | {platform.processor() or platform.machine()} | {os.cpu_count()} logical cores")
    print(f"python {platform.python_version()} | mujoco {mujoco.__version__} | numpy {np.__version__}")
    print(f"batch: {n} kick trials, seed {seed}, sim time per trial "
          f"{search_kick.kick.default_kick(batch(1, seed)[0])[-1][0]:.2f} s or so")
    cands = batch(n, seed)
    ref, t1 = None, None
    for j in jobs:
        t0 = time.perf_counter()
        with parallel.pool(j) as pool:
            res = pool.map(search_kick.score, cands)
        dt = time.perf_counter() - t0
        scores = [r[0] for r in res]
        same = "" if ref is None else ("  results identical" if scores == ref else "  RESULTS DIFFER")
        ref = ref or scores; t1 = t1 or dt
        print(f"-j {j:3d}: {dt:7.1f} s  {n / dt:6.2f} trials/s  x{t1 / dt:4.1f}{same}", flush=True)
    print("score checksum", round(float(sum(ref)), 6))
