"""Random command sequences from READY: how often does the robot fall?"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import moves

CMDS = [("WALK", 2), ("WALK", 4), ("WALK", 6), ("STEP", 0), ("TURN_L", 1), ("TURN_R", 1), ("NUDGE_L", 1), ("NUDGE_R", 1), ("TURN_L", 2), ("TURN_R", 2), ("TURN_L", 3), ("TURN_R", 3)]

def one(seed, n=8, settle=None):
    if settle is not None: moves.SETTLE = settle
    rng = np.random.default_rng(seed)
    r = moves.SimRobot(); r.place_ball((5, 5)); r.send("READY")
    for i in range(n):
        c = CMDS[rng.integers(len(CMDS))]
        r.send(*c)
        if r.fallen(): return (seed, i, c)
    return (seed, None, None)

def run(N=48, settle=None, jobs=0):
    with parallel.pool(jobs or os.cpu_count()) as p:
        res = p.starmap(one, [(s + 1000, 8, settle) for s in range(N)])
    falls = [r for r in res if r[1] is not None]
    return falls

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    for st in [float(a) for a in sys.argv[1:]] or [moves.SETTLE]:
        f = run(settle=st, jobs=JOBS); print("settle", st, "falls", len(f), f"/{len(range(48))}", [(c[0], c[1]) for _, _, c in f])
