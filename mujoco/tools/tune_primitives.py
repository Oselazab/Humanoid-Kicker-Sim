"""Tune walk / turn / nudge / settle together so ANY sequence of commands from READY keeps
the robot up (closed-loop play chains moves in unknown order).
Objective per candidate: random command sequences (new seeds each generation, shared by all
candidates), score = survival + how well each move does its job.
usage: python tools/tune_primitives.py gens [seed]   -> writes walk_cl.json, turn.json, nudge.json, settle.json"""
import sys, os, json, tempfile, numpy as np, multiprocessing as mp
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import moves

HERE = moves.HERE
WB = dict(crouch=(0.35, 0.8), swing=(0.1, 0.45), lift=(0.4, 1.1), push=(-0.05, 0.3), arm=(0.0, 0.5),
          t_lift=(0.05, 0.2), t_place=(0.04, 0.2), t_shift=(0.1, 0.35), lean=(-0.1, 0.15))
TB = dict(fwd=(-0.2, 0.8), back=(-0.6, 0.2), lift=(0.3, 1.1), push=(-0.1, 0.4), arm=(0.0, 0.8),
          t_lift=(0.04, 0.25), t_place=(0.04, 0.25), t_shift=(0.08, 0.4))
SB = dict(settle=(0.3, 1.5))
GROUPS = [("walk", WB), ("turn", TB), ("nudge", TB), ("settle", SB)]
CMDS = [("WALK", 2), ("WALK", 4), ("STEP", 0), ("TURN_L", 1), ("TURN_R", 1), ("NUDGE_L", 1), ("NUDGE_R", 1), ("WALK", 6)]
NSEQ, NCMD = 8, 7

def wrap(a): return (a + np.pi) % (2 * np.pi) - np.pi

def apply(P):
    moves.WALK, moves.TURN, moves.NUDGE, moves.SETTLE = P["walk"], P["turn"], P["nudge"], P["settle"]["settle"]

def ev(args):
    P, seeds = args
    apply(P)
    falls, stats = 0, {c: [] for c, _ in CMDS}
    for sd in seeds:
        rng = np.random.default_rng(sd)
        r = moves.SimRobot(); r.place_ball((9, 9)); r.send("READY")
        for i in range(NCMD):
            c, a = CMDS[rng.integers(len(CMDS))]
            x0, y0, a0 = r.pose2d()
            r.send(c, a)
            if r.fallen(): falls += 1; break
            x, y, a1 = r.pose2d(); cy, sy = np.cos(a0), np.sin(a0)
            stats[c].append((cy * (x - x0) + sy * (y - y0), np.degrees(wrap(a1 - a0))))
    surv = 1 - falls / len(seeds)
    def m(c, k): v = [s[k] for s in stats[c]]; return np.array(v) if v else np.array([0.0])
    turn = np.concatenate([m("TURN_L", 1), -m("TURN_R", 1)]); nudge = np.concatenate([m("NUDGE_L", 1), -m("NUDGE_R", 1)])
    walk = np.concatenate([m("WALK", 0) / 2, m("WALK", 0)])  # rough: per-step progress, all lengths mixed
    w2 = m("WALK", 1)
    score = (10 * surv
             + min(turn.mean(), 50) / 50 - turn.std() / 40
             + (1 - abs(nudge.mean() - 12) / 12) * 0.5 - nudge.std() / 40
             + min(np.concatenate([m("WALK", 0)]).mean() / 0.15, 1.0) - np.abs(w2).mean() / 40)
    return score, P, dict(surv=round(surv, 2), turn=round(float(turn.mean()), 1), turn_sd=round(float(turn.std()), 1),
                          nudge=round(float(nudge.mean()), 1), walk_dx=round(float(m("WALK", 0).mean()), 3), walk_dyaw=round(float(np.abs(w2).mean()), 1))

def perturb(rng, P, s):
    Q = {}
    for g, B in GROUPS:
        Q[g] = {k: float(np.clip(rng.normal(P[g][k], s * (hi - lo)), lo, hi)) for k, (lo, hi) in B.items()}
    return Q

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    gens = int(sys.argv[1]) if len(sys.argv) > 1 else 12
    rng = np.random.default_rng(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
    start = dict(walk=dict(moves.WALK), turn=dict(moves.TURN), nudge=dict(moves.nudge_params()), settle=dict(settle=moves.SETTLE))
    pop = [start] + [perturb(rng, start, 0.12) for _ in range(39)]
    best = None
    with parallel.pool(JOBS) as pool:
        for g in range(gens):
            seeds = [int(x) for x in rng.integers(0, 10**6, NSEQ)]
            res = sorted(pool.map(ev, [(P, seeds) for P in pop]), key=lambda r: -r[0])
            # re-check the top 4 on more sequences so a lucky draw doesn't win
            more = [int(x) for x in rng.integers(0, 10**6, 2 * NSEQ)]
            top = sorted(pool.map(ev, [(r[1], seeds + more) for r in res[:4]] + ([(best[1], seeds + more)] if best else [])), key=lambda r: -r[0])
            best = top[0]
            print(g, round(best[0], 2), best[2], flush=True)
            elite = [r[1] for r in top[:3]] + [r[1] for r in res[:6]]
            s = 0.08 * 0.85 ** g
            pop = [best[1]] + [perturb(rng, elite[i % len(elite)], s) for i in range(39)]
            json.dump(best[1], open(os.path.join(tempfile.gettempdir(), "tune_best.json"), "w"))
    print(json.dumps(best[1]))
