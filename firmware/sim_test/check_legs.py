"""Replay the leg angles recorded by t_legs.cpp ("trace") on the CAD robot.

  python check_legs.py <Humanoid-Kicker-Sim/mujoco> trace.csv [--flip-hips]

Compares the foot path with the simulated move it came from, using the MuJoCo model's own
kinematics, and looks for robot parts hitting each other. The torso is held still.
"""
import csv, os, sys
from collections import defaultdict
R = os.path.abspath(sys.argv[1]); TRACE = os.path.abspath(sys.argv[2]); sys.path.insert(0, os.path.join(R, "tools"))
import numpy as np, mujoco
import export_leg_moves as ex, self_collision as sc
from kick import JOINTS, pose

flip = "--flip-hips" in sys.argv
c = sc.Checker(flip_hips=flip)
m, d = c.m, mujoco.MjData(c.m)


def foot(q):
    """Foot frame (mm, x forward, z up) and sole pitch, both legs, from MuJoCo."""
    d.qpos[:] = m.qpos0
    for j, v in q.items(): d.qpos[c.qadr[j]] = v
    mujoco.mj_kinematics(m, d)
    out = []
    for s in "lr":
        a = d.body(f"foot_{s}"); X = a.xmat.reshape(3, 3)
        out.append([a.xpos[0] * 1e3, a.xpos[2] * 1e3, np.degrees(np.arctan2(-X[2, 0], X[0, 0]))])
    return np.array(out)


rows = defaultdict(list)
for r in csv.DictReader(open(TRACE)): rows[r["move"]].append(r)
ref = foot(pose())
for name, keys in ex.TABLE:
    if name not in rows: print(name, "missing"); continue
    sim = np.array([foot(dict(zip(JOINTS, q))) - ref for q in ex.commands(m, keys)])
    got, hits, qs = [], {}, []
    for i, r in enumerate(rows[name]):
        q = {**pose(), **{f"{k}_pitch_{s}": float(r[f"{k}_{s}"]) for k in ("hip", "knee", "ankle") for s in "lr"}}
        got.append(foot(q) - ref); qs.append(list(q.values())[:6])
        if i % 4 == 0:
            c.set_pose(q)
            for p, (dep, vol, _) in c.hits().items(): hits[p] = max(hits.get(p, (0, 0)), (vol, dep))
    got = np.array(got); s = np.array([float(r["s"]) for r in rows[name]])
    want = np.stack([[np.interp(s, np.linspace(0, 1, len(sim)), sim[:, l, k]) for k in range(3)] for l in range(2)]).transpose(2, 0, 1)
    legs = [1] if name == "fixkick" else [0, 1]
    # best scale + shift between the two paths, then what is left is shape error
    a, b = want[:, legs, :2].reshape(-1, 2), got[:, legs, :2].reshape(-1, 2)
    if name == "ready": k, sh = 1.0, (b[-1] - a[-1]); a, b = a[-2:], b[-2:]
    else: am, bm = a.mean(0), b.mean(0); k = ((a - am) * (b - bm)).sum() / ((a - am) ** 2).sum(); sh = bm - k * am
    e = np.hypot(*(b - k * a - sh).T)
    sole = np.abs(got[:, legs, 2] - want[:, legs, 2]).max()
    hip = -np.degrees(min(min(float(r["hip_l"]), float(r["hip_r"])) for r in rows[name]))
    print(f"{name:8s} size {k:4.2f}  foot error mean {e.mean():.1f} max {e.max():.1f} mm  sole angle off by up to {sole:.0f} deg  hip forward {hip:.1f} deg  "
          + ("clear" if not hits else "; ".join(f"{a}-{b} {v:.0f} mm3 {dp:.1f} mm" for (a, b), (v, dp) in hits.items())))
