"""Where must the ball be (robot frame, relative to the torso origin the camera tracks)
for the KICK move to send it straight and far?  Grid over ball offsets, from READY."""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import moves

def ev(args):
    fx, sy, pre = args
    r = moves.SimRobot(); r.place_ball((9, 9)); r.send("READY")
    for c in pre: r.send(c, 1 if c.startswith(("TURN", "NUDGE")) else 0)
    x, y, a = r.pose2d(); c, s = np.cos(a), np.sin(a)
    b0 = np.array([x + c * fx - s * sy, y + s * fx + c * sy]); r.place_ball(b0)
    r.send("KICK")
    b = r.d.xpos[r.m.body("ball").id][:2]; d = b - b0
    # ball keeps rolling: extrapolate nothing, just read where it is 1 s after the move + its velocity
    v = r.d.qvel[r.m.jnt_dofadr[r.m.joint("ball").id]:][:2]
    head = np.degrees(np.arctan2(d[1], d[0]) - a); head = (head + 180) % 360 - 180
    return fx, sy, float(np.linalg.norm(d)), float(head), bool(r.fallen())

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    pres = [[], ["STEP"], ["NUDGE_L"]]
    grid = [(fx, sy, pre) for fx in np.arange(0.06, 0.20, 0.02) for sy in np.arange(-0.11, 0.0, 0.02) for pre in pres]
    with parallel.pool(JOBS) as p: res = p.map(ev, grid)
    import collections; agg = collections.defaultdict(list)
    for fx, sy, dist, head, fell in res: agg[(round(fx, 2), round(sy, 2))].append((dist, head, fell))
    print(" fx    sy   dist(min/mean)  heading(mean±sd)  falls")
    for k in sorted(agg):
        v = np.array(agg[k], float)
        print(f"{k[0]:.2f} {k[1]:+.2f}  {v[:,0].min():.2f}/{v[:,0].mean():.2f} m   {v[:,1].mean():+6.1f}±{v[:,1].std():4.1f}   {int(v[:,2].sum())}")
