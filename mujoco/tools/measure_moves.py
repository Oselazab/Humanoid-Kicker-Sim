"""Measure each primitive in MuJoCo from READY: displacement in the robot frame, yaw change, falls.
The numbers feed the planner constants in vision/field_vision/planner.py."""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import parallel
import moves

def wrap(a): return (a + np.pi) % (2 * np.pi) - np.pi

def measure(cmd, arg, reps=9, seed=0):
    rng = np.random.default_rng(seed); out = []
    for k in range(reps):
        r = moves.SimRobot(); r.place_ball((5, 5)); r.send("READY")
        # start from a slightly different state each time: a random number of short warm-up pairs
        for _ in range(k % 3): r.send("STEP")
        x0, y0, a0 = r.pose2d()
        r.send(cmd, arg)
        x1, y1, a1 = r.pose2d()
        c, s = np.cos(a0), np.sin(a0); dx, dy = x1 - x0, y1 - y0
        out.append((c * dx + s * dy, -s * dx + c * dy, np.degrees(wrap(a1 - a0)), r.fallen()))
    o = np.array(out, float)
    print(f"{cmd:9s} {arg}: fwd {o[:,0].mean()*100:6.1f}±{o[:,0].std()*100:4.1f} cm  side {o[:,1].mean()*100:5.1f}±{o[:,1].std()*100:4.1f} cm  "
          f"yaw {o[:,2].mean():6.1f}±{o[:,2].std():4.1f} deg  falls {int(o[:,3].sum())}/{reps}")
    return o

def _m(a): return measure(*a)

if __name__ == "__main__":
    JOBS = parallel.take_jobs()  # -j N: cores to use (default all)
    with parallel.pool(JOBS) as p: p.map(_m,  [("WALK", 2), ("WALK", 4), ("WALK", 6), ("TURN_L", 2), ("NUDGE_L", 2), ("STEP", 0), ("TURN_L", 1), ("TURN_R", 1),
                     ("NUDGE_L", 1), ("NUDGE_R", 1), ("CELEBRATE", 0)])
