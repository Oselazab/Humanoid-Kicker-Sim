"""Export the tuned kick as a joint trajectory (the servo commands, after the
MG996R speed limit) so Gazebo/ROS and the real ESP32 can replay exactly it.
usage: python tools/export_trajectory.py kick_right.json kick_trajectory.json [dt]"""
import sys, os, json, mujoco
sys.path.insert(0, os.path.dirname(__file__))
import kick

def main(src, dst, dt=0.01):
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    d = mujoco.MjData(m)
    pl = kick.Player(m, kick.default_kick(json.load(open(src))))
    pts, every = [], max(1, round(dt / m.opt.timestep))
    n = 0
    while d.time < pl.end:
        pl.step(d)
        if n % every == 0:
            pts.append({"t": round(n * m.opt.timestep, 4), "q": [round(float(x), 5) for x in pl.cmd]})
        n += 1
        d.time = n * m.opt.timestep  # commands only, no physics needed
    with open(dst, "w") as f:
        f.write('{"joints": %s, "dt": %s, "units": "s, rad", "points": [\n' % (json.dumps(kick.JOINTS), dt))
        f.write(",\n".join(json.dumps(p) for p in pts) + "\n]}\n")
    print(f"{dst}: {len(pts)} points, {pts[-1]['t']} s")

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], *(float(a) for a in sys.argv[3:]))
