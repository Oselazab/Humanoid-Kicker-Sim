"""Static check: robot in READY at random poses, overhead render -> Tracker vs ground truth."""
import os, sys, numpy as np, mujoco, cv2
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "vision"), os.path.join(ROOT, "mujoco", "tools")]
from field_vision import config as C
from field_vision.geometry import Camera
from field_vision.tracker import Tracker
import moves

W, H = 1920, 1080
XML = os.path.join(ROOT, "mujoco", "model", "vision_scene.xml")

def make_robot():
    r = moves.SimRobot(model_path=XML)
    r.place_ball((9, 9)); r.place_robot(1.18, 0.57, 0); r.send("READY"); return r

def render(r, ren):
    ren.update_scene(r.d, camera="overhead")
    return cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)

if __name__ == "__main__":
    rng = np.random.default_rng(1)
    r = make_robot()
    ren = mujoco.Renderer(r.m, H, W)
    g = r.m.geom("chest_marker").id
    print("marker height in READY: %.4f m" % r.d.geom_xpos[g][2])
    cam = Camera.from_fov(W, H, C.CAMERA_HFOV); tr = Tracker(cam)
    r.place_ball((0.5, 0.3))
    err = tr.calibrate(render(r, ren)); print("field calib RMS px:", err, "cam pos", cam.position())
    errs = []
    for k in range(20):
        x, y, a = rng.uniform(0.3, 2.0), rng.uniform(0.25, 0.9), rng.uniform(-np.pi, np.pi)
        r.place_robot(x, y, a); bx, by = rng.uniform(0.2, 2.1), rng.uniform(0.15, 1.0)
        r.place_ball((bx, by))
        f = render(r, ren)
        if k == 0: cv2.imwrite("/tmp/overhead.png", f)
        rob, ball = tr.update(f)
        gx, gy, ga = r.pose2d()
        if rob is None: print("robot not seen", k); continue
        e = (np.hypot(rob[0]-gx, rob[1]-gy), abs(moves_wrap := ((rob[2]-ga+np.pi)%(2*np.pi)-np.pi)),
             np.hypot(ball[0]-bx, ball[1]-by) if ball else np.nan)
        errs.append(e)
    e = np.array(errs)
    print("n=%d pos err mean %.1f max %.1f mm | yaw err mean %.2f max %.2f deg | ball err mean %.1f max %.1f mm" % (
        len(e), 1e3*e[:,0].mean(), 1e3*e[:,0].max(), np.degrees(e[:,1].mean()), np.degrees(e[:,1].max()),
        1e3*np.nanmean(e[:,2]), 1e3*np.nanmax(e[:,2])))

def debug():
    r = make_robot(); ren = mujoco.Renderer(r.m, H, W)
    cam = Camera.from_fov(W, H, C.CAMERA_HFOV); tr = Tracker(cam); tr.calibrate(render(r, ren))
    for a in [0, 1.5, 3]:
        r.place_robot(1.0, 0.5, a); rob, _ = tr.update(render(r, ren)); gx, gy, ga = r.pose2d()
        g = r.d.geom_xpos[r.m.geom("chest_marker").id]
        c, s = np.cos(ga), np.sin(ga); d = np.array(rob[:2]) - [gx, gy]
        print("err robot frame fwd %.4f left %.4f" % (c*d[0]+s*d[1], -s*d[0]+c*d[1]), "marker", g.round(4), "torso", np.round([gx, gy], 4))
