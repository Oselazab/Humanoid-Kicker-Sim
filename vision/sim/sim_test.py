"""Closed-loop test in MuJoCo: overhead camera render -> Tracker -> Referee -> Planner -> robot move.
Everything the laptop would do runs unchanged; only the camera and the ESP32 are simulated.

  MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/sim_test.py [episodes] [seed]
"""
import os, sys, numpy as np, mujoco, cv2
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "vision"), os.path.join(ROOT, "mujoco", "tools")]
from field_vision import config as C
from field_vision.geometry import Camera
from field_vision.tracker import Tracker
from field_vision.planner import Planner
from field_vision.referee import Referee, goal_side
import moves

W, H = 1920, 1080
XML = os.path.join(ROOT, "mujoco", "model", "vision_scene.xml")
MAX_CMDS = 40

class Episode:
    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.r = moves.SimRobot(model_path=XML)
        self.ren = mujoco.Renderer(self.r.m, H, W)
        x, y, a = self.rng.uniform(0.35, 1.3), self.rng.uniform(0.3, 0.85), self.rng.uniform(-np.pi, np.pi)
        self.r.place_ball((9, 9)); self.r.place_robot(x, y, a)   # the model's origin is on the corner wall
        self.r.send("READY")
        while True:   # ball somewhere ahead of the robot's half, not touching it or a wall
            b = (self.rng.uniform(0.8, 1.9), self.rng.uniform(0.2, C.MAT_WIDTH - 0.2))
            if np.hypot(b[0] - x, b[1] - y) > 0.3: break
        self.r.place_ball(b)
        self.goal_seen = None
        # watch the ball while moves run, like the camera loop on the laptop
        self.r.on_frame, self.r.fps, self.r._next = self._watch, 15, self.r.d.time

    def _watch(self, m, d):
        bid = m.body("ball").id
        if self.goal_seen is None:
            self.goal_seen = goal_side(d.xpos[bid][:2])
            if self.goal_seen: self.goal_xy = d.xpos[bid][:2].copy()

    def frame(self):
        self.ren.update_scene(self.r.d, camera="overhead")
        return cv2.cvtColor(self.ren.render(), cv2.COLOR_RGB2BGR)

    def run(self, verbose=False):
        cam = Camera.from_fov(W, H, C.CAMERA_HFOV); trk = Tracker(cam)
        if trk.calibrate(self.frame()) is None:
            return "no calibration", 0
        plan, ref = Planner(), Referee(frames=1)
        log = []
        for n in range(MAX_CMDS):
            # let the ball stop rolling before looking (the laptop simply keeps reading frames)
            robot, ball = trk.update(self.frame())
            g = ref.update(ball) or self.goal_seen
            cmd = plan.next(robot, ball, goal=g)
            log.append((plan.state, cmd, None if robot is None else tuple(np.round(robot, 3)), None if ball is None else tuple(np.round(ball, 3))))
            if verbose: print(log[-1], flush=True)
            if cmd is None:
                return ("own goal" if g and g != C.ATTACK else "no goal?"), n
            if cmd[0] == "WAIT":
                self.r.run_keys([(0, moves.ready_pose()), (0.5, moves.ready_pose())])
                continue
            self.r.send(*cmd)
            if self.r.fallen():
                x, y, _ = self.r.pose2d()
                return "fell after %s %s at (%.2f, %.2f) (moves: %s)" % (cmd[0], cmd[1], x, y, " ".join(f"{l[1][0]}{l[1][1] or ''}" for l in log)), n + 1
            if cmd[0] == "CELEBRATE":
                return "goal", n + 1
        return "out of moves", MAX_CMDS

if __name__ == "__main__":
    eps = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    res = []
    for e in range(eps):
        out, n = Episode(seed + e).run(verbose=eps == 1)
        res.append(out); print(f"episode {seed + e}: {out} after {n} commands", flush=True)
    print("goals", sum(r == "goal" for r in res), "/", eps)
