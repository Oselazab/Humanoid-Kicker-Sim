"""Video of one closed-loop episode: angled view following the robot, with the overhead
camera (what the laptop sees, plus its tracking) inset and the current command as a caption.
  MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/record.py [seed] [out.mp4]"""
import os, sys, subprocess, numpy as np, mujoco, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_test
from sim_test import Episode, C
from field_vision.tracker import Tracker

FPS, VW, VH = 30, 1280, 720
IW, IH = 448, 252

class Recorder(Episode):
    def __init__(self, seed, out):
        super().__init__(seed)
        m = self.r.m
        self.main = mujoco.Renderer(m, VH, VW); self.small = mujoco.Renderer(m, 1080, 1920)   # same size as the laptop frame, then shrunk
        self.cam = mujoco.MjvCamera(); self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.distance, self.cam.elevation, self.cam.azimuth = 1.5, -32, 245
        self.cam.lookat[:] = [C.MAT_LENGTH / 2, C.MAT_WIDTH / 2, 0.1]
        self.caption, self.track = "READY", None
        self.ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                                    "-s", f"{VW}x{VH}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                                    "-crf", "22", out], stdin=subprocess.PIPE)
        self.r.on_frame, self.r.fps, self.r._next = self._frame, FPS, self.r.d.time
        orig_send = self.r.send
        def send(cmd, arg=0):
            self.caption = f"{cmd} {arg}" if arg else cmd
            orig_send(cmd, arg)
        self.r.send = send
        orig_update = Tracker.update
        rec = self
        def update(trk, frame):
            out = orig_update(trk, frame)
            if trk is not getattr(rec, "live", None): rec.track = (trk.robot, trk.ball, trk)
            return out
        update.__wrapped__ = orig_update
        Tracker.update = update

    def _frame(self, m, d):
        self._watch(m, d)
        t = m.body("torso").id
        self.cam.lookat[:] = 0.85 * self.cam.lookat + 0.15 * np.array([d.xpos[t][0], d.xpos[t][1], 0.12])
        self.main.update_scene(d, self.cam)
        img = cv2.cvtColor(self.main.render(), cv2.COLOR_RGB2BGR)
        self.small.update_scene(d, camera="overhead")
        full = cv2.cvtColor(self.small.render(), cv2.COLOR_RGB2BGR)
        ins = cv2.resize(full, (IW, IH), interpolation=cv2.INTER_AREA)
        if self.track:
            trk = self.track[2]
            if not hasattr(self, "live"): self.live = Tracker(trk.cam)
            Tracker.update.__wrapped__(self.live, full) if hasattr(Tracker.update, "__wrapped__") else None
        if self.track and getattr(self, "live", None) and self.live.robot:
            (x, y, a), ball = self.live.robot, self.live.ball
            s = IW / 1920.0
            p0 = trk.cam.project([[x, y, 0]])[0] * s; p1 = trk.cam.project([[x + 0.15 * np.cos(a), y + 0.15 * np.sin(a), 0]])[0] * s
            cv2.arrowedLine(ins, tuple(map(int, p0)), tuple(map(int, p1)), (0, 0, 255), 2, tipLength=0.3)
            if ball:
                pb = trk.cam.project([[ball[0], ball[1], C.BALL_RADIUS]])[0] * s
                cv2.circle(ins, tuple(map(int, pb)), 7, (255, 0, 0), 2)
        cv2.rectangle(ins, (0, 0), (IW - 1, IH - 1), (255, 255, 255), 2)
        img[VH - IH - 12:VH - 12, VW - IW - 12:VW - 12] = ins
        cv2.putText(img, "overhead camera: live tracking", (VW - IW - 6, VH - IH - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.rectangle(img, (12, 12), (520, 64), (0, 0, 0), -1)
        cv2.putText(img, f"move: {self.caption}", (24, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        if self.goal_seen == C.ATTACK:
            cv2.putText(img, "GOAL", (VW // 2 - 90, 110), cv2.FONT_HERSHEY_DUPLEX, 2.2, (0, 220, 255), 4)
        self.ff.stdin.write(img.tobytes())

    def close(self):
        self.ff.stdin.close(); self.ff.wait()

if __name__ == "__main__":
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 201
    out = sys.argv[2] if len(sys.argv) > 2 else "closed_loop.mp4"
    rec = Recorder(seed, out)
    res = rec.run()
    rec.r.run_keys([(0, sim_test.moves.ready_pose()), (1.0, sim_test.moves.ready_pose())])
    rec.close(); print(res, out)
