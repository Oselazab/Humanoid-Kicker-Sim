"""Run the robot from the field camera.

  python -m field_vision.main --camera 0 --robot 192.168.4.1
  python -m field_vision.main --camera 0 --dual-left --calib camera.yml --dry-run   # watch only

Put the camera 2.0 m above the mat centre (webcam; 1.5 m for the GXIVISION) looking straight down, with all four corner
markers in view at start-up (the robot may hide one later).
"""
import argparse, time, cv2
from .geometry import Camera
from .tracker import Tracker
from .planner import Planner
from .referee import Referee
from .link import EspLink
from . import config as C

def open_camera(index, dual_left, width, height):
    cap = cv2.VideoCapture(index)
    w = width * 2 if dual_left else width
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    def grab():
        for _ in range(3):           # drop stale buffered frames
            cap.grab()
        ok, f = cap.read()
        if not ok:
            raise RuntimeError("camera read failed")
        return f[:, : f.shape[1] // 2] if dual_left else f
    return grab

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--dual-left", action="store_true", help="GXIVISION dual-lens: use the left half of the 3840x1080 frame")
    ap.add_argument("--width", type=int, default=1920); ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--hfov", type=float, default=C.CAMERA_HFOV, help="used if no --calib file")
    ap.add_argument("--calib", help="camera.yml from field_vision.calibrate_camera")
    ap.add_argument("--robot", default="192.168.4.1"); ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    grab = open_camera(a.camera, a.dual_left, a.width, a.height)
    cam = Camera.load(a.calib) if a.calib else Camera.from_fov(a.width, a.height, a.hfov)
    trk, plan, ref = Tracker(cam), Planner(), Referee()
    seen = {"goal": None}
    def watch():                      # during a move: keep refereeing so a quick wall touch is not missed
        _, b = trk.update(grab())
        seen["goal"] = seen["goal"] or ref.update(b)
    while True:
        err = trk.calibrate(grab())
        if err is not None and err < 3.0:
            print(f"field calibrated, reprojection {err:.2f} px, camera at {cam.position().round(2)} m"); break
        print("waiting for >= 2 corner markers ..."); time.sleep(0.5)
    link = None if a.dry_run else EspLink(a.robot)
    if link: link.send("READY")
    while True:
        frame = grab()
        robot, ball = trk.update(frame)
        cmd = plan.next(robot, ball, goal=ref.update(ball) or seen["goal"]); seen["goal"] = None
        view = trk.draw(frame)
        cv2.putText(view, f"{plan.state} -> {cmd}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.imshow("field", cv2.resize(view, None, fx=0.5, fy=0.5))
        if cv2.waitKey(1) == 27 or cmd is None:
            break
        print(f"robot={robot} ball={ball} -> {cmd}")
        if link and cmd[0] != "WAIT":
            link.send(*cmd, while_waiting=watch)
        elif not link:
            time.sleep(0.5)

if __name__ == "__main__":
    main()
