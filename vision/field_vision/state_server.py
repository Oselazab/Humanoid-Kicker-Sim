"""One camera, one vision laptop, every team: broadcast the field state over Wi-Fi.

  python -m field_vision.state_server --camera 0 [--calib camera.yml] [--port 4211]

Sends a JSON datagram to the LAN broadcast address ~15 times a second:
  {"t": 12.34, "ball": [x, y] | null, "robots": {"10": [x, y, yaw], ...},
   "score": {"right": 0, "left": 0}, "goal": "right" | null}
Field frame and units as in config.py (metres, radians). Each team's laptop (or robot)
listens on the port and runs its own planner; this machine only sees and referees.
"""
import argparse, json, socket, time
from .geometry import Camera
from .tracker import Tracker
from .referee import Referee
from .main import open_camera
from . import config as C

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--dual-left", action="store_true")
    ap.add_argument("--width", type=int, default=1920); ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--hfov", type=float, default=C.CAMERA_HFOV)
    ap.add_argument("--calib")
    ap.add_argument("--port", type=int, default=4211)
    ap.add_argument("--broadcast", default="255.255.255.255")
    a = ap.parse_args()
    grab = open_camera(a.camera, a.dual_left, a.width, a.height)
    cam = Camera.load(a.calib) if a.calib else Camera.from_fov(a.width, a.height, a.hfov)
    trk, ref = Tracker(cam), Referee()
    while (err := trk.calibrate(grab())) is None or err > 3.0:
        print("waiting for >= 2 corner markers ..."); time.sleep(0.5)
    print(f"field calibrated ({err:.2f} px); broadcasting on udp/{a.port}")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    t0 = time.time()
    while True:
        _, ball = trk.update(grab())
        goal = ref.update(ball)
        msg = {"t": round(time.time() - t0, 3), "ball": None if ball is None else [round(v, 4) for v in ball],
               "robots": {str(k): [round(v, 4) for v in p] for k, p in trk.robots.items()},
               "score": ref.score, "goal": goal}
        sock.sendto(json.dumps(msg).encode(), (a.broadcast, a.port))
        if goal:
            print("GOAL", goal, ref.score)

def listen(port=4211):
    """Helper for a team laptop: yields the decoded state messages."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", port))
    while True:
        data, _ = s.recvfrom(4096)
        yield json.loads(data)

if __name__ == "__main__":
    main()
