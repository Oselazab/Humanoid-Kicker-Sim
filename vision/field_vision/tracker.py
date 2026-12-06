"""Robot pose (ArUco marker on the chest top) and ball position from one frame."""
import numpy as np, cv2
from . import config as C
from .geometry import aruco_detector

class Tracker:
    BALL_HOLD_FRAMES = 5

    def __init__(self, camera):
        self.cam = camera
        self.det = aruco_detector()
        self.robot = None   # (x, y, yaw) of the torso origin, field frame
        self.robots = {}    # marker id -> (x, y, yaw), every robot on the field
        self.ball = None    # (x, y)
        self._last_ball, self._ball_age = None, 0

    def calibrate(self, frame, tries_ok=1.5):
        corners, ids, _ = self.det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        err = self.cam.calibrate_field(corners, ids)
        return err

    def update(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        self.robots = self._robots(corners, ids)
        self.robot = self.robots.get(C.ROBOT_MARKER_ID)
        self.ball = self._ball(frame)
        return self.robot, self.ball

    def _robots(self, corners, ids):
        out = {}
        if ids is None:
            return out
        for c, i in zip(corners, ids.ravel()):
            if int(i) in C.ROBOT_MARKER_IDS:
                out[int(i)] = self._pose(c)
        return out

    def _pose(self, c):
        """Torso pose from one chest marker. Assumes every robot carries its marker the same way."""
        c = c.reshape(4, 2)
        # each corner -> its point on the plane at marker height
        pts = np.array([self.cam.pixel_to_plane(uv, C.ROBOT_MARKER_HEIGHT)[:2] for uv in c])
        centre = pts.mean(axis=0)
        # marker "up" edge (bottom-left -> top-left) points along the robot's +x
        fwd = (pts[0] + pts[1]) / 2 - (pts[3] + pts[2]) / 2
        yaw = np.arctan2(fwd[1], fwd[0])
        ox, oy = C.ROBOT_MARKER_OFFSET
        cy, sy = np.cos(yaw), np.sin(yaw)
        x = centre[0] - (cy * ox - sy * oy)
        y = centre[1] - (sy * ox + cy * oy)
        return float(x), float(y), float(yaw)

    def _ball(self, frame):
        """Tennis ball = round yellow blob of the right size. Printed yellow logos are
        similar in colour but not round; if the robot hides the ball, keep the last fix
        for a few frames."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(C.BALL_HSV_LO), np.array(C.BALL_HSV_HI))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_score = None, 0.0
        f = self.cam.K[0, 0]
        for c in contours:
            area = cv2.contourArea(c)
            if area < 30:
                continue
            (u, v), r = cv2.minEnclosingCircle(c)
            fill = area / (np.pi * r * r)                 # 1 for a disc, ~0.6 for a 2:1 rectangle
            p = self.cam.pixel_to_plane((u, v), C.BALL_RADIUS)
            dist = np.linalg.norm(self.cam.position() - p)
            r_exp = f * C.BALL_RADIUS / dist               # expected radius in pixels
            size = r / r_exp
            if fill < 0.7 or not 0.6 < size < 1.4:
                continue
            score = fill - abs(1 - size)
            if self._last_ball is not None:                # prefer the blob near the last fix
                score -= 0.5 * min(np.hypot(p[0] - self._last_ball[0], p[1] - self._last_ball[1]), 1.0)
            if score > best_score:
                best, best_score = (float(p[0]), float(p[1])), score
        if best is not None:
            self._last_ball, self._ball_age = best, 0
            return best
        self._ball_age += 1
        return self._last_ball if self._ball_age <= self.BALL_HOLD_FRAMES else None

    def draw(self, frame):
        out = frame.copy()
        if self.robot:
            x, y, a = self.robot
            p0 = self.cam.project([[x, y, 0]])[0]; p1 = self.cam.project([[x + 0.15 * np.cos(a), y + 0.15 * np.sin(a), 0]])[0]
            cv2.arrowedLine(out, tuple(map(int, p0)), tuple(map(int, p1)), (0, 0, 255), 2)
        if self.ball:
            p = self.cam.project([[self.ball[0], self.ball[1], C.BALL_RADIUS]])[0]
            cv2.circle(out, tuple(map(int, p)), 12, (255, 0, 0), 2)
        return out
