"""Camera model, field calibration from the corner markers, pixel <-> floor rays."""
import numpy as np, cv2
from . import config as C

def aruco_detector():
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, C.ARUCO_DICT))
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(d, p)

def marker_corners_3d(center, size, z=0.0, yaw=0.0):
    """ArUco corner order: top-left, top-right, bottom-right, bottom-left, marker x right, y up."""
    h = size / 2
    local = np.array([[-h, h], [h, h], [h, -h], [-h, -h]])
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    xy = local @ R.T + np.asarray(center)
    return np.column_stack([xy, np.full(4, z)]).astype(np.float64)

class Camera:
    """Intrinsics K, distortion D, and pose in the field frame once calibrated."""
    def __init__(self, K, D=None):
        self.K = np.asarray(K, float); self.D = np.zeros(5) if D is None else np.asarray(D, float)
        self.rvec = self.tvec = None

    @staticmethod
    def from_fov(width, height, hfov_deg):
        f = (width / 2) / np.tan(np.radians(hfov_deg) / 2)
        return Camera([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]])

    @staticmethod
    def load(path):
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        return Camera(fs.getNode("K").mat(), fs.getNode("D").mat().ravel())

    def calibrate_field(self, corners, ids):
        """Find the camera pose from the corner markers seen in one image. Needs >= 2 markers."""
        obj, img = [], []
        for c, i in zip(corners, ids.ravel() if ids is not None else []):
            if int(i) in C.CORNER_MARKERS:
                obj.append(marker_corners_3d(C.CORNER_MARKERS[int(i)], C.CORNER_MARKER_SIZE))
                img.append(c.reshape(4, 2))
        if len(obj) < 2:
            return None
        obj, img = np.vstack(obj), np.vstack(img).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        self.rvec, self.tvec = rvec, tvec
        proj, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)
        return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))  # px RMS

    @property
    def R(self):
        return cv2.Rodrigues(self.rvec)[0]

    def position(self):
        return (-self.R.T @ self.tvec).ravel()

    def pixel_to_plane(self, uv, z=0.0):
        """Intersect the ray through pixel uv with the horizontal plane at height z (field frame)."""
        p = cv2.undistortPoints(np.array([[uv]], np.float64), self.K, self.D).ravel()
        ray_cam = np.array([p[0], p[1], 1.0])
        ray = self.R.T @ ray_cam
        o = self.position()
        s = (z - o[2]) / ray[2]
        return o + s * ray

    def project(self, pts3d):
        img, _ = cv2.projectPoints(np.asarray(pts3d, float).reshape(-1, 3), self.rvec, self.tvec, self.K, self.D)
        return img.reshape(-1, 2)
