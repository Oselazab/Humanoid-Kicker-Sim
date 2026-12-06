"""Camera intrinsics from a printed chessboard (do once per camera/lens).

  python -m field_vision.calibrate_camera --camera 0 [--dual-left] --cols 9 --rows 6 --square 0.025
Press SPACE to keep a view (move the board around, ~20 views), ESC to finish -> camera.yml
"""
import argparse, numpy as np, cv2
from .main import open_camera

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0); ap.add_argument("--dual-left", action="store_true")
    ap.add_argument("--width", type=int, default=1920); ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--cols", type=int, default=9); ap.add_argument("--rows", type=int, default=6)
    ap.add_argument("--square", type=float, default=0.025); ap.add_argument("--out", default="camera.yml")
    a = ap.parse_args()
    grab = open_camera(a.camera, a.dual_left, a.width, a.height)
    objp = np.zeros((a.rows * a.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    obj, img, size = [], [], None
    while True:
        f = grab(); g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY); size = g.shape[::-1]
        ok, c = cv2.findChessboardCorners(g, (a.cols, a.rows))
        v = f.copy()
        if ok: cv2.drawChessboardCorners(v, (a.cols, a.rows), c, ok)
        cv2.putText(v, f"views: {len(obj)}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        cv2.imshow("calib", cv2.resize(v, None, fx=0.5, fy=0.5)); k = cv2.waitKey(1)
        if k == 32 and ok:
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
            obj.append(objp); img.append(c)
        if k == 27: break
    rms, K, D, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    fs = cv2.FileStorage(a.out, cv2.FILE_STORAGE_WRITE); fs.write("K", K); fs.write("D", D); fs.release()
    print(f"RMS {rms:.3f} px -> {a.out}")

if __name__ == "__main__":
    main()
