"""Printable ArUco markers: 4 field corners (ids 0-3) and the robot chest markers (10, 11 us; 20, 21 them).

  python -m field_vision.make_markers --out markers/
Print at 100 % scale; the black square must measure exactly the size in config.py.
"""
import argparse, os, cv2, numpy as np
from . import config as C

def marker_png(mid, size_m, dpi=300, border_m=0.01):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, C.ARUCO_DICT))
    px = int(round(size_m / 0.0254 * dpi)); b = int(round(border_m / 0.0254 * dpi))
    img = cv2.aruco.generateImageMarker(d, mid, px)
    img = cv2.copyMakeBorder(img, b, b, b, b, cv2.BORDER_CONSTANT, value=255)
    cv2.putText(img, f"id {mid}  {size_m*100:.0f} cm  (top edge -> robot front)" if mid in C.ROBOT_MARKER_IDS else f"id {mid}  {size_m*100:.0f} cm",
                (5, img.shape[0] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 128, 1)
    return img

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="markers"); a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for mid in C.CORNER_MARKERS:
        cv2.imwrite(os.path.join(a.out, f"corner_{mid}.png"), marker_png(mid, C.CORNER_MARKER_SIZE))
    for mid in C.ROBOT_MARKER_IDS:
        cv2.imwrite(os.path.join(a.out, f"robot_{mid}.png"), marker_png(mid, C.ROBOT_MARKER_SIZE))
    print("PNG files at 300 dpi in", a.out, "- print at 100 % scale")

if __name__ == "__main__":
    main()
