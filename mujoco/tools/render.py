"""Render the kick to MP4 (two views side by side).
usage: python tools/render.py out.mp4 [kick_right.json]"""
import sys, json, subprocess, numpy as np, mujoco
sys.path.insert(0, __import__("os").path.dirname(__file__))
import kick

def main(out, params=None, w=960, h=540):
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    r = mujoco.Renderer(m, h, w)
    views = []
    for az, dist, look, el in ((125, 0.85, [0.05, -0.03, 0.16], -8), (-30, 2.0, [0.7, 0.0, 0.1], -20)):
        cam = mujoco.MjvCamera(); cam.lookat[:] = look; cam.distance = dist
        cam.azimuth = az; cam.elevation = el; views.append(cam)
    def grab(d):
        imgs = []
        for c in views:
            r.update_scene(d, c); imgs.append(r.render()[:, w // 6: w - w // 6])
        return np.concatenate(imgs, axis=1)
    res = kick.run(params=params, record=grab)
    fr = res.pop("frames")
    H, W = fr[0].shape[:2]
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                          "-s", f"{W}x{H}", "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", "-vcodec", "libx264", out],
                         stdin=subprocess.PIPE)
    for f in fr: p.stdin.write(f.tobytes())
    p.stdin.close(); p.wait()
    print(out, {k: round(float(v), 3) for k, v in res.items()})

if __name__ == "__main__":
    main(sys.argv[1], json.load(open(sys.argv[2] if len(sys.argv) > 2 else "kick_right.json")))
