"""Video of the field with only the ball moving: no robot anywhere in the scene.

Loads mujoco/model/vision_scene.xml, strips every robot part (bodies, meshes, chest
marker, actuators, sensors), then gives the tennis ball a few scripted pushes so it
drops in, rolls, bounces off the walls and finally scores on the right end wall.
Angled view with the overhead camera inset.

  MUJOCO_GL=glfw xvfb-run -a python3 vision/sim/ball_only_video.py [out.mp4]
"""
import os, sys, subprocess, xml.etree.ElementTree as ET
import numpy as np, mujoco, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from field_vision import config as C

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MODEL_DIR = os.path.join(ROOT, "mujoco", "model")
FPS, VW, VH = 30, 1280, 720
IW, IH = 384, 216
R = C.BALL_RADIUS

# (time s, vx, vy): the ball's velocity is set at these moments (a "push");
# "goal" = aim at the middle of the right end wall at that speed
PUSHES = [(1.6, 1.4, 0.9), (4.0, -1.1, -1.0), (7.0, 0.9, 0.9), (9.5, "goal", 1.7)]
DROP = (0.45, 0.35, 0.30)        # ball starts in the air near the left end and bounces in
END_AFTER_GOAL = 2.0             # s of video after the goal


def ball_only_xml():
    tree = ET.parse(os.path.join(MODEL_DIR, "vision_scene.xml"))
    root = tree.getroot()
    wb = root.find("worldbody")
    for b in list(wb.findall("body")):
        if b.get("name") != "ball":
            wb.remove(b)                                   # torso + every child link, chest marker, battery
    for tag in ("actuator", "sensor", "default", "keyframe", "contact", "equality"):
        for el in root.findall(tag):
            root.remove(el)
    keep = {"mat", "m0", "m1", "m2", "m3"}                 # field meshes and the four corner markers
    asset = root.find("asset")
    for el in list(asset):
        if el.tag in ("mesh", "texture", "material") and el.get("type") != "skybox" \
                and el.get("name") not in keep | {"grid", "grass"}:
            asset.remove(el)
    # paths stay relative to the model folder
    root.find("compiler").set("meshdir", ".")
    for el in asset.findall("mesh"):
        el.set("file", "vision/" + os.path.basename(el.get("file")))
    root.find("option").set("timestep", "0.001")
    return ET.tostring(root, encoding="unicode")


def check_no_robot(m):
    bodies = [m.body(i).name for i in range(m.nbody)]
    assert bodies == ["world", "ball"], bodies
    assert m.nu == 0 and m.nsensor == 0 and m.njnt == 1
    meshes = sorted(m.mesh(i).name for i in range(m.nmesh))
    assert meshes == ["m0", "m1", "m2", "m3", "mat"], meshes
    geoms = sorted(m.geom(i).name for i in range(m.ngeom))
    print("bodies:", bodies, "\ngeoms:", geoms)


def main(out):
    old = os.getcwd(); os.chdir(MODEL_DIR)
    m = mujoco.MjModel.from_xml_string(ball_only_xml())
    os.chdir(old)
    check_no_robot(m)
    d = mujoco.MjData(m)
    d.qpos[:3] = DROP
    mujoco.mj_forward(m, d)

    main_r = mujoco.Renderer(m, VH, VW); over_r = mujoco.Renderer(m, 1080, 1920)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.elevation, cam.azimuth = 2.3, -58, 90     # from the long side, right goal on the right
    cam.lookat[:] = [C.MAT_LENGTH / 2, C.MAT_WIDTH / 2 + 0.2, 0.0]
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                           "-s", f"{VW}x{VH}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                           "-crf", "22", out], stdin=subprocess.PIPE)
    gx, gy = C.GOALS[C.ATTACK]
    pushes, goal_t, nxt = list(PUSHES), None, 0.0
    while goal_t is None or d.time < goal_t + END_AFTER_GOAL:
        if pushes and d.time >= pushes[0][0]:
            _, vx, vy = pushes.pop(0)
            if vx == "goal":
                dirn = np.array([gx - R - d.qpos[0], gy - d.qpos[1]]); vx, vy = vy * dirn / np.linalg.norm(dirn)
            d.qvel[:3] = [vx, vy, 0.0]
            w = np.array([-vy / R, vx / R, 0.0])           # rolling, not skidding (world frame)
            d.qvel[3:6] = d.xmat[m.body("ball").id].reshape(3, 3).T @ w   # free-joint spin is in the body frame
        mujoco.mj_step(m, d)
        x, y, z = d.qpos[:3]
        if goal_t is None and x + R >= gx - 0.002 and abs(y - gy) <= C.GOAL_HALF_WIDTH:
            goal_t = d.time; print(f"goal at t={goal_t:.2f}s, y={y:.3f}")
        if d.time > 25:
            raise SystemExit("no goal: retune PUSHES")
        if d.time >= nxt:
            nxt += 1.0 / FPS
            main_r.update_scene(d, cam)
            img = cv2.cvtColor(main_r.render(), cv2.COLOR_RGB2BGR)
            over_r.update_scene(d, camera="overhead")
            ins = cv2.resize(cv2.cvtColor(over_r.render(), cv2.COLOR_RGB2BGR), (IW, IH), interpolation=cv2.INTER_AREA)
            cv2.rectangle(ins, (0, 0), (IW - 1, IH - 1), (255, 255, 255), 2)
            img[12:12 + IH, VW - IW - 12:VW - 12] = ins
            cv2.putText(img, "overhead camera", (VW - IW - 6, IH + 34), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            if goal_t is not None:
                cv2.putText(img, "GOAL", (40, 90), cv2.FONT_HERSHEY_DUPLEX, 2.2, (0, 220, 255), 4)
            ff.stdin.write(img.tobytes())
    ff.stdin.close(); ff.wait()
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "docs", "media", "ball_only_field.mp4"))
