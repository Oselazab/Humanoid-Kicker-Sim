"""Pack the CAD meshes, the field and the recorded runs into plain .js files, so that
demo/index.html opens by double-click, without a server and without internet.

  python demo/tools/build_assets.py RECORD_DIR MATCH_SEED     # RECORD_DIR as written by record.py

Needs numpy, trimesh, networkx and pillow.
"""
import base64, glob, io, json, os, sys
import numpy as np, trimesh
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "demo", "data")
VIS = os.path.join(ROOT, "src", "humanoid_kicker", "meshes", "visual")
VISION = os.path.join(ROOT, "mujoco", "model", "vision")
LINKS = ["torso", "thigh_l", "thigh_r", "shin_l", "shin_r", "foot_l", "foot_r",
         "upper_arm_l", "upper_arm_r", "forearm_l", "forearm_r"]
STEP = 2e-5   # m per count, +-0.65 m in 16 bits


def kind(part):
    """The STL has no materials: tell servos and horns from sheet metal by their size (mm)."""
    e = sorted((part.extents * 1000).round(1))
    if abs(e[0] - 19.7) < .4 and abs(e[1] - 42.9) < .4: return "servo"
    if e[0] < 6 and abs(e[1] - 20) < 1.5 and abs(e[2] - 20) < 1.5: return "horn"
    return "metal"


def pack(parts):
    m = trimesh.util.concatenate(parts); m.merge_vertices()
    v = np.round(m.vertices / STEP).astype("<i2"); f = m.faces.astype("<u2")
    assert len(v) < 65536
    return dict(v=base64.b64encode(v.tobytes()).decode(), f=base64.b64encode(f.tobytes()).decode())


def image(path, width=None, fmt="PNG", box=None, **kw):
    im = Image.open(path)
    if box: im = im.crop(box)
    if width and im.width > width: im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
    if fmt == "JPEG": im = im.convert("RGB")
    b = io.BytesIO(); im.save(b, fmt, **kw)
    return f"data:image/{fmt.lower()};base64," + base64.b64encode(b.getvalue()).decode()


def write(name, var, data):
    path = os.path.join(OUT, name)
    with open(path, "w") as f: f.write(f"window.{var}=" + json.dumps(data, separators=(",", ":")) + ";\n")
    print(f"{name}: {os.path.getsize(path) / 1024:.0f} KB")


def robot():
    links = {}
    for n in LINKS:
        path = os.path.join(VISION, "torso_nobracket.stl") if n == "torso" else os.path.join(VIS, n + ".stl")
        groups = {}
        for p in trimesh.load(path).split(only_watertight=False):
            if len(p.faces) > 3: groups.setdefault(kind(p), []).append(p)
        links[n] = {k: pack(v) for k, v in groups.items()}
    img = {k: image(os.path.join(VISION, k + ".png")) for k in ("m0", "m1", "m2", "m3", "m10")}
    img["mat"] = image(os.path.join(VISION, "mat.png"), 2048)
    write("robot.js", "ROBOT", dict(step=STEP, links=links, images=img))


def runs(rec, seed):
    load = lambda n: json.load(open(os.path.join(rec, n)))
    m = load(f"match_{seed}.json")
    write("runs.js", "RUNS", dict(kick=load("kick.json"), show=load("show.json"), match=m, robust=load("robust.json")))
    res, eb, er, ea = [], [], [], []
    for p in sorted(glob.glob(os.path.join(rec, "stat_*.json"))):
        s = json.load(open(p))
        for k in s["look"]:
            if k["ball"]: eb.append(np.hypot(*np.subtract(k["ball"], k["ball_true"])) * 1000)
            if k["robot"]:
                a, b = k["robot"], k["robot_true"]
                er.append(np.hypot(a[0] - b[0], a[1] - b[1]) * 1000)
                ea.append(abs(np.degrees((a[2] - b[2] + np.pi) % (2 * np.pi) - np.pi)))
        res.append({k: s[k] for k in ("seed", "result", "moves", "seconds", "n", "path")})
    looks = sum(len(json.load(open(p))["look"]) for p in glob.glob(os.path.join(rec, "stat_*.json")))
    q = lambda a: dict(median=round(float(np.median(a)), 2), p95=round(float(np.percentile(a, 95)), 2), n=len(a))
    err = dict(looks=looks, ball_mm=q(eb), robot_mm=q(er), heading_deg=q(ea))
    write("matches.js", "MATCHES", dict(matches=res, error=err))
    goals = [r for r in res if r["result"] == "goal"]
    print("goals", len(goals), "/", len(res), "| moves per goal", np.mean([r["moves"] for r in goals]).round(1), "|", err)
    print("other results:", sorted(r["result"] for r in res if r["result"] != "goal"))


if __name__ == "__main__":
    if len(sys.argv) != 3: sys.exit(__doc__)
    os.makedirs(OUT, exist_ok=True)
    robot(); runs(sys.argv[1], int(sys.argv[2]))
