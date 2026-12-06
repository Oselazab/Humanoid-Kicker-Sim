"""Build the MuJoCo test scene for the field camera: the robot model plus the printed
printed soccer mat, 20 cm walls, the four corner markers, a marker on the robot's chest,
and the overhead camera exactly where the real one goes.

  python sim/build_scene.py [mat.pdf]      -> ../mujoco/model/vision_scene.xml
"""
import os, sys, subprocess, numpy as np, cv2, trimesh
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from field_vision import config as C
from field_vision.make_markers import marker_png

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MODEL = os.path.join(ROOT, "mujoco", "model")
OUT = os.path.join(MODEL, "vision")
MESHES = os.path.join(ROOT, "src", "humanoid_kicker", "meshes")
CLEAN_MAT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "field_mat.png")   # plain mat texture
CHEST_TOP = 0.191   # torso-frame z of the chest top plate
CHEST_MARKER_XY = (0.019, 0.0)   # m, torso frame

def quad_obj(path, sx, sy):
    """Flat quad in the xy plane, facing +z, UV 0..1 with image top at +y."""
    with open(path, "w") as f:
        f.write(f"v {-sx/2} {-sy/2} 0\nv {sx/2} {-sy/2} 0\nv {sx/2} {sy/2} 0\nv {-sx/2} {sy/2} 0\n")
        f.write("vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\n")
        f.write("f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n")

def clean_mat(img):
    """Paint the side strips (between mat edge and goal lines) plain green: removes the printed logos."""
    m = img.copy(); H, W = m.shape[:2]
    green = np.median(m[H // 4, W // 4 - 50:W // 4 + 50].reshape(-1, 3), axis=0).astype(np.uint8)
    row = m[H // 5]
    white = np.nonzero(np.all(row > 200, axis=1))[0]
    gl, gr = white[0], white[-1]                       # left / right goal lines
    isg = np.all(np.abs(row.astype(int) - green.astype(int)) < 25, axis=1)
    edge_l, edge_r = np.nonzero(isg)[0][[0, -1]]       # outer edges of the green
    col = m[:, (edge_l + gl) // 2]
    gy = np.nonzero(np.all(np.abs(col.astype(int) - green.astype(int)) < 60, axis=1) | np.any(col > 60, axis=1))[0]
    y0, y1 = gy[0], gy[-1]
    for a, b in ((edge_l, gl - 2), (gr + 3, edge_r + 1)):
        strip = m[y0 + 5:y0 + 60, a + 5:b - 5].reshape(-1, 3)      # plain green above the logo
        m[y0:y1 + 1, a:b] = np.median(strip, axis=0).astype(np.uint8)
    return m

def main(pdf=None):
    os.makedirs(OUT, exist_ok=True)
    # mat texture: 2 px/mm is plenty for a 1280x720 render
    png = os.path.join(OUT, "mat")
    if pdf:   # re-render from the mat's PDF; the side-strip logos are painted out
        subprocess.run(["pdftoppm", "-r", "25", "-png", "-singlefile", pdf, png], check=True)
        cv2.imwrite(CLEAN_MAT, clean_mat(cv2.imread(png + ".png")))
    cv2.imwrite(png + ".png", cv2.imread(CLEAN_MAT))
    quad_obj(os.path.join(OUT, "mat.obj"), C.MAT_LENGTH, C.MAT_WIDTH)
    tex = []
    for mid in list(C.CORNER_MARKERS) + [C.ROBOT_MARKER_ID]:
        size = C.CORNER_MARKER_SIZE if mid in C.CORNER_MARKERS else C.ROBOT_MARKER_SIZE
        img = marker_png(mid, size, dpi=150, border_m=0.01)
        h = img.shape[1]; img = img[:h, :h]          # square: drop the label strip
        cv2.imwrite(os.path.join(OUT, f"m{mid}.png"), img)
        quad_obj(os.path.join(OUT, f"m{mid}.obj"), size + 0.02, (size + 0.02) * 1.002)  # not exactly square: MuJoCo realigns symmetric meshes arbitrarily
        tex.append(mid)
    # torso without the old camera bracket (it is removed on the real robot)
    t = trimesh.load(os.path.join(MESHES, "visual", "torso.stl"))
    t = t.slice_plane([0, 0, CHEST_TOP + 0.0005], [0, 0, -1])
    t.export(os.path.join(OUT, "torso_nobracket.stl"))

    xml = open(os.path.join(MODEL, "kicker.xml")).read()
    # keep paths relative so the scene works wherever the repo is copied:
    # meshes resolve from meshdir, textures from the model folder
    MREL = os.path.relpath(OUT, MESHES).replace(os.sep, "/")
    xml = xml.replace('<mesh name="torso_vis" file="visual/torso.stl"/>', f'<mesh name="torso_vis" file="{MREL}/torso_nobracket.stl"/>')
    assets = [f'    <texture name="mat" type="2d" file="vision/mat.png"/>',
              '    <material name="mat" texture="mat" specular="0.05"/>',
              f'    <mesh name="mat" file="{MREL}/mat.obj" inertia="shell"/>']
    for mid in tex:
        assets += [f'    <texture name="m{mid}" type="2d" file="vision/m{mid}.png"/>',
                   f'    <material name="m{mid}" texture="m{mid}" specular="0"/>',
                   f'    <mesh name="m{mid}" file="{MREL}/m{mid}.obj" inertia="shell"/>']
    xml = xml.replace("  </asset>", "\n".join(assets) + "\n  </asset>")
    L, W, H = C.MAT_LENGTH, C.MAT_WIDTH, C.WALL_HEIGHT
    cx, cy, cz = C.CAMERA_POS
    vfov = 2 * np.degrees(np.arctan(np.tan(np.radians(C.CAMERA_HFOV / 2)) * 9 / 16))   # 16:9
    world = [f'    <geom name="mat" type="mesh" mesh="mat" material="mat" pos="{L/2} {W/2} 0.0005" contype="0" conaffinity="0"/>']
    for name, pos, size in (("wall_s", (L/2, -0.01, H/2), (L/2 + 0.02, 0.01, H/2)), ("wall_n", (L/2, W + 0.01, H/2), (L/2 + 0.02, 0.01, H/2)),
                            ("wall_w", (-0.01, W/2, H/2), (0.01, W/2, H/2)), ("wall_e", (L + 0.01, W/2, H/2), (0.01, W/2, H/2))):
        world.append(f'    <geom name="{name}" type="box" pos="{pos[0]} {pos[1]} {pos[2]}" size="{size[0]} {size[1]} {size[2]}" '
                     'rgba="0.95 0.95 0.95 1" contype="1" conaffinity="3"/>')
    for mid, (x, y) in C.CORNER_MARKERS.items():
        world.append(f'    <geom name="marker{mid}" type="mesh" mesh="m{mid}" material="m{mid}" pos="{x} {y} 0.001" contype="0" conaffinity="0"/>')
    world.append(f'    <camera name="overhead" pos="{cx} {cy} {cz}" xyaxes="1 0 0 0 1 0" fovy="{vfov:.3f}"/>')
    xml = xml.replace('    <body name="ball"', "\n".join(world) + '\n    <body name="ball"')
    ox, oy = CHEST_MARKER_XY        # where the marker is glued (CAD chest top centre), not the tracking offset
    xml = xml.replace('<freejoint name="root"/>', f'<freejoint name="root"/>\n      <geom name="chest_marker" type="mesh" mesh="m{C.ROBOT_MARKER_ID}" '
                      f'material="m{C.ROBOT_MARKER_ID}" pos="{ox} {oy} {CHEST_TOP + 0.001}" euler="0 0 -1.5707963" contype="0" conaffinity="0" group="1"/>', 1)
    xml = xml.replace('<geom name="floor" type="plane" size="3 3 0.05" material="grass"', '<geom name="floor" type="plane" size="4 4 0.05" rgba="0.3 0.3 0.3 1"')
    xml = xml.replace('<global offwidth="1280" offheight="720"/>', '<global offwidth="1920" offheight="1080"/>')
    out = os.path.join(MODEL, "vision_scene.xml")
    open(out, "w").write(xml)
    print("wrote", out)

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
