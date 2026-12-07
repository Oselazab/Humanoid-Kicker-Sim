"""Self-collision check: do the robot's own parts hit each other?

The simulation model only lets links touch the floor and the ball, so this tool checks
link-on-link interference separately, on the real CAD geometry (the visual STLs, solid
bodies only), posed by MuJoCo forward kinematics.

  python tools/self_collision.py moves      # replay every move in the dynamic sim, log contacts
  python tools/self_collision.py sweep      # each joint across its range, alone
  python tools/self_collision.py combos     # worst-case joint combinations
  python tools/self_collision.py all        # all three (default)
  add --flip-hips to any of them for the proposed fix: hip servos mounted the other way round

Pairs:
  non-adjacent  links with no joint between them (thigh_l vs thigh_r, forearm vs thigh, ...):
                any intersection is a real hit.
  adjacent      parent and child (torso-thigh, thigh-shin, ...): the solid bodies that already
                overlap in the zero pose form the joint itself (horn in the servo, bracket round
                the shaft) and are skipped; any other body pair that overlaps is a real hit.
Depth = overlap thickness, 2 * volume / surface area (mm): exact for a thin slab, a
                lower bound for a chunky overlap.
Volume = overlap volume (mm^3); hits under 0.5 mm^3 are ignored (mesh noise). Volume = overlap volume (mm^3).
"""
import os, sys, json, itertools, numpy as np, mujoco, trimesh, manifold3d
sys.path.insert(0, os.path.dirname(__file__))
import kick, moves, show, gait
from kick import pose, JOINTS

HERE = moves.HERE
MESHES = os.path.join(HERE, "..", "src", "humanoid_kicker", "meshes", "visual")
LINKS = ["torso", "thigh_l", "thigh_r", "shin_l", "shin_r", "foot_l", "foot_r",
         "upper_arm_l", "upper_arm_r", "forearm_l", "forearm_r"]


def load_parts():
    """Each link as its watertight solid bodies (zero-volume sheets in the STL are dropped)."""
    parts = {}
    for l in LINKS:
        m = trimesh.load(os.path.join(MESHES, f"{l}.stl"))
        parts[l] = [b for b in m.split(only_watertight=False) if b.is_watertight and b.volume > 1e-9]
    return parts


def _manifold(mesh):
    return manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(mesh.vertices, np.float32),
                                               tri_verts=np.asarray(mesh.faces, np.uint32)))


def flip_hip_servos(parts):
    """What-if: mount both hip servos the other way round (case body pointing backward), by
    mirroring the torso's hip-servo and servo-mount bodies front-to-back about the hip axis."""
    out = []
    for p in parts["torso"]:
        lo, hi = p.bounds
        if hi[2] <= 0.0205 and abs(lo[0] + hi[0]) > 0.010:     # below the pelvis plate, front-heavy
            p = p.copy(); p.apply_transform(np.diag([-1.0, 1, 1, 1]))
        out.append(p)
    return {**parts, "torso": out}


class Checker:
    def __init__(self, model=None, flip_hips=False):
        self.m = model or mujoco.MjModel.from_xml_path(os.path.join(HERE, "model", "kicker.xml"))
        self.d = mujoco.MjData(self.m)
        self.parts = load_parts()
        if flip_hips:
            self.parts = flip_hip_servos(self.parts)
        self.man = {l: [_manifold(p) for p in ps] for l, ps in self.parts.items()}
        self.bid = {l: self.m.body(l).id for l in LINKS}
        par = {l: self.m.body(self.m.body_parentid[self.bid[l]]).name for l in LINKS}
        self.adjacent = {frozenset((l, par[l])) for l in LINKS if par[l] in LINKS}
        self.pairs = list(itertools.combinations(LINKS, 2))
        self.cm = trimesh.collision.CollisionManager()
        for l in LINKS:
            self.cm.add_object(l, trimesh.util.concatenate(self.parts[l]))
        self.qadr = {j: self.m.jnt_qposadr[self.m.joint(j).id] for j in JOINTS}
        # Bodies of adjacent links that already overlap in the zero pose are the joint itself
        # (horn in its servo, bracket round the shaft): they turn about the joint axis, so skip them.
        self.skip = set()
        self.set_pose(pose())
        for a, b in self.pairs:
            if frozenset((a, b)) in self.adjacent:
                for i, j, v in self._overlaps(a, b, skip=False):
                    self.skip.add((a, i, b, j))

    # --- posing -----------------------------------------------------------------
    def tf(self, l):
        T = np.eye(4); i = self.bid[l]
        T[:3, :3] = self.d.xmat[i].reshape(3, 3); T[:3, 3] = self.d.xpos[i]
        return T

    def set_qpos(self, qpos):
        self.d.qpos[:] = qpos; mujoco.mj_kinematics(self.m, self.d)
        for l in LINKS:
            self.cm.set_transform(l, self.tf(l))

    def set_pose(self, q):
        qpos = self.m.qpos0.copy()
        for j, v in q.items():
            qpos[self.qadr[j]] = v
        self.set_qpos(qpos)

    # --- measuring --------------------------------------------------------------
    def _posed(self, l):
        T = self.tf(l); R, p = T[:3, :3], T[:3, 3]
        M = [[*R[0], p[0]], [*R[1], p[1]], [*R[2], p[2]]]
        return [m.transform(M) for m in self.man[l]]

    def _overlaps(self, a, b, skip=True):
        A, B = self._posed(a), self._posed(b)
        out = []
        for i, x in enumerate(A):
            for j, y in enumerate(B):
                if skip and (a, i, b, j) in self.skip:
                    continue
                I = x ^ y
                v = I.volume()
                if v > 1e-12:
                    out.append((i, j, I))
        return out

    def overlap(self, a, b):
        """(depth mm, volume mm^3) of the interference between links a and b in the current pose.
        Depth is the overlap's thickness, 2 * volume / surface area (exact for a thin slab),
        taken over the worst overlapping pair of bodies."""
        dep = vol = 0.0
        for _, _, I in self._overlaps(a, b):
            v, s = I.volume(), I.surface_area()
            dep = max(dep, float(2 * v / s * 1e3) if s > 0 else 0.0); vol += v * 1e9
        return dep, vol

    def hits(self, min_vol=0.5):
        """Pairs that interfere in the current pose: {(a, b): (depth, volume, adjacent)}."""
        _, names = self.cm.in_collision_internal(return_names=True)
        out = {}
        for a, b in names:
            a, b = sorted((a, b), key=LINKS.index)
            dep, vol = self.overlap(a, b)
            if vol > min_vol:
                out[(a, b)] = (dep, vol, frozenset((a, b)) in self.adjacent)
        return out

    def clearance(self, a, b):
        """Smallest gap (mm) between a and b, 0 if touching."""
        ca = trimesh.collision.CollisionManager()
        ca.add_object(a, trimesh.util.concatenate(self.parts[a]), self.tf(a))
        return ca.min_distance_single(trimesh.util.concatenate(self.parts[b]), self.tf(b)) * 1e3


# --- replay of the moves --------------------------------------------------------------
def recorded(keys, model, ball=(9, 9), hz=100, from_ready=False):
    """Run keyframes in the dynamic sim, return [(t, qpos)] at `hz` (t from the move's start)."""
    r = moves.SimRobot(); r.place_ball(ball)
    if from_ready:                          # primitives are chained from READY on the robot
        r.send("READY")
    out, nxt = [], 0.0
    t0 = r.d.time; keys = [(t0 + t, q) for t, q in keys]
    pl = kick.Player(r.m, keys); pl.cmd = r.cmd
    nxt = t0
    while r.d.time < pl.end:
        pl.step(r.d); mujoco.mj_step(r.m, r.d)
        if r.d.time >= nxt:
            out.append((r.d.time - t0, r.d.qpos.copy())); nxt += 1.0 / hz
    return out, r.fallen()


def move_list():
    """(name, keyframes, start from READY?)"""
    ms = [("READY", moves.m_ready(), False)]
    for cmd, arg in [("WALK", 6), ("STEP", 0), ("TURN_L", 2), ("TURN_R", 2), ("NUDGE_L", 1), ("NUDGE_R", 1),
                     ("KICK", 0), ("CELEBRATE", 0)]:
        ms.append((f"{cmd} {arg}" if arg else cmd, moves.keys_for(cmd, arg), True))
    cwd = os.getcwd(); os.chdir(HERE)
    try:
        ms.append(("show.py (walk.json x10, kick_after_walk, celebrate)", show.show_keys()[0], False))
        gk, end = gait.gait_keys(json.load(open("walk.json")), 6, start=pose())
        ms.append(("walk.json x6", gk + [(end + 0.8, gk[-1][1])], False))
        ms.append(("kick_right.json", kick.default_kick(json.load(open("kick_right.json"))), False))
    finally:
        os.chdir(cwd)
    return ms


def _move_worker(args):
    name, keys, ready, hz, flip = args
    c = Checker(flip_hips=flip)
    traj, fell = recorded(keys, c.m, hz=hz, from_ready=ready)
    worst, first, last = {}, {}, {}
    for t, q in traj:
        c.set_qpos(q)
        for p, (dep, vol, adj) in c.hits().items():
            first.setdefault(p, t); last[p] = t
            if dep > worst.get(p, (0,))[0]:
                worst[p] = (dep, vol, adj, t)
    return name, fell, traj[-1][0], {p: (*w, first[p], last[p]) for p, w in worst.items()}


def check_moves(c, hz=50, flip=False):
    print(f"== moves (dynamic replay, checked at {hz} Hz) ==")
    import multiprocessing as mp
    with mp.Pool() as pool:
        res = pool.map(_move_worker, [(n, k, r, hz, flip) for n, k, r in move_list()])
    for name, fell, dur, worst in res:
        status = "FELL" if fell else "stays up"
        print(f"  {name}  ({dur:.1f} s, {status})")
        if not worst:
            print("      clear")
        for p, (dep, vol, adj, t, t0, t1) in sorted(worst.items(), key=lambda x: -x[1][0]):
            print(f"      {p[0]}-{p[1]}: {dep:.1f} mm, {vol:.0f} mm^3 at t={t:.2f}s (hits between {t0:.2f} and {t1:.2f} s)")
    return res


def _intervals(angles, step):
    out = []
    for a in angles:
        if out and a - out[-1][1] <= step * 1.5:
            out[-1][1] = a
        else:
            out.append([a, a])
    return ", ".join(f"{lo:.0f}..{hi:.0f}" if hi > lo else f"{lo:.0f}" for lo, hi in out)


def check_sweep(c, step=1.0):
    """Each joint alone, 1 deg steps. Prints the angle ranges where it hits and the worst overlap."""
    print("== single-joint sweep (others at zero) ==")
    for j in JOINTS:
        lo, hi = np.degrees(c.m.jnt_range[c.m.joint(j).id])
        bad = []
        for v in np.arange(lo, hi + 1e-6, step):
            c.set_pose({**pose(), j: np.radians(v)})
            h = c.hits()
            if h:
                bad.append((v, h))
        if not bad:
            print(f"  {j:18s} [{lo:.0f}, {hi:.0f}] deg: clear")
            continue
        pairs = sorted({f"{a}-{b}" for _, h in bad for a, b in h})
        wv, wa = max((max(x[1] for x in h.values()), v) for v, h in bad)
        wd = max(d for _, h in bad for d, _, _ in h.values())
        print(f"  {j:18s} [{lo:.0f}, {hi:.0f}] deg: hits at {_intervals([v for v, _ in bad], step)} deg "
              f"({', '.join(pairs)}); worst {wv:.0f} mm^3 at {wa:.0f} deg, up to {wd:.1f} mm thick")


def combos():
    """Worst-case combinations on the right side (the left side is a mirror)."""
    H, K, A = (-1.5708, 1.0472), (0.0, 1.5708), (-0.7854, 0.7854)
    S, E = (-1.5708, 1.5708), (-1.5708, 0.1745)
    out = []
    for h in np.radians(np.arange(-90, 61, 10)):           # hip x knee x ankle, leg alone
        for k in np.radians(np.arange(0, 91, 10)):
            for a in (A[0], 0.0, A[1]):
                out.append((f"R leg hip {np.degrees(h):.0f} knee {np.degrees(k):.0f} ankle {np.degrees(a):.0f}",
                            {**pose(), "hip_pitch_r": h, "knee_pitch_r": k, "ankle_pitch_r": a}))
    for s in np.radians(np.arange(-90, 91, 15)):            # arm alone
        for e in np.radians(np.arange(-90, 11, 10)):
            out.append((f"R arm shoulder {np.degrees(s):.0f} elbow {np.degrees(e):.0f}",
                        {**pose(), "shoulder_pitch_r": s, "elbow_pitch_r": e}))
    for s in np.radians(np.arange(-90, 91, 15)):            # arm vs leg (arm down/back against thigh)
        for e in (E[0], 0.0, E[1]):
            for h in np.radians(np.arange(-90, 61, 15)):
                for k in (0.0, 0.785, 1.5708):
                    out.append((f"R arm {np.degrees(s):.0f}/{np.degrees(e):.0f} + R leg hip {np.degrees(h):.0f} knee {np.degrees(k):.0f}",
                                {**pose(), "shoulder_pitch_r": s, "elbow_pitch_r": e, "hip_pitch_r": h, "knee_pitch_r": k,
                                 "ankle_pitch_r": 0.0}))
    for hr in np.radians(np.arange(-90, 61, 15)):           # leg vs leg (scissor)
        for hl in np.radians(np.arange(-90, 61, 15)):
            for k in (0.0, 1.5708):
                out.append((f"hips R {np.degrees(hr):.0f} L {np.degrees(hl):.0f} knees {np.degrees(k):.0f}",
                            {**pose(), "hip_pitch_r": hr, "hip_pitch_l": hl, "knee_pitch_r": k, "knee_pitch_l": k}))
    return out


def check_combos(c):
    print("== worst-case combinations ==")
    by_pair = {}
    cs = combos()
    for name, q in cs:
        c.set_pose(q)
        for p, (dep, vol, adj) in c.hits().items():
            by_pair.setdefault(p, []).append((dep, vol, name))
    print(f"  {len(cs)} poses checked")
    if not by_pair:
        print("  all clear")
    for p, lst in by_pair.items():
        lst.sort(reverse=True)
        print(f"  {p[0]}-{p[1]}: {len(lst)} poses hit, worst {lst[0][0]:.1f} mm / {lst[0][1]:.0f} mm^3 at {lst[0][2]}")
        for dep, vol, name in lst[1:6]:
            print(f"      {dep:.1f} mm  {name}")
    return by_pair


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    flip = "--flip-hips" in sys.argv
    what = args[0] if args else "all"
    c = Checker(flip_hips=flip)
    if flip:
        print("WHAT-IF: hip servos mounted the other way round (case pointing backward)")
    print(f"skipping {len(c.skip)} body pairs that form the joints (overlap in the zero pose)")
    if what in ("sweep", "all"): check_sweep(c)
    if what in ("combos", "all"): check_combos(c)
    if what in ("moves", "all"): check_moves(c, flip=flip)
