"""Export the simulated moves as foot paths for the leg test on the real robot.

Runs each tuned move through the same Player that MuJoCo uses (keyframes, joint limits and
servo speed), turns the leg angles into foot positions with forward kinematics, and writes them
to a C header. The ESP32 turns them back into joint angles with inverse kinematics.

As built, the hip may only swing about 17 deg forward and every move needs more. For that case
the header also holds a shift (and if needed a scale) that brings the same foot path inside the
real joint limits.
  python tools/export_leg_moves.py  ->  ../firmware/humanoid_servo_zero/sim_moves.h
"""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco, numpy as np
import kick, moves
from kick import JOINTS, pose

ROOT = os.path.dirname(moves.HERE)
OUT = os.path.join(ROOT, "firmware", "humanoid_servo_zero", "sim_moves.h")
L = 85.0                                    # mm, thigh and shin
HIP_FWD, HIP_BACK, KNEE_MAX = 17.0, 20.0, 90.0   # deg; same limits as leg_ik.h
MARGIN = 0.3                                # deg
DT = 0.01
LEG = [[JOINTS.index(f"{k}_pitch_{s}") for k in ("hip", "knee", "ankle")] for s in "lr"]


def fixed_kick():
    """Kick with the torso on a stand, inside the as-built hip range (HANDOFF.md 3.2)."""
    back, fwd = pose((0, 0), (0.245, 0.596)), pose((0, 0), (-0.171, 0.245), ra=-0.221)
    return [(0, pose()), (1.0, back), (1.5, back), (1.555, fwd), (1.655, fwd), (2.6, pose())]


TABLE = [("ready", moves.m_ready()[:2]), ("walk", moves.keys_for("WALK", 2)), ("step", moves.keys_for("STEP")),
         ("turn_l", moves.keys_for("TURN_L", 1)), ("turn_r", moves.keys_for("TURN_R", 1)),
         ("kick", moves.keys_for("KICK")), ("fixkick", fixed_kick())]


def commands(model, keys):
    """Joint commands (rad) the simulation sends to the servos, every DT seconds."""
    d = mujoco.MjData(model)
    pl = kick.Player(model, [(t - keys[0][0], q) for t, q in keys])
    pl.cmd = np.array([keys[0][1][j] for j in JOINTS], float)
    out, nxt, dt = [], 0.0, model.opt.timestep
    while d.time < pl.end + 0.5:
        pl.step(d)
        if d.time >= nxt - 1e-9:
            out.append(np.array(pl.cmd, float)); nxt += DT
        d.time += dt
    out = np.array(out)
    lim = np.array([model.jnt_range[model.joint(j).id] for j in JOINTS])
    out = np.clip(out, lim[:, 0], lim[:, 1])
    last = np.nonzero(np.abs(out - out[-1]).max(1) > 1e-3)[0].max() + 1     # drop the final standstill
    return out[:last + 1]


def feet(q):
    """[time, leg, (x, h, sole pitch)] in mm and rad."""
    f = np.zeros((len(q), 2, 3))
    for s in range(2):
        h, k, a = (q[:, i] for i in LEG[s])
        f[:, s] = np.stack([-L * np.sin(h) - L * np.sin(h + k), 2 * L - L * np.cos(h) - L * np.cos(h + k), h + k + a], 1)
    return f


def fits(x, h):
    """Do all foot positions stay inside the as-built joint limits?"""
    down = 2 * L - h
    c = (x * x + down * down - 2 * L * L) / (2 * L * L)
    if (c > 1).any() or (c < -1).any():
        return False
    knee = np.arccos(c)
    hip = np.degrees(np.arctan2(-x, down) - np.arctan2(np.sin(knee), 1 + np.cos(knee)))
    return hip.min() >= -HIP_FWD + MARGIN and hip.max() <= HIP_BACK - MARGIN and np.degrees(knee).max() <= KNEE_MAX - MARGIN


def fit(f):
    """Largest scale, then smallest shift (dx back, dh down, mm) that fits. About the first point."""
    x, h = f[:, :, 0].ravel(), f[:, :, 1].ravel()
    x0, h0 = f[0, 0, 0], f[0, 0, 1]
    for scale in np.arange(1.0, 0.29, -0.05):
        X, H = x0 + scale * (x - x0), h0 + scale * (h - h0)
        ok = [(math.hypot(dx, dh), dx, dh) for dx in range(-90, 31) for dh in range(-40, 11) if fits(X + dx, H + dh)]
        if ok:
            _, dx, dh = min(ok)
            return scale, dx, dh
    raise RuntimeError("no fit")


def thin(f, tol=(0.3, 0.3, 0.006)):
    """Indices to keep so that straight lines between them stay within tol of the path."""
    v, keep, stack = f.reshape(len(f), -1), {0, len(f) - 1}, [(0, len(f) - 1)]
    tol = np.tile(tol, 2)
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        w = (np.arange(a, b + 1) - a)[:, None] / (b - a)
        e = (np.abs(v[a:b + 1] - (v[a] * (1 - w) + v[b] * w)) / tol).max(1)
        i = int(e.argmax())
        if e[i] > 1:
            keep.add(a + i); stack += [(a, a + i), (a + i, b)]
    return sorted(keep)


def main():
    model = mujoco.MjModel.from_xml_path(os.path.join(moves.HERE, "model", "kicker.xml"))
    rows, names = [], []
    for name, keys in TABLE:
        q = commands(model, keys)
        f = feet(q)
        hip = math.degrees(-q[:, LEG[0][:1] + LEG[1][:1]].min())
        scale, dx, dh = (1.0, 0, 0) if hip <= HIP_FWD or name == "ready" else fit(f)
        if name == "ready":                 # filled in below: same shift as the walk
            ready = len(names)
        idx = thin(f)
        rows.append(f"static const SimKey SK_{name.upper()}[] = {{")
        rows += ["  {%d, {{%s}, {%s}}}," % (round(i * DT * 1000), *(", ".join(str(round(v)) for v in (f[i, s, 0] * 10, f[i, s, 1] * 10, f[i, s, 2] * 1000)) for s in range(2))) for i in idx]
        rows.append("};")
        names.append([name, len(idx), hip, scale, dx, dh])
        print(f"{name:8s} {len(q) * DT:.2f} s  {len(idx):3d} points  hip forward {hip:.0f} deg  as built: scale {scale:.2f}, shift {dx}, {dh} mm")
    walk = next(n for n in names if n[0] == "walk")
    x, h, _ = feet(commands(model, TABLE[ready][1]))[-1, 0]
    if not fits(np.array([x + walk[4]]), np.array([h + walk[5]])):
        raise RuntimeError("READY does not fit with the walk's shift")
    names[ready][4:6] = walk[4:6]
    head = ["// Generated by mujoco/tools/export_leg_moves.py from the tuned simulation moves. Do not edit by hand.",
            "#pragma once", "#include <stdint.h>", "",
            "// Foot of the left and right leg: forward and up in 0.1 mm from the straight leg, sole pitch in mrad.",
            "struct SimKey { uint16_t t_ms; int16_t foot[2][3]; };",
            "// hipDeg: hip swing the move needs. scale, dx, dh (mm): fit for the as-built hip.",
            "struct SimMove { const char* name; const SimKey* keys; uint16_t n; float hipDeg, scale, dx, dh; };", ""]
    tail = ["", "static const SimMove SIM_MOVES[] = {"]
    tail += [f'  {{"{n}", SK_{n.upper()}, {c}, {hip:.1f}f, {s:.2f}f, {dx}, {dh}}},' for n, c, hip, s, dx, dh in names]
    tail += ["};", f"static const int N_SIM_MOVES = {len(names)};", ""]
    with open(OUT, "w", newline="\n") as fo:
        fo.write("\n".join(head + rows + tail))
    print("wrote", os.path.relpath(OUT, ROOT))


if __name__ == "__main__":
    main()
