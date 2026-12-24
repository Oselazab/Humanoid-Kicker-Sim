"""Write the simulated walk step as joint angles counted from the saved standing pose.

The robot's saved zero is a standing pose with slightly bent knees; the bend is not measured, so
BEND is an assumption. Sole angles do not depend on it. Output: a move file for the Moves page.
  python tools/export_standing_step.py  ->  ../firmware/humanoid_servo_zero/pc_server/moves/step forward.json
"""
import json, os
import mujoco, numpy as np
import export_leg_moves as ex
import moves

BEND = 20.0                         # deg, assumed knee bend of the standing pose, torso upright
SCALE, DX, DH = 0.40, -14, -30      # size and shift (mm) that keep the hip within 17 deg forward
LEAD_MS = 100                       # from the standing pose to the first point, and back at the end
OUT = os.path.join(ex.ROOT, "firmware", "humanoid_servo_zero", "pc_server", "moves", "step forward.json")


def angles(x, h, sole):
    """Hip, knee, ankle in deg for a foot at x (forward), h (up) in mm; sole pitch in rad."""
    down = 2 * ex.L - h
    knee = np.arccos((x * x + down * down - 2 * ex.L ** 2) / (2 * ex.L ** 2))
    hip = np.arctan2(-x, down) - np.arctan2(np.sin(knee), 1 + np.cos(knee))
    return np.degrees(np.stack([hip, knee, sole - hip - knee], -1))


def main():
    model = mujoco.MjModel.from_xml_path(os.path.join(moves.HERE, "model", "kicker.xml"))
    f = ex.feet(ex.commands(model, dict(ex.TABLE)["walk"]))
    x0, h0 = f[0, 0, :2]
    q = angles(x0 + SCALE * (f[..., 0] - x0) + DX, h0 + SCALE * (f[..., 1] - h0) + DH, f[..., 2])
    q -= [-BEND / 2, BEND, -BEND / 2]
    row = lambda t, a: [t] + [round(float(a[leg][k]), 1) for k in range(3) for leg in range(2)] + [None] * 4
    stand, step = np.zeros((2, 3)), round(ex.DT * 1000)
    keys = [row(0, stand)] + [row(LEAD_MS + i * step, q[i]) for i in ex.thin(f)]
    keys.append(row(2 * LEAD_MS + (len(q) - 1) * step, stand))
    with open(OUT, "w", newline="\n") as fo:
        fo.write('{"name": "step forward", "kind": "joint", "keys": [\n  ' + ",\n  ".join(map(json.dumps, keys)) + "\n]}\n")
    print("wrote", os.path.relpath(OUT, ex.ROOT))


if __name__ == "__main__":
    main()
