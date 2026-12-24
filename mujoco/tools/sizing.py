"""Servo and supply sizing: joint torque, joint speed and an estimated servo current in the simulated moves.

  python tools/sizing.py              # print the table
  python tools/sizing.py out.json     # also save the numbers

The current is an estimate, not a measurement: a DC motor draws current in proportion to its torque, and an
MG996R draws about 2.5 A at stall. Bank A feeds the left side of the body, bank B the right side.

The model allows full stall torque at any speed. A real motor loses torque as it speeds up, down to zero at
no-load speed. The last lines repeat the kick and the walk with that straight-line limit on every servo.
"""
import json
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import gait
import kick
import parallel
import robustness
import show

STALL_NM, STALL_A, SPEED = 1.079, 2.5, kick.SERVO_SPEED
JOINT = ["hip", "knee", "ankle", "shoulder", "elbow"]


def measure(keys: list, start: float = 0.0, end: float | None = None, still: bool = False) -> dict:
    """Play keyframes and return peak and RMS values per joint pair (left and right together)."""
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    if still:
        m.body_pos[m.body("ball").id][0] = 5.0
    d = mujoco.MjData(m)
    pl = kick.Player(m, keys)
    dof = [m.joint(j).dofadr[0] for j in kick.JOINTS]
    tau, vel = [], []
    while d.time < (end or pl.end):
        pl.step(d)
        mujoco.mj_step(m, d)
        if d.time >= start:
            tau.append(np.abs(d.actuator_force[pl.ids]))
            vel.append(np.abs(d.qvel[dof]))
    tau, vel = np.array(tau), np.array(vel)
    n = max(1, round(0.02 / m.opt.timestep))        # 20 ms mean, the electrical load rather than single contact spikes
    smooth = np.apply_along_axis(lambda x: np.convolve(x, np.ones(n) / n, "valid"), 0, tau)
    amp = smooth / STALL_NM * STALL_A
    left, right = amp[:, 0::2].sum(1), amp[:, 1::2].sum(1)
    pair = lambda a: {j: round(float(a[2 * i:2 * i + 2].max()), 3) for i, j in enumerate(JOINT)}
    return dict(peak_nm=pair(smooth.max(0)), rms_nm=pair(np.sqrt((tau ** 2).mean(0))), peak_rad_s=pair(vel.max(0)),
                bank_a_peak_a=round(float(left.max()), 2), bank_b_peak_a=round(float(right.max()), 2),
                total_peak_a=round(float((left + right).max()), 2), total_mean_a=round(float((left + right).mean()), 2))


def limit_torque(m: mujoco.MjModel, d: mujoco.MjData, ids: list, dof: list, stall: np.ndarray) -> None:
    """Set the torque limits for the present joint speeds."""
    w = d.qvel[dof] / SPEED
    m.actuator_forcerange[ids, 0] = -stall * np.clip(1 + w, 0, 1)
    m.actuator_forcerange[ids, 1] = stall * np.clip(1 - w, 0, 1)


def torque_speed_walk(keys: list, end: float) -> tuple[float, float]:
    """Walk with torque falling linearly with speed: distance and largest body tilt."""
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    gait.far_ball(m)
    d = mujoco.MjData(m)
    pl = kick.Player(m, keys)
    dof = [m.joint(j).dofadr[0] for j in kick.JOINTS]
    stall, torso, tilt = m.actuator_forcerange[pl.ids, 1].copy(), m.body("torso").id, 0.0
    while d.time < end:
        pl.step(d)
        limit_torque(m, d, pl.ids, dof, stall)
        mujoco.mj_step(m, d)
        tilt = max(tilt, float(np.degrees(np.arccos(np.clip(d.xmat[torso][8], -1, 1)))))
    return float(d.xpos[torso][0]), tilt


def torque_speed_kick(seed: int | None = None) -> tuple[bool, float, float]:
    """Kick with torque falling linearly with speed. seed picks one of the variations of robustness.py."""
    m = mujoco.MjModel.from_xml_path("model/kicker.xml")
    if seed is not None:
        robustness.apply(m, robustness.variant(seed))
    d = mujoco.MjData(m)
    pl = kick.Player(m, kick.default_kick(json.load(open("kick_right.json"))))
    stall = m.actuator_forcerange[pl.ids, 1].copy()
    dof = [m.joint(j).dofadr[0] for j in kick.JOINTS]
    ball, torso, speed = m.body("ball").id, m.body("torso").id, 0.0
    start = d.qpos[m.jnt_qposadr[m.joint("ball").id]:][:2].copy()
    while d.time < pl.end:
        pl.step(d)
        limit_torque(m, d, pl.ids, dof, stall)
        mujoco.mj_step(m, d)
        speed = max(speed, float(np.linalg.norm(d.qvel[-6:-3])))
    R = d.xmat[torso].reshape(3, 3)
    ok = R[2, 2] > np.cos(np.radians(15)) and abs(np.degrees(np.arctan2(R[1, 0], R[0, 0]))) < 20
    return bool(ok), speed, float(np.linalg.norm(d.xpos[ball][:2] - start))


def main() -> None:
    jobs = parallel.take_jobs()
    kp = kick.default_kick(json.load(open("kick_right.json")))
    ready = kp[1][1]
    walk, t_ball = show.show_keys()
    cases = {
        "stand in READY": measure([(0.0, kick.pose()), (1.0, ready), (4.0, ready)], start=2.5, still=True),
        "kick": measure(kp, start=1.3),
        "walk, 10 steps": measure(walk, start=1.0, end=t_ball, still=True),
    }
    out = dict(stall_nm=STALL_NM, no_load_rad_s=SPEED, stall_a=STALL_A, cases=cases)
    for name, c in cases.items():
        print(f"\n{name}\n{'joint':10}{'peak N·m':>10}{'of stall':>10}{'RMS N·m':>10}{'peak rad/s':>12}{'of no-load':>12}")
        for j in JOINT:
            p, r, v = c["peak_nm"][j], c["rms_nm"][j], c["peak_rad_s"][j]
            print(f"{j:10}{p:10.2f}{p / STALL_NM:10.0%}{r:10.2f}{v:12.1f}{v / SPEED:12.0%}")
        print(f"estimated current: bank A peak {c['bank_a_peak_a']} A, bank B peak {c['bank_b_peak_a']} A, "
              f"both peak {c['total_peak_a']} A, mean {c['total_mean_a']} A")
    ok, speed, roll = torque_speed_kick()
    with parallel.pool(jobs) as pool:
        up = sum(r[0] for r in pool.map(torque_speed_kick, range(64)))
    out["torque_speed_kick"] = dict(up=ok, ball_speed=round(speed, 2), ball_dist=round(roll, 2), varied_up=up, varied=64)
    print(f"\nkick with torque falling with speed: {'stays up' if ok else 'FELL'}, ball {speed:.2f} m/s, {roll:.2f} m; "
          f"{up} of 64 varied kicks stay up")
    dist, tilt = torque_speed_walk(walk, t_ball)
    out["torque_speed_walk"] = dict(distance=round(dist, 2), tilt_deg=round(tilt, 1))
    print(f"walk with torque falling with speed: {dist:.2f} m in 10 steps, largest tilt {tilt:.0f} degrees")
    if len(sys.argv) > 1:
        json.dump(out, open(sys.argv[1], "w"), indent=1)


if __name__ == "__main__":
    main()
